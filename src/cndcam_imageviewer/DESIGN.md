# cndcam_imageviewer 설계·구현 문서

> CNDCAM SDK 의 **이미지 뷰어 라이브러리**. `cndcam::Frame`(컬러+뎁스+intrinsics)을 받아
> **2D 컬러/뎁스 패널 + 3D 포인트클라우드**를 ImGui+GLFW 로 표시한다.
> **ROS-free**, 크로스플랫폼(호스트 desktop-GL / 타깃 GLES).
>
> 이 문서는 cndcam_imageviewer 의 **기능·구조·동작 방식**, **공개 API 설계(Pimpl)와 이유**,
> **GL 백엔드 선택(desktop-GL3/GLES3)과 이유**, **핵심 알고리즘(포인트클라우드 투영·래스터,
> depth 컬러맵, EMA centroid, lazy raster,
> depth 법선 기반 조명)**, **변환 워커 스레드 분리**, 그리고 **Calibration·Validation 보기**를
> 상세히 설명한다.
>
> 관련: [DESIGN.md](../cndcam_core/DESIGN.md),
> 상위 개요 [readme](../../readme.md).

---

## 목차

1. [개요와 범위](#1-개요와-범위)
2. [전체 구조](#2-전체-구조)
3. [공개 API 와 Pimpl — 설계와 이유](#3-공개-api-와-pimpl)
4. [GL 백엔드 선택 (desktop-GL3 / GLES3)](#4-gl-백엔드-선택)
5. [스레드 모델 — GUI 메인 + 변환 워커](#5-스레드-모델)
6. [데이터 흐름 — update → 워커 → spinOnce](#6-데이터-흐름)
7. [핵심 알고리즘 1 — 2D 컬러/뎁스 표시](#7-핵심-알고리즘-1--2d-컬러뎁스-표시)
8. [핵심 알고리즘 2 — 3D 포인트클라우드](#8-핵심-알고리즘-2--3d-포인트클라우드)
9. [Calibration·Validation 보기](#9-calibrationvalidation-보기)
10. [크로스플랫폼 처리 (Wayland 등)](#10-크로스플랫폼-처리)
11. [Jetson + CUDA](#11-jetson--cuda)
12. [빌드 구성](#12-빌드-구성)
13. [사용자 인터페이스 — 후처리 필터 / 셰이딩 / 도구](#13-사용자-인터페이스)
14. [부록 — 파일 맵 / 설계 원칙](#14-부록)

---

## 1. 개요와 범위

### 1.1 역할

```mermaid
flowchart LR
    SRC["cndcam::Frame<br/>(color + depth + intrinsics)"] --> IV["cndcam_imageviewer<br/>ImageViewer"]
    IV --> P1["2D Color 패널"]
    IV --> P2["2D Depth 패널 (JET 컬러맵)"]
    IV --> P3["3D Point Cloud 패널 (drag=회전, wheel=줌)"]
    INJ["App (cndcam-viewer)"] -->|Frame 주입| IV
```

- **입력**: 표시 데이터는 `cndcam::Frame`(과 Preview 의 `StereoFrame`)으로만 받는다. 카메라를 열거나 depth 를
  계산하지 않고, 데이터는 App(cndcam-viewer)이 주입한다. 링크 의존은 `cndcam_core`(PUBLIC),
  `cndcam_depthfilter`(PRIVATE), 그리고 빌드에 있으면 `cndcam_rectify`·`cndcam_calibstore`(PRIVATE, Calibration 보기)다.
  보조 헤더 `image_viewer_depthcam_controls.hpp` 는 depthcam capability 를 뷰어 제어 callback 으로 묶는 헤더 전용
  도우미라 depthcam 헤더를 include 한다.
- **출력**: GUI 창에 2D(컬러/뎁스) + 3D(포인트클라우드) 패널.
- **설계 원칙**: 공개 헤더에 OpenCV/GL/ImGui 타입 **비노출**(Pimpl) — cndcam_depthcam 의 ABI 원칙과 동일.

### 1.2 무엇을 안 하는가

- **무거운 색공간 변환은 하지 않는다** — 뷰어는 표시에 필요한 최소 변환(§7.1)만 한다.
- **ROS 의존 없음** — ROS 2 래퍼(`cndcam_ros`)는 이 뷰어를 쓰지 않는다. 토픽 표시는 rviz2 등으로 하고, depth 컬러 변환 방식만 같게 맞춘다.

---

## 2. 전체 구조

```mermaid
flowchart TB
    subgraph PUB["공개 헤더 (image_viewer.hpp)"]
        OPT["ViewerOptions<br/>title/size/show_*/depth_max_m"]
        CLS["class ImageViewer<br/>init/update/spinOnce/shutdown"]
    end
    subgraph IMPL["구현 (image_viewer.cpp, Pimpl)"]
        STRUCT["struct ImageViewer::Impl"]
        STRUCT --> GLW["GLFW 윈도우/컨텍스트"]
        STRUCT --> IMGUI["ImGui 백엔드(glfw+opengl3)"]
        STRUCT --> TEX["GL 텍스처 (color/depth/cloud)"]
        STRUCT --> WK["변환 워커 스레드"]
        STRUCT --> CLOUD["cloud_ / canvas_ (3D 상태)"]
    end
    subgraph DEP["의존"]
        CORE["cndcam_core (Frame)"]
        OCV["OpenCV (내부 변환, 비공개)"]
        GLFW["GLFW + ImGui (FetchContent)"]
        GL["desktop-GL3 / GLES3+EGL"]
    end
    CLS --> STRUCT
    CLS --> CORE
    STRUCT -.-> OCV & GLFW & GL
```

- 공개 헤더가 의존하는 것은 `cndcam_core`(Frame) + `export.hpp`(CNDCAM_API) **뿐**.
- 구현은 `Impl` 구조체 안에 GL/ImGui/OpenCV/워커 스레드를 전부 가둔다.

### 2.1 핵심 구조

#### 데이터 처리 ↔ 렌더링 분리

이 라이브러리의 핵심 아키텍처는 **데이터 처리와 렌더링 시스템을 분리**하여 프레임 안정성을
확보하는 데 있다. `cndcam_imageviewer` 는 **변환 워커 스레드**와 **GUI 메인 스레드**를 분리한다.

| 작업 | 스레드 | 효과 |
|---|---|---|
| 무거운 픽셀 변환 (`cvtColor`, `applyColorMap`) | worker | 메인 렌더가 변환에 막히지 않음 |
| 3D 점 생성 (`buildCloud`) | worker | 메인 렌더가 변환에 막히지 않음 |
| GL 업로드, ImGui 렌더, swap | main | GL 컨텍스트가 메인 전용이므로 필수 |
| 3D 래스터 (`rasterCloud`) | main (lazy) | 변경 시에만 실행 |

확보되는 **프레임 안정성**의 핵심은, **렌더 레이트**가 **데이터/변환 레이트와
분리(decouple)** 된다는 점이다.

- `update()` 는 논블로킹이다. `Frame` 만 저장하고 즉시 반환하므로, 데이터가 불규칙하게 오거나
  느리게 와도 메인 GUI 루프는 멈추지 않는다.
- 워커가 변환 중이어도 메인은 **마지막으로 변환된 결과**로 계속 렌더한다.
- 입력은 **latest-only 정책**이다. 미처리 프레임을 큐에 쌓지 않고 `pending_` 을 덮어쓰므로,
  지연이 누적되지 않고 항상 최신 화면을 우선 표시한다.
- `spinOnce()` 는 **그릴 것이 있을 때만** 그린다 — 새 프레임, 입력(이후 3프레임), 또는 마지막
  렌더 후 100ms. 없으면 그 100ms 까지 `glfwWaitEventsTimeout` 으로 기다리고, `update()` ·
  `updateStereo()` · `notifyFrame()` 이 그 대기를 깨운다. 새 프레임은 전부 그리고, 같은 그림을
  vsync 마다 다시 그리지 않는다 — 다시 그릴 때마다 depth 엔진과 같은 GPU 를 쓰기 때문이다.

```mermaid
flowchart LR
    U["update(Frame)"] --> P["pending_ 갱신<br/>(latest-only)"]
    P --> W["worker: convert/buildCloud"]
    W --> O["out_* 갱신"]
    O --> S["spinOnce(): GL upload + render"]
    S --> V["새 프레임 · 입력이 있을 때만 렌더"]
```

---

## 3. 공개 API 와 Pimpl

### 3.1 공개 인터페이스

`image_viewer.hpp`, namespace `cndcam::viewer`. 아래는 요약이고 전체 목록은
[API_REFERENCE 7.1](../../doc/API_REFERENCE.md#71-image_viewerhpp)에 있다.

```cpp
namespace cndcam::viewer {

struct ViewerOptions {
    std::string title = "CNDCAM Viewer";
    int  width = 1280, height = 720;
    bool show_color = true, show_depth = true, show_3d = true;
    bool show_sparse = false;   // Sparse 보기 버튼. 내용은 setSparseModeControls()
    double depth_max_m = 6.0;   // 뎁스 컬러맵 표시 상한(m)
    double depth_min_m = 0.2;   // Threshold 필터 초기 최솟값(m)
};

class ImageViewer {
public:
    explicit ImageViewer(const ViewerOptions& opts = {});
    bool init();                                  // 윈도우 + GL/GLES 컨텍스트 + ImGui
    void update(const Frame& frame);              // 최신 Frame 주입
    void updateStereo(const StereoFrame& stereo); // Preview 의 좌우 원본 쌍 (아무 스레드)
    bool spinOnce();                              // 이벤트 처리, 그릴 것이 있으면 렌더. 창 닫힘 시 false
    void notifyFrame();                           // 기다리는 spinOnce() 를 깨운다 (아무 스레드)
    void shutdown();

    // 표시
    void setDepthRange(double min_m, double max_m);
    void setHoleFillUnavailable(std::string reason);
    void setWindowTitle(const std::string& title);
    void setPreviewInfo(...); void setView2DInfo(...); void setPreviewPanel(...); void setView2DPanel(...);
    void setStatusText(std::string text); void setOverlayText(std::string text); void hideOverlayOnFrame();
    void setAboutInfo(AboutInfo info);

    // 보기와 세션
    View currentView() const;  void setCurrentView(View view);   // Preview / View2D / View3D
    void setSessionBar(SessionBar bar);                          // 세션 버튼 + 보기 탭
    void resetViewState();

    // 응용 제어 (Controls 패널에 그리고 GUI 스레드에서 callback)
    void setHardwareControls(HardwareControls controls);
    void setSparseModeControls(SparseModeControls controls);
    void setDeviceSelector(DeviceSelector selector);  void setDeviceSelectors(std::vector<DeviceSelector>);
    void setOptions(std::vector<OptionControl>);      void setActions(std::vector<ActionControl>);
    void setTextFields(std::vector<TextControl>);     void setSourceSelector(OptionControl selector);

    bool cudaUploadAvailable() const;                 // device 프레임을 host 를 거치지 않고 올릴 수 있는가
    std::vector<MemoryItem> memoryUsage() const;      // GL 텍스처·PBO·스테이징·host 변환 버퍼 (GUI 스레드)
private:
    struct Impl;                      // 전방 선언만
    std::unique_ptr<Impl> impl_;      // Pimpl
};

} // namespace cndcam::viewer
```

### 3.2 Pimpl 패턴 — 무엇이고 왜

> **Pimpl(Pointer to IMPLementation)**: 구현 세부를 별도 구조체(`Impl`)에 두고, 공개 클래스는
> 그 포인터(`unique_ptr<Impl>`)만 들고 있는 기법. 헤더에는 `struct Impl;` 전방 선언만 노출.

```mermaid
flowchart LR
    subgraph H["image_viewer.hpp (공개)"]
        A["ImageViewer<br/>unique_ptr&lt;Impl&gt; impl_"]
        B["struct Impl; (전방 선언만)"]
    end
    subgraph C["image_viewer.cpp (비공개)"]
        D["struct Impl {<br/> GLFWwindow*; GLuint tex;<br/> cv::Mat; std::thread; ... }"]
    end
    A --> B -.->|".cpp 에서만 완전 정의"| D
```

**왜 Pimpl 인가:**
1. **헤더 청결 + ABI 안정** — 공개 헤더가 GLFW/ImGui/OpenCV/`<thread>` 를 include 하지 않는다.
   소비자(cndcam-viewer)는 GL 스택을 몰라도 빌드된다. cndcam_depthcam 의 plain-buffer 원칙과 동일 목적.
2. **구현 변경이 ABI 를 안 깬다** — `Impl` 에 멤버를 추가해도(텍스처·워커 스레드 추가 등) 공개
   클래스 크기/레이아웃이 안 바뀐다 → 소비자 재컴파일 불필요.
3. **의존 격리** — GL/OpenCV 빌드 의존이 .cpp 에만 머문다.

### 3.3 `Frame` 계약에서 viewer 가 믿는 것

viewer 는 `Frame` 을 받을 때 아래 계약만 신뢰한다.

- `color` 와 `depth` 는 `holder` 가 살아 있는 동안 유효한 non-owning view
- `intrinsics` 는 현재 depth 버퍼와 같은 좌표계 기준
- `depth` 는 필터를 거치지 않은 원본이다. 후처리는 viewer 가 표시용 사본에 건다(§13.1)
- `disparity_baseline_m` 와 `intrinsics.fx` 가 있으면 후처리 필터를 쓸 수 있다(f·B). 없으면 필터는 꺼진다
- `pipeline_depth_ns != 0`(StereoPipeline 이 만든 호스트 스테레오 프레임)이면 3D 는 후처리 체인을 거친 뒤 스테레오 포인트클라우드 경로를 쓴다

### 3.4 생명주기

```mermaid
stateDiagram-v2
    [*] --> Constructed : ImageViewer(opts)
    Constructed --> Initialized : init() == true (윈도우+GL+ImGui+워커 시작)
    Constructed --> Constructed : init() == false (디스플레이 없음 등)
    Initialized --> Initialized : update(Frame) / spinOnce() 반복 (메인 스레드)
    Initialized --> Closed : spinOnce()==false (창 닫힘) 또는 shutdown()
    Closed --> [*] : 워커 join → GL 정리
```

---

## 4. GL 백엔드 선택

### 4.1 컴파일타임 분기

```mermaid
flowchart TB
    CM["CMake: NXVIEW_GL_BACKEND"]
    CM --> Q{"CMAKE_SYSTEM_PROCESSOR"}
    Q -->|"Yocto / Wayland 타깃"| GLES["gles3<br/>GLES3 + EGL + Wayland"]
    Q -->|"일반 Linux / Jetson Ubuntu / Windows"| DGL["desktop_gl3<br/>Desktop GL3 + GLX/WGL"]
    GLES --> DEF1["NXVIEW_GLES, IMGUI_IMPL_OPENGL_ES3<br/>GLSL '#version 300 es'"]
    DGL --> DEF2["OpenGL::GL<br/>GLSL '#version 130'"]
```

코드의 분기점:
```cpp
#if defined(NXVIEW_GLES)
#  include <GLES3/gl3.h>
#  define NXVIEW_GLSL_VERSION "#version 300 es"
#else
#  include <GL/gl.h>
#  define NXVIEW_GLSL_VERSION "#version 130"
#endif
```

### 4.2 왜 양쪽을 지원하는가

- **호스트 개발성**: desktop-GL3 로 **호스트에서 먼저 개발·검증**할 수 있다(호스트 우선 원칙).
- **타깃 호환**: 임베디드(Yocto/Wayland)는 GLES3+EGL 경로를 명시적으로 선택하고, 일반 Linux/Jetson Ubuntu/Windows 개발 환경은 desktop GL을 기본값으로 사용한다.
- 동일 소스, 컴파일타임 매크로로 GLSL 버전/ImGui 백엔드만 분기 → 코드 이원화 없음.

---

## 5. 스레드 모델

GUI(GLFW/ImGui/GL)는 **반드시 한 스레드(메인)**에서만 호출해야 한다. 무거운 CPU 변환은 별도
**워커 스레드**로 분리해 메인 렌더 루프가 막히지 않게 한다.

```mermaid
flowchart TB
    subgraph MAIN["메인 스레드 (GUI 전용)"]
        INIT["init(): 윈도우+GL+ImGui+워커 시작"]
        UPD["update(Frame): pending_ 에 적재 후 즉시 반환"]
        SPIN["spinOnce(): out_* 소비 → GL 업로드 → 렌더 → swap"]
        SHUT["shutdown(): 워커 join → GL 정리"]
    end
    subgraph WORKER["변환 워커 스레드 (GL 비접근)"]
        WLOOP["workerLoop(): pending_ 대기 →<br/>cvtColor/applyColorMap/buildCloud → out_*"]
    end
    UPD -->|"in_mtx_ + condition_variable"| WLOOP
    WLOOP -->|"out_mtx_"| SPIN
```

- **GL 컨텍스트는 메인 전용**이라 텍스처 업로드/렌더는 `spinOnce()` 에서만.
- 워커는 OpenCV 변환·포인트클라우드 생성(GL 미접근)만 수행.
- 동기화: 입력 큐(`in_mtx_`/`in_cv_`/`pending_`), 출력 더블버퍼(`out_mtx_`/`out_*`).
  최신 프레임만 유지(오래된 미처리 프레임은 덮어씀) → 항상 최신 표시.

---

## 6. 데이터 흐름

```mermaid
sequenceDiagram
    participant APP as App (메인)
    participant UP as update() [메인]
    participant WK as workerLoop() [워커]
    participant SP as spinOnce() [메인]
    participant GPU as OpenGL

    APP->>UP: update(Frame)
    UP->>UP: pending_ = Frame (얕은 복사, holder 유지)
    UP-->>APP: 즉시 반환 (GL 비접근)
    Note over WK: in_cv_ 로 깨어남
    WK->>WK: convert(): cvtColor / applyColorMap(JET) / buildCloud
    WK->>WK: out_color_rgba_ / out_depth_rgba_ / out_cloud_ 적재 (out_ready_=true)
    APP->>SP: spinOnce()
    SP->>SP: out_* 소비 (move/swap, out_ready_=false)
    SP->>GPU: glTexSubImage2D (color/depth)
    SP->>SP: view_dirty_ 면 rasterCloud() → cloud_tex 업로드
    SP->>GPU: ImGui 렌더 + glfwSwapBuffers (vsync)
    SP-->>APP: true (창 열림)
```

핵심: `update()` 는 **GL 을 건드리지 않고** Frame 만 워커에 넘기고 즉시 반환 → 메인 루프가 변환에
막히지 않는다. 실제 GL 작업은 전부 `spinOnce()`(메인)에 모인다.

---

## 7. 핵심 알고리즘 1 — 2D 컬러/뎁스 표시

### 7.1 컬러 — 포맷별 RGBA 변환

GL 텍스처는 RGBA 를 받으므로, `PixelFormat` 에 따라 표시용 최소 변환을 한다(워커에서).

```mermaid
flowchart LR
    F{"f.color.format"}
    F -->|BGR8| A["cvtColor BGR→RGBA"]
    F -->|RGB8| B["cvtColor RGB→RGBA"]
    F -->|GRAY8| C["cvtColor GRAY→RGBA"]
    F -->|YUYV| D["YUYV→BGR→RGBA (2단계)"]
    A & B & C & D --> TEX["RGBA → GL 텍스처"]
```

- DCAM(eSP876)·일부 USB 카메라의 **YUYV** 도 직접 처리(2단계 변환).
- `stride` 를 사용해 패딩 있는 버퍼도 정확히 래핑(`cv::Mat(h,w,type,data,stride)`).

### 7.2 뎁스 — JET 컬러맵

```mermaid
flowchart LR
    Z["depth Z16 (raw)"] --> N["convertTo CV_8U<br/>scale = 255 / (depth_max_m/depth_scale)"]
    N --> JET["applyColorMap(JET)"]
    JET --> ZERO["raw==0 픽셀은 검정으로<br/>(무효 영역 표시)"]
    ZERO --> RGBA["cvtColor BGR→RGBA → 텍스처"]
```

- `depth_max_m`(기본 6m) 기준으로 정규화 → 가까움(파랑)~멈(빨강) JET 컬러맵.
- **무효(raw==0) 픽셀은 검정** 처리해 측정 실패 영역이 구분된다.
- depth_scale 로 미터 환산(코어의 Z16-mm 계약) → 카메라 무관 동일 코드.

---

## 8. 핵심 알고리즘 2 — 3D 포인트클라우드

depth+intrinsics 로 3D 점을 만들고, **소프트웨어 래스터**로 2D 캔버스에
그려 텍스처로 표시한다(별도 셰이더 파이프 없이 ImGui 패널에 이미지로).

### 8.1 역투영 — depth → 3D 점 (buildCloud)

```mermaid
flowchart LR
    subgraph 역투영["픽셀(u,v)+depth → 카메라좌표 3D"]
        Z["Z = raw · depth_scale"]
        X["X = (u - cx)·Z / fx"]
        Y["Y = (v - cy)·Z / fy"]
    end
    D["depth + Intrinsics"] --> 역투영 --> PT["Point3D {x,y,z, r,g,b}"]
    note["color 가 있으면 같은 픽셀 RGBA 샘플링 → 점 색"]
```

- 핀홀 모델 역투영(코어 Intrinsics 의 fx/fy/cx/cy 사용).
- **다운샘플(step=2)** 로 점 수를 줄여 성능 확보.
- 유효 범위 필터: `0.1m < z < depth_max_m`, raw==0 제외.
- color 동반 시 같은 좌표 RGBA 를 샘플링해 점 색으로.

### 8.2 EMA centroid — 회전 피벗 안정화

매 프레임 centroid(점들의 평균)를 회전 피벗으로 쓰면, depth 지터로 피벗이 흔들려 화면이 떨린다.
**지수이동평균(EMA)**으로 피벗을 천천히 따라가게 해 떨림을 제거한다.

```cpp
const float a = 0.05f;                  // 작을수록 안정(천천히 추종)
wcenter_x_ += a * (mx - wcenter_x_);    // mx = 이번 프레임 평균
wcenter_y_ += a * (my - wcenter_y_);
wcenter_z_ += a * (mz - wcenter_z_);
```

```mermaid
flowchart LR
    F["프레임별 centroid (지터 있음)"] -->|"EMA α=0.05"| S["평활된 피벗 (안정)"]
    S --> R["회전 중심으로 사용 → 떨림 제거"]
```

### 8.3 소프트웨어 래스터 (rasterCloud)

```mermaid
flowchart TB
    A["각 점: 피벗 기준 평행이동 (X-cx, Y-cy, Z-cz)"] --> B["yaw 회전 (수직축)"]
    B --> C["pitch 회전 (수평축)"]
    C --> D["z2 += center_z (카메라 앞으로)"]
    D --> E{"z2 ≥ 0.1?"}
    E -->|yes| F["원근투영: px=foc·x2/z2+cx', py=foc·y2/z2+cy'<br/>(foc = 600·zoom)"]
    F --> G["canvas_ 픽셀에 점 색 기록"]
    E -->|no| SKIP["스킵 (뒤/너무 가까움)"]
```

- 마우스 drag → yaw/pitch, wheel → zoom. 행렬 라이브러리 없이 직접 회전식 적용.
- 결과 `canvas_`(BGR Mat)를 RGBA 변환 후 GL 텍스처로 ImGui 패널에 표시.

### 8.4 lazy raster — 끊김 1차 완화

3D 래스터는 비싸다. **변경이 있을 때만**(새 cloud / 마우스 회전·줌) 다시 그리고, 그 외에는 캐시
텍스처를 재사용한다.

```mermaid
flowchart LR
    SPIN["spinOnce()"] --> Q{"view_dirty_?"}
    Q -->|"true (새 cloud / drag / wheel)"| R["rasterCloud() → 텍스처 업로드 → dirty=false"]
    Q -->|"false"| CACHE["캐시 텍스처 그대로 사용"]
```

> 매 vsync 전체 재래스터 → 정지 화면에서도 끊기던 것을, dirty 플래그로 필요 시에만 수행하도록 개선.

## 9. Calibration·Validation 보기

### 9.1 Calibration 보기

같은 프로세스의 `StereoPipeline` 이 소프트웨어로 정류하는 스트림을 재캘리브레이션한다(`src/calibration_view.{hpp,cpp}`).

- 응용은 아무것도 넘기지 않는다. 파이프라인이 `open()` 때 `cndcam/live_rectification.hpp` 로 자신을 게시하고,
  뷰어가 `currentLiveRectification()` 으로 찾는다. 칩이 정류하는 CND 는 응용이 카메라의 `IChipRectification` 으로
  연결을 직접 게시한다.
- 정류된 좌우 쌍과 안내선, 행 오차(|dy| median, p95, rms)를 보이고, `RecalibrationSession` 으로 재고 → 보정 적용 →
  다시 재서 행 오차가 줄었을 때만 남긴다. 보정은 켜고 끌 수 있다.
- 저장은 correction 블록(format 2) 또는 R2 에 접어 넣기(format 1). GMSL 모듈 EEPROM(먼저 백업, 쓴 뒤 다시 읽어 확인)이나
  스트림을 연 캘리브레이션 파일 옆에 쓴다.
- 빌드: `cndcam_rectify` 가 있을 때만 들어간다(`CNDCAM_IMAGEVIEWER_CALIBRATION`). EEPROM 저장은 `cndcam_calibstore`
  도 있어야 하고(`CNDCAM_IMAGEVIEWER_EEPROM`), 없으면 파일로만 저장한다.
- 탭은 `SessionBar::tab_calibration` 으로 켠다. 응용에는 `currentView()` 가 `View2D` 로 보고된다.

### 9.2 Validation 보기

화면 중앙 ROI 의 depth 품질을 매 프레임 계산해 보인다(`src/validation_view.{hpp,cpp}`). 기준 거리(GT)는 사용자가 입력한다.

| 지표 | 정의 |
|---|---|
| Fill rate | ROI 안 유효 픽셀 / ROI 픽셀 |
| Z accuracy | median(z − GT) / GT, 부호 있음(양수: 멀게 읽음) |
| Spatial noise | RMS(z − GT) / GT |
| Temporal noise | 픽셀마다 10 프레임(`kTemporalFrames`) 평균에서 벗어난 정도의 RMS / GT |

- 오차는 0.5/99.5 백분위에서 잘라 낸 뒤 median 과 RMS 를 낸다.
- Fill rate 가 95% 미만이면 두 noise 지표는 계산하지 않는다.
- Temporal noise 는 10 프레임 묶음마다 한 번 내고, 그 묶음의 모든 프레임에서 유효한 픽셀만 센다.
- 탭은 `SessionBar::tab_validation` 으로 켜고, 프레임에 depth 가 있는 동안 활성이다.

---

## 10. 크로스플랫폼 처리

### 10.1 Wayland 커서 크래시 회피 (GLES/타깃 한정)

타깃 Yocto/Wayland 에서 커서 테마가 없을 때 GLFW/ImGui 의 커서 생성이 크래시한다.
GLES 경로에서만 FetchContent 소스에 sed 패치를 적용한다.

```mermaid
flowchart TB
    Q{"NXVIEW_GL_BACKEND == gles3?"}
    Q -->|yes| P1["GLFW wl_platform.h:<br/>wl_cursor_theme_get_cursor 널체크"]
    Q -->|yes| P2["ImGui imgui_impl_glfw.cpp:<br/>glfwCreateStandardCursor → NULL"]
    Q -->|no| SKIP["desktop-GL: 패치 없음"]
```

---

## 11. Jetson + CUDA

- `CNDCAM_WITH_CUDA=ON`이면 OpenCV CUDA 변환을 포함하고 runtime device를 한 번 판정한다.
- 일반 host `Frame`은 CUDA 변환 실패 시 기존 CPU OpenCV 처리로 fallback한다.
- GPU `Frame`은 desktop GL에서 CUDA/OpenGL PBO interop으로 2D color/depth를 직접 표시한다.
- 3D 뷰도 GPU `Frame`이면 device 에서 끝난다(`cuda_point_cloud.{hpp,cu}`). 3D 필터는 2D 와 같은
  CUDA 필터를 별도 인스턴스(temporal 상태 분리)로 쓰고, `buildCloudInto()` 와 `rasterCloud()` 를
  옮긴 커널이 클라우드와 캔버스를 만든 뒤 같은 PBO 경로로 올린다. 깊이 테스트는 (view z 비트,
  점 순번) 64bit 키의 `atomicMin` 이라, 같은 깊이의 두 점은 host 루프처럼 먼저 나온 점이 남는다.
  host 로 읽는 것은 점 개수·피벗 합(프레임당 32B), 호버 1픽셀, Measure 클릭 주변 17×17 뿐이다.
- Preview 의 좌우 원본 쌍도 같은 경로를 쓴다. `updateStereo()` 가 device 뷰를 받으면 뷰어가
  가진 device 메모리로 복사해 두고, 렌더 스레드가 같은 PBO 커널로 올린다. 복사하는 이유는
  캡처 출력이 링 버퍼라 한두 프레임 뒤 덮어쓰이기 때문이다. device 뷰가 없거나 CUDA-GL 이
  없는 빌드는 기존 host 변환 경로를 그대로 쓴다.
- 그래서 `updateStereo()` 는 main thread 전용이 아니다. 받은 것을 반환 전에 모두 복사하므로,
  호출자는 `grab()` 직후에 바로 넘겨도 된다.
- `cudaUploadAvailable()` 은 이 빌드가 device 프레임을 host 를 거치지 않고 올릴 수 있는지
  답한다. 소스가 host download 를 끌지 결정할 때 쓴다.
- GLES3 빌드는 CUDA/GL interop 파일을 포함하지 않고 기존 표시 경로를 유지한다.
- host 변환 worker와 GPU pending slot 모두 latest-frame 정책을 사용한다.
- 초기화 로그는 선택된 `cuda`, `cpu-fallback`, `cpu` backend만 한 줄로 출력한다.

---


## 12. 빌드 구성

| 항목 | 내용 |
|---|---|
| 타깃 | `imageviewer` (별칭 `cndcam::imageviewer`, SHARED) |
| 의존 | `cndcam::core`(PUBLIC), `cndcam::depthfilter`·OpenCV·GLFW(PRIVATE), ImGui(FetchContent). 빌드에 있으면 `cndcam::rectify`·`cndcam::calibstore`(PRIVATE, Calibration 보기). `CNDCAM_WITH_CUDA` 면 `CUDA::cudart` |
| GL | desktop: `OpenGL::GL` / gles3: `glesv2`+`egl`(pkg-config) |
| 백엔드 선택 | `NXVIEW_GL_BACKEND`(기본 `desktop_gl3`, Yocto/Wayland 타깃은 `gles3` 명시) |
| 패키징 | `cndcam_imageviewerConfig.cmake`(find_dependency cndcam_core) |

- GLFW/ImGui 버전 고정(GLFW 3.3.8, ImGui v1.91.8), FetchContent 로 받음 → 최초 빌드 시 네트워크 필요.
- 공개 헤더가 GL/ImGui 비노출이라 소비자는 `cndcam::imageviewer` 만 링크하면 된다(`cndcam::core` 는 PUBLIC 으로 따라온다).
  `image_viewer_depthcam_controls.hpp` 를 쓰는 소비자는 depthcam 헤더도 볼 수 있어야 한다.

---

## 13. 사용자 인터페이스

### 13.1 후처리 필터

알고리즘은 [`cndcam_depthfilter`](../cndcam_depthfilter/DESIGN.md)에 있고, viewer 는 그 사용자 중 하나다.
`src/disparity_chain.{hpp,cpp}` 가 표시용 체인을 묶는다.

- depth(Z16) → `toDisparity(f·B)` → 필터(px) → `toDepth` 순서로, 표시용 사본에만 적용한다. 발행·저장 depth 는 바뀌지 않는다.
- f·B = `intrinsics.fx × Frame::disparity_baseline_m`. intrinsics 의 width 가 depth 격자와 다르면(호스트 스테레오 엔진) fx 를 depth 폭에 맞춰 쓴다. baseline 이 없는 소스는 필터를 끄고 패널에 그 사실을 표시한다.
- 2D 와 3D 는 설정(`filt2d_`/`filt3d_`, `detail::DispFilterSettings`)과 `depthfilter::TemporalFilter`(`temporal2d_`/`temporal3d_`)를 따로 가진다.
- 호스트 경로는 워커의 `convert()` 에서 `applyDispChainHost()` 를, CUDA-GL 경로는 GL 스레드에서
  `filterCudaDepth()`(`cuda_depth_filters.cu`, `depthfilter::cuda` 호출)를 쓴다. 두 경로의 설정·순서는 같다.
- 모든 소스(CND, NSDNet, SGBM)와 두 경로(호스트, CUDA-GL)가 같은 체인을 거친다. 3D 의 스테레오 포인트클라우드(호스트 스테레오 프레임)는 체인 뒤에 Point Cloud Filters(이웃 수, voxel)를 3D 추가 옵션으로 더 건다.
- 3D intrinsics 는 `detail::chainIntrinsics()` 한 규칙으로 맞춘다: intrinsics 크기가 depth 격자와 다르면 픽셀 중심 기준으로 c' = (c + 0.5)·s − 0.5, Decimation 이 돌았으면 출력 u = 입력 u·f + f/2 이므로 f' = f_px / f, c' = (c − f/2) / f.
- 3D 정보 줄에 점 수(`points=`)를 표시한다.

```
Decimation → Threshold → Spatial → Hole Fill → Temporal
```

| 항목 | 파라미터(패널 범위) | 기본 |
|---|---|---|
| Decimation | Magnitude 2–4 | 2 |
| Threshold | Min/Max (m) 0–20 | 0.1 / 6.0 (2D 는 depth 표시 범위를 따른다) |
| Spatial (edgePreserving) | Iterations 1–5, Sigma 0.5–10 px, Lambda 0.05–0.25 | 1, 3.84, 0.1 |
| Hole Fill | Max side diff 0–8 px, Max width 0–64 (0=무제한) | 1.0, 16. 앱이 `setHoleFillUnavailable()` 로 끄면 회색으로 비활성되고 체인에서 빠진다(CNS NSDNet) |
| Temporal | Alpha 0.05–1, Reset 1–32 px, Hold holes 0–8 프레임 | 0.4, 2, 1 |

### 13.2 셰이딩

#### 거리 감쇠 (Atmospheric Fog) — 항상 적용, 토글 없음

점이 찍히기만 하고 원본 텍스처 색을 그대로 보여주면 근/원 구분이 안 된다(호버 툴팁으로만 거리
확인 가능). **UI 토글은 없고 항상 켜져 있다** — 현재 시점 기준 거리(`vz`)로
밝기를 감쇠시켜 가까우면 밝고 선명, 멀면 어둡게 해 한눈에 원근감이 느껴지게 한다.

```cpp
const float fog_t = std::clamp((vz - dz_min) / dz_rng, 0.0f, 1.0f);
float shade = 1.0f - fog_t * 0.6f;  // 가장 먼 점도 최소 40% 밝기 유지
```

#### Diffuse Lighting — 실제 depth 법선 기반 (토글 가능, 기본 on)

**Diffuse Lighting(난반사 조명)**은 표면 법선과 광원 방향의 각도에 따라 밝기를 결정하는 셰이딩 기법(Lambert's cosine law)이다. 광원을 정면으로 향한 면은 밝고, 비스듬할수록 어두워진다. 포인트클라우드에 적용하면 평면처럼 보이던 점군에 입체감이 생겨 사물의 형상과 깊이를 더 명확하게 인식할 수 있다. 위 fog 와 달리 **체크박스로 끌 수 있다**(기본 on).

> 최초 구현은 "래스터 캔버스의 화면-이웃 픽셀"로 법선을 근사했으나(인접 화면 픽셀 = 인접 3D 점이라는 가정), 시점이 바뀌면 이 가정이 깨지고 근사가 약하고 잘 뭉개졌다. 그래서 **점마다 실제 3D 법선을 원본 depth 프레임에서 미리 계산·저장**하고, 그 법선을 점과 함께 회전시켜 view 공간에서 직접 조명하는 방식으로 교체했다.

```mermaid
flowchart LR
    D["원본 depth 프레임<br/>(buildCloudInto, 워커 스레드)"] --> N["점마다 법선 계산<br/>(좌우·상하 이웃 중앙차분 접선 벡터 외적)<br/>depth 불연속(5cm 초과)은 제외"]
    N --> STORE["Point3D.nx,ny,nz 로 저장"]
    STORE --> ACC["렌더 시 점과 같은 회전만 적용<br/>(이동 제외 — 법선은 방향이므로)"]
    ACC --> LIT["rasterCloud(): view 공간에서 Lambert 조명"]
```

```cpp
// buildCloudInto()(워커) — 법선 계산, 카메라를 향하도록 부호 보정
// (좌우 이웃 접선 t1, 상하 이웃 접선 t2 의 외적)
nx = t2y*t1z - t2z*t1y;  ny = t2z*t1x - t2x*t1z;  nz = t2x*t1y - t2y*t1x;
if (nx*x + ny*y + nz*z > 0.0f) { nx=-nx; ny=-ny; nz=-nz; }  // 카메라 방향으로 정렬

// rasterCloud() — 법선을 점과 같은 회전(orbit)으로 view 공간에 옮긴 뒤 조명
// (diffuse_lighting_ 이 꺼지면 이 블록 자체가 스킵 — 법선 회전 비용도 없음)
// (회전만 거쳐 단위 벡터 유지 → 정규화 불필요)
const float ndl = nvx*lx + nvy*ly + nvz*lz;   // L = normalize(0.5, -0.5, -1.0), 고정 광원
shade *= std::max(kAmbient, ndl);             // kAmbient = 0.25, shade 는 fog 에서 이어받음
pr *= shade; pg *= shade; pb *= shade;         // 최종 밝기 = fog(항상) × Lambert(옵션)
```

- 법선 계산은 **워커 스레드**(`buildCloudInto`)에서 하므로 렌더 프레임레이트에 영향 없음.

### 13.3 도구

#### Measure

3D 포인트클라우드 위의 두 점을 클릭하여 두 점 사이의 실제 3D 유클리드 거리를 측정하는 기능이다. 래스터라이저가 캔버스 픽셀마다 기록해두는 거리·x·y 를 `readCloudWindow()` 로 조회한다 — host 래스터는 `xbuf_/ybuf_/distbuf_`, device 래스터는 클릭 주변 창만 읽어 온다.

| 조작 | 동작 |
|---|---|
| L-클릭 (포인트 위) | 점 A → 점 B 순서로 찍기 |
| L-클릭 (A+B 완료 후) | 새 측정 시작 (A/B 자동 초기화) |
| R-클릭 | A/B 초기화 |

오버레이: 점 A/B 노랑 원 + 연결선 + 거리 텍스트. 단위 자동 전환 (`< 1cm → mm` / `< 1m → cm` / `≥ 1m → m`).
캔버스가 아니라 ImGui 로 이미지 위에 그리므로(`drawMeasureOverlay()`) host/device 래스터 모두 같다.
뷰 회전/팬 후에도 마커가 포인트를 따라감 — 저장된 3D 좌표를 현재 뷰 변환으로 재투영(`projectToCanvas()`).

### 13.4 하드웨어 제어 패널

`setHardwareControls()` 로 callback 묶음을 주입하면, viewer 는 Controls 패널에서 카메라 하드웨어
제어 UI 를 동적으로 노출한다.

```mermaid
flowchart LR
    APP["App (cndcam-viewer)"] -->|setHardwareControls| VIEW["ImageViewer"]
    VIEW --> UI["ImGui controls"]
    UI --> CB["std::function getter/setter"]
    CB --> DEV["camera capability / backend"]
```

- color 계열: auto exposure, exposure, gain, auto white balance, white balance, power line frequency
- callback 이 비어 있으면 해당 항목은 숨겨진다
- viewer 는 제어 의미를 소유하지 않고, UI 와 callback 연결만 담당한다

---

## 14. 부록

### 14.1 파일 맵

```
cndcam_imageviewer/
├─ include/cndcam/
│  ├─ image_viewer.hpp                   # ViewerOptions, ImageViewer (Pimpl, 공개), 제어 구조체들
│  └─ image_viewer_depthcam_controls.hpp # depthcam capability → 뷰어 제어 callback (헤더 전용 도우미)
├─ src/
│  ├─ image_viewer.cpp     # Impl: GLFW/ImGui/GL/OpenCV/워커 스레드
│                          #  - convert() (워커): RGBA 변환 + buildCloudInto
│                          #  - workerLoop(): pending_ → out_*
│                          #  - rasterCloud(): 소프트웨어 3D 래스터
│                          #  - init/update/spinOnce/shutdown
│  ├─ disparity_chain.{hpp,cpp}   # 표시용 후처리 체인 (cndcam_depthfilter 호출)
│  ├─ calibration_view.{hpp,cpp}  # Calibration 보기 (cndcam_rectify 빌드만)
│  ├─ validation_view.{hpp,cpp}   # Validation 보기
│  ├─ file_browser.{hpp,cpp}      # 파일 선택 대화상자 (TextControl 의 Browse)
│  ├─ cuda_gl_texture.{hpp,cu}    # CUDA/OpenGL PBO 변환
│  ├─ cuda_depth_filters.{hpp,cu} # device 프레임용 2D/3D 후처리 필터
│  └─ cuda_point_cloud.{hpp,cu}   # device 프레임용 3D 클라우드 + 래스터
├─ cmake/cndcam_imageviewerConfig.cmake.in
└─ CMakeLists.txt          # GL 백엔드 선택, FetchContent, Wayland 패치
```

### 14.2 ViewerOptions 요약

| 필드 | 기본 | 의미 |
|---|---|---|
| `title` | "CNDCAM Viewer" | 창 제목 |
| `width`/`height` | 1280/720 | 창 크기 |
| `show_color`/`show_depth`/`show_3d` | true | 패널 토글 |
| `show_sparse` | false | 툴바에 Sparse 버튼. 내용은 `setSparseModeControls()` 가 정한다 — 슬라이더가 없으면 미지원 안내 문구 한 줄 (cndcam-viewer 는 세션 탭으로 띄움) |
| `depth_max_m` | 6.0 | 뎁스 컬러맵/클라우드 표시 상한(m) |
| `depth_min_m` | 0.2 | Threshold 필터 초기 최솟값(m) |

추가 계약:

- 입력 `Frame.depth` 는 원본이다. 후처리는 viewer 가 표시용 사본에만 건다(§13.1)

### 14.3 설계 원칙 요약 (한 줄)

| 요소 | 한 줄 |
|---|---|
| **Pimpl** | GL/ImGui/OpenCV/thread 를 .cpp 에 가둠 → 헤더 청결·ABI 안정·소비자 무재컴파일 |
| **Frame 으로만 받음** | 카메라를 열거나 depth 를 계산하지 않음 → 어떤 소스든 표시 |
| **GL 백엔드 컴파일타임 분기** | 호스트 desktop-GL3(개발) / 타깃 GLES3(임베디드) 단일 소스 |
| **GUI 메인 + 변환 워커** | 무거운 CPU 변환을 워커로 → 메인 렌더 경합 제거 |
| **CUDA/OpenGL PBO** | GPU Frame의 color/depth를 host download 없이 texture로 표시 |
| **EMA centroid** | 회전 피벗 평활 → 3D 떨림 제거 |
| **lazy raster** | 변경 시에만 재래스터 → 정지 시 끊김 제거 |

---

*작성: 2026-06-29 · 마지막 검토: 2026-12-10 · CNDCAM SDK / cndcam_imageviewer 구현 문서*
