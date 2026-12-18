# cndcam_calcdepth 설계·구현 문서

> CNDCAM SDK 의 **스테레오→뎁스 연산 라이브러리**. 좌/우 스테레오 이미지로부터 **호스트(SW)가
> 뎁스를 계산**하는 경로를 담당한다(GMSL raw 스테레오 등). raw stereo 캡처는
> cndcam_depthcam 의 `IStereoRawSource`, hardware depth 카메라는 `IDepthCamera` 소관이며,
> 이 경계가 본 라이브러리 설계의 핵심이다.
>
> 이 문서는 cndcam_calcdepth 의 **기능·범위**, **cndcam_depthcam 과의 대칭성과 본질적 차이**, **핵심
> 인터페이스 `ICalcDepth`(왜 grab 이 아니라 calc 인가)**, **`StereoPipeline` 조합 계층**,
> **`StereoParams`**, **Factory 와 NSDNet 백엔드의 의미**,
> **SGBM 실연산 백엔드**, 그리고 **외부 알고리즘 드롭인 전략**을 상세히 설명한다.
>
> 관련: 대칭 라이브러리 [DESIGN.md](../cndcam_depthcam/DESIGN.md), 공통 타입
> [DESIGN.md](../cndcam_core/DESIGN.md), ROS 2 패키지 [DESIGN_KO.md](../../ros2/DESIGN_KO.md),
> 상위 개요 [readme](../../readme.md).
> 백엔드 구현 상세: [SGBM_BACKEND.md](SGBM_BACKEND.md).

---

## 목차

1. [개요와 범위](#1-개요와-범위)
2. [cndcam_depthcam 과의 경계 — 누가 depth 를 계산하는가](#2-cndcam_depthcam-과의-경계)
3. [전체 구조](#3-전체-구조)
4. [핵심 인터페이스 ICalcDepth — 왜 calc 인가](#4-핵심-인터페이스-icalcdepth)
5. [StereoPipeline — 캡처·정렬·연산 조합 계층](#5-stereopipeline)
6. [StereoParams — 스테레오 연산 입력](#6-stereoparams)
7. [Factory 와 external 백엔드](#7-factory-와-external-백엔드)
8. [외부 알고리즘 드롭인 전략](#8-외부-알고리즘-드롭인-전략)
9. [Jetson + CUDA](#9-jetson--cuda)
10. [빌드 구성](#10-빌드-구성)
11. [부록 — 파일 맵 / 설계 원칙](#11-부록)

---

## 1. 개요와 범위

```mermaid
flowchart LR
    subgraph IN["입력: 좌/우 스테레오 이미지"]
        L["left (color/gray)"]
        R["right (color/gray)"]
    end
    L & R --> LIB["cndcam_calcdepth<br/>ICalcDepth::calc(left, right)"]
    LIB --> OUT["cndcam::Frame<br/>(color + 계산된 depth + intrinsics)"]
    OUT --> ROS["호출 애플리케이션"]
    OUT --> VIEW["cndcam_imageviewer"]
```

- **담당**: 좌/우 영상에서 **호스트가 SW 로 뎁스를 계산**해야 하는 경우(스테레오 매칭/AI 추론 등).
- **출력**: cndcam_depthcam 과 **동일한 `cndcam::Frame`** (color + depth + intrinsics). 다운스트림
  (ROS/뷰어/검증)이 카메라 종류를 몰라도 동일하게 소비.
- **공통 타입**: cndcam_core를 공유한다. 파이프라인은 depthcam·rectify도 사용한다. 후처리 필터는 걸지 않는다(호출자가 cndcam_depthfilter 로 건다).

---

## 2. cndcam_depthcam 과의 경계

CNDCAM 의 가장 중요한 아키텍처 분기. **"depth 를 누가 계산하는가"** 로 라이브러리가 갈린다.

```mermaid
flowchart TB
    Q{"depth 계산 주체는?"}
    Q -->|"카메라/칩이 직접 출력<br/>(CND100/CND110)"| DEPTH["cndcam_depthcam<br/>IDepthCamera::grab()"]
    Q -->|"raw stereo 는 캡처만<br/>(GMSL / image pair / synthetic)"| RAW["cndcam_depthcam<br/>IStereoRawSource::grab()"]
    RAW --> CALC["cndcam_calcdepth<br/>ICalcDepth::calc(left,right)"]
    DEPTH --> FRAME["cndcam::Frame"]
    CALC --> FRAME
    FRAME --> SAME["다운스트림 동일 (ROS/뷰어/검증)"]
```

| | cndcam_depthcam | cndcam_calcdepth |
|---|---|---|
| depth 계산 주체 | **장치(칩)** | **호스트(SW)** |
| 인터페이스 | `IDepthCamera::grab(Frame&)` | `IStereoRawSource::grab(StereoFrame&)` + `ICalcDepth::calc(left,right,Frame&)` |
| 입력 | 없음(카메라가 캡처) | 좌/우 이미지 |
| 대표 장치/소스 | CND100/CND110 | GMSL stereo adapter, image-pair source, synthetic stereo source |
| 출력 | `cndcam::Frame` | `cndcam::Frame` (동일) |

> ⚠️ **CND(eSP876) 주의**: CND 카메라는 칩에서 depth 를 계산해 내보내므로 **cndcam_depthcam** 소관이다.
> 스테레오 카메라처럼 보여도 cndcam_calcdepth 가 아니다. 같은 장치의 raw 좌우 쌍을 `createStereoRawSource("cnd_usb")` 로
> 받아 호스트에서 계산할 때만 cndcam_calcdepth 를 쓴다.

---

## 3. 전체 구조

```mermaid
flowchart TB
    subgraph PUB["공개 헤더 (include/cndcam)"]
        ICD["icalc_depth.hpp<br/>ICalcDepth"]
        PIPE["stereo_pipeline.hpp<br/>StereoPipeline"]
        SP["stereo_params.hpp<br/>StereoParams"]
        FAC["calc_depth_factory.hpp<br/>createCalcDepth()"]
    end
    subgraph CORE["cndcam_core (의존)"]
        FR["Frame / StereoFrame / FrameMeta / ImageBuffer / Intrinsics"]
    end
    subgraph IMPL["내부 구현 (src)"]
        FACC["factory.cpp"]
        SPI["stereo_pipeline.cpp"]
        FI["frame_internal.hpp<br/>wrapFrame (cv::Mat→Frame)"]
        SGBM["backends/sgbm_stereo_backend.{hpp,cpp}"]
        EXT["NSDNet 백엔드 — TensorRT"]
    end
    ICD --> FR
    PIPE --> ICD
    PIPE --> FR
    FACC --> SGBM
    FACC -->|"NSDNet 포함 빌드"| EXT
    SPI --> FI
    SPI --> SGBM
    SGBM --> ICD
    SGBM --> FI --> FR
    PUB -.->|OpenCV 비노출| CORE
```

- 구조는 cndcam_depthcam 과 **평행**: 공개 인터페이스 + Factory + 백엔드 + 내부 `wrapFrame`.
- 차이는 인터페이스 시그니처(`calc` vs `grab`)와 백엔드 종류(스테레오 연산).
- `StereoPipeline` 은 `IStereoRawSource` + `Rectifier` + `ICalcDepth` 를 하나로 조합해,
  hardware depth 카메라와 같은 `Frame` 출력 경계를 만든다.
- `StereoPipeline::process(const StereoFrame&, Frame&)` 는 raw stereo source 의 `FrameMeta`
  (`timestamp_ns`, `seq`)를 depth 결과 `Frame` 으로 복사해, stereo 경로도 hardware depth 경로와
  같은 메타 계약을 유지한다.

---

## 4. 핵심 인터페이스 ICalcDepth

```cpp
class ICalcDepth {
public:
    virtual ~ICalcDepth() = default;
    // bool 진입점: false 면 lastStatus() 에 이유
    virtual bool open(const StereoParams& params = {}) = 0;
    virtual void close() = 0;
    virtual bool isOpen() const = 0;
    // 정렬된 좌/우 이미지 → Frame. 빈 입력은 실패.
    virtual bool calc(const ImageBuffer& left, const ImageBuffer& right, Frame& out) = 0;
    virtual PixelFormat preferredInputFormat() const { return PixelFormat::BGR8; }
    // device 입력
    virtual bool supportsCudaInput() const { return false; }
    virtual bool deviceOutputForHostInput() const { return true; }   // SGBM 은 false
    virtual bool calcCuda(const CudaImageBuffer& left, const CudaImageBuffer& right, Frame& out);
    virtual Intrinsics intrinsics() const = 0;
    // 이유를 결과로 돌려주는 진입점 (권장)
    virtual Status lastStatus() const { return Status::Ok(); }
    virtual Status openEngine(const StereoParams& params = {});
    virtual Status calcFrame(const ImageBuffer& left, const ImageBuffer& right, Frame& out);
    virtual Status calcCudaFrame(const CudaImageBuffer& left, const CudaImageBuffer& right, Frame& out);
    // 재오픈 없이 바꿀 수 있는 필터 값. 기본 no-op, SGBM 이 구현한다
    virtual void setFilterParams(const StereoParams& params) {}
    // 백엔드가 직접 할당한 버퍼. 기본은 빈 목록이며 nsdnet 만 구현한다.
    virtual std::vector<MemoryItem> memoryUsage() const { return {}; }
};
```

`preferredInputFormat()` 은 **힌트**다. 소스가 무시할 수 있으므로 모든 백엔드는 BGR8 도 받아야 한다.

| 백엔드 | 반환 | 이유 |
|---|---|---|
| `sgbm` | GRAY8 | 매칭이 luma 로만 돈다 |
| `nsdnet` | BGR8 (기본) | 모델 입력이 3채널이다 |

`StereoPipeline::preferredInputFormat()` 이 이를 그대로 전달하고, 호출자는 `StereoOpenParams::preferred_format`
으로 소스에 넘긴다. Bayer 센서에서는 이 값이 디모자이크 패스 하나를 통째로 없앤다.

### 4.1 왜 `grab` 이 아니라 `calc(left, right)` 인가

```mermaid
flowchart LR
    subgraph DEPTH["IDepthCamera"]
        G["grab(Frame&)<br/>입력 없음 — 카메라가 캡처+depth"]
    end
    subgraph CALC["ICalcDepth"]
        C["calc(left, right, Frame&)<br/>입력 있음 — 이미 캡처된 쌍에서 SW 연산"]
    end
```

- `IDepthCamera::grab()` 은 **입력이 없다** — 카메라가 알아서 캡처하고 depth 까지 만든다.
- `IStereoRawSource::grab()` 은 **left/right 캡처만** 한다 — depth 는 만들지 않는다.
- `ICalcDepth::calc(left, right)` 는 **좌/우 입력을 받는다** — 캡처는 이미 됐고(별도 드라이버/토픽),
  이 라이브러리는 그 쌍에서 **연산만** 한다.
- 이 시그니처 차이가 "캡처 vs 연산"의 역할 분리를 코드로 표현한다. 캡처 소스(GMSL 드라이버,
  ROS 토픽)와 연산을 분리하면, 같은 연산을 실 카메라·녹화 데이터셋 어디에도 적용 가능.

### 4.2 생명주기

```mermaid
stateDiagram-v2
    [*] --> Created : createCalcDepth(backend)
    Created --> Open : open(StereoParams) == true
    Open --> Open : calc(left,right,Frame&) 반복
    Open --> Closed : close()
    Closed --> [*]
```

---

## 5. StereoPipeline

`StereoPipeline` 은 cndcam_calcdepth 가 제공하는 **조합 계층**이다. 단순 matcher 인터페이스인 `ICalcDepth`
만 노출하는 것이 아니라, 실제 사용에서 자주 필요한 다음 3단계를 한 경계로 묶는다.

- raw stereo source
- rectification
- software depth computation

공개 인터페이스 요약:

```cpp
class StereoPipeline {
public:
    enum class ReferenceView { Left, Right };

    bool open(const StereoRectifyParams& rectify_params,
              const StereoParams& depth_params,
              std::unique_ptr<ICalcDepth> depth_engine = {});
    void close();
    bool isOpen() const;
    // 이유를 결과로 돌려주는 진입점
    Status lastStatus() const;
    Status openWithStatus(const StereoRectifyParams& rectify_params, const StereoParams& depth_params,
                          std::unique_ptr<ICalcDepth> depth_engine = {});
    Status grabWithStatus(Frame& out);

    void setSource(std::shared_ptr<IStereoRawSource> source);
    std::shared_ptr<IStereoRawSource> source() const;
    void setReferenceView(ReferenceView view);   // depth 기준 카메라
    void setSkipRectification(bool enabled);     // 이미 정렬된 입력
    bool setRectifyCorrection(const RectifyCorrection& correction);   // 재캘리브레이션 보정 (live)
    RectifyCorrection rectifyCorrection() const;
    const StereoRectifyParams& rectifyParams() const;

    bool grab(Frame& out);
    bool process(const StereoFrame& stereo, Frame& out);
    bool process(const ImageBuffer& left, const ImageBuffer& right, Frame& out);
    // 두 단계를 따로 호출하면 정렬과 depth 계산을 다른 스레드에서 실행할 수 있다
    bool rectifyStage(const StereoFrame& stereo, RectifiedFrame& out);
    bool depthStage(const RectifiedFrame& in, Frame& out);
    bool prefersCudaInput(int width, int height) const;
    PixelFormat preferredInputFormat() const;

    Intrinsics intrinsics() const;
    double baseline() const;
    void setFilterParams(const StereoParams& params);
    // Rectifier 의 버퍼, 이어서 depth 엔진의 버퍼. 첫 프레임 이후에 호출한다.
    std::vector<MemoryItem> memoryUsage() const;
};
```

### 5.1 역할

```mermaid
flowchart LR
    SRC["IStereoRawSource"] --> STF["StereoFrame"]
    STF --> RECT["Rectifier"]
    RECT --> LR["rectified left/right"]
    LR --> DEPTH["ICalcDepth"]
    DEPTH --> FR["Frame"]
```

- `grab(Frame&)`: source 에서 직접 `StereoFrame`을 받아 정렬 + depth 계산까지 수행
- `process(const StereoFrame&, Frame&)`: 이미 캡처된 stereo pair 에 대해 정렬 + depth 계산 수행
- `process(const ImageBuffer&, const ImageBuffer&, Frame&)`: 가장 낮은 수준의 좌/우 버퍼 기반 처리

즉, `StereoPipeline` 은 `ICalcDepth` 보다 한 단계 위의 편의 계층이며, stereo source 쪽과
software depth 계산 쪽을 접착한다.

### 5.2 open / close / source 연결

- `open(rectify_params, depth_params, depth_engine)`
  - `Rectifier` 생성 및 준비
  - `depth_engine` 가 비어 있으면 기본으로 `"sgbm"` 생성
  - depth backend open
- `setSource()`
  - `IStereoRawSource` 연결
- `close()`
  - depth backend close
  - rectifier 및 내부 resize 버퍼 해제

### 5.3 메타 전달

`process(const StereoFrame&, Frame&)` 는 실제 depth 계산이 끝난 후:

```cpp
out.copyCaptureMetaFrom(stereo);
```

를 호출한다.

이 의미는:

- stereo source 가 만든 `timestamp_ns`
- stereo source 가 만든 `seq`

를 depth 결과 `Frame` 으로 그대로 옮긴다는 뜻이다.

따라서 stereo 경로도 hardware depth camera 경로와 동일하게 **capture 메타 보존 계약**을 가진다.

### 5.4 입력 크기 불일치 시 동작

`StereoPipeline::rectifyStage()` 는 입력 크기가 캘리브레이션 모드의 창(정렬기 입력 크기)과 다르면 **그 프레임을 정렬하지 않고 거부한다.** 이유는 크기별로 한 번
경고 로그(`CNDCAM_LOG_WARN`)로 남긴다.

```mermaid
flowchart LR
    IN["left/right input"] --> SIZE{"calibration window 와 같은 크기?"}
    SIZE -->|예| RECT["Rectifier::rectify"]
    SIZE -->|아니오| REJ["거부 (크기별 한 번 경고)"]
    RECT --> CALC["ICalcDepth::calc"]
```

크기를 맞추려고 resize 하거나 일부를 잘라 내지 않는다. 다른 sensor mode 나 그 일부의 픽셀에 다른 창의
카메라 모델을 적용하게 되어, 결과는 그럴듯해 보이지만 틀리기 때문이다.
캘리브레이션 툴(cndcam_calibration_tool)이 같은 프레임을 거부하므로 SDK 도 같은 판정을 한다. 입력은
캘리브레이션 모드가 읽는 창 그대로, 즉 그 sensor mode 로 연 프레임이어야 한다. 화각은 crop 이 아니라
캘리브레이션 파일의 모드별 `rect` 값(툴의 alpha/min-crop 처리 결과)이 정한다.

### 5.5 현재 위치

`StereoPipeline` 은 "하드웨어 depth 카메라처럼 `Frame` 을 뽑아 주는 소프트웨어 stereo depth
조합기"에 가깝다. 즉, raw stereo 경로를 hardware depth 경로와 최대한 비슷한 형태로 감싸는 역할을 한다.

---

## 6. StereoParams

```cpp
struct StereoParams {
    int        width  = 1280, height = 720, fps = 30;
    Intrinsics left_intrinsics;   // 좌 카메라 내부 파라미터
    Intrinsics right_intrinsics;  // 우 카메라 내부 파라미터
    double     baseline_m = 0.06; // 카메라 간 거리(rectified 기준)
    int        min_disparity = 0;
    int        num_disparities = 128;
    int        block_size = 5;
    double     downscale = 1.0;
    std::string disp_filter = "none";
    double     wls_lambda = 8000.0;
    double     wls_sigma = 1.5;
    double     conf_threshold = 0.0;
    bool       crop = false;
};
```

- 스테레오 뎁스 연산에 필요한 입력: 해상도/fps + **좌/우 intrinsics** + **baseline(기선거리)**.
- **baseline**: 시차(disparity)→거리 변환의 핵심 파라미터. `Z = fx · baseline / disparity` 형태로
  쓰인다(실제 알고리즘에서).
- `left_intrinsics.fx==0`(미설정)이면 SGBM 백엔드가 추정값을 사용하지만 메트릭 depth는 부정확하다.
- 실제 코드에는 매처/필터 튜닝을 위한 필드가 더 많이 포함되어 있으며, `StereoParams` 는 단순
  기하 파라미터 구조체가 아니라 **연산 정책까지 담는 설정 묶음**이다.

### 6.1 파라미터 그룹

| 그룹 | 대표 필드 | 의미 |
|---|---|---|
| 입력 기하 | `left_intrinsics`, `right_intrinsics`, `baseline_m` | 메트릭 depth 계산의 기준 |
| 매처 기본 | `min_disparity`, `num_disparities`, `block_size` | 시차 탐색 범위와 블록 매칭 크기 |
| 성능/해상도 | `downscale` | 연산 해상도 축소로 속도/품질 절충 |
| 매처 품질 | `uniqueness_ratio`, `speckle_window_size`, `disp12_max_diff` 등 | 노이즈/홀/오탐 조정 |
| disparity 후처리 | `disp_filter`, `wls_lambda`, `wls_sigma`, `conf_threshold` | WLS 기반 refinement |
| 출력 정리 | `crop` | 좌측 invalid disparity band 제거 |

### 6.2 `disp_filter` 의 의미

- `disp_filter = "none"` : disparity 필터 없음
- `disp_filter = "wls"` : WLS 적용 (SGBM 전용)

즉 사용자가 실제로 선택해야 하는 파라미터는 **`disp_filter` 하나**다.

### 6.3 출력과 후처리

엔진은 후처리 필터를 걸지 않는다. `Frame` 출력은 다음과 같다.

- `Frame.depth` : 엔진 결과(SGBM 은 WLS·confidence 마스크 포함)를 Z16 으로 변환한 depth
- `Frame.disparity` : 엔진의 disparity(DISPARITY_F32, px, 0=무효). SGBM 은 depth 와 같은 격자·출력 px, NSDNet 은 모델 출력 격자
- `Frame.disparity_baseline_m` : 정렬 baseline. `intrinsics.fx` 와 함께 f·B 를 준다

median/temporal/hole fill 같은 후처리는 호출자가 [cndcam_depthfilter](../cndcam_depthfilter/DESIGN.md)로
`Frame.depth`(또는 `Frame.disparity`)에 직접 건다.

> 설계 메모: 실제 스테레오 알고리즘은 보통 **rectified(정렬) 입력**을 가정한다. rectification/
> 캘리브레이션(좌/우 정렬)은 외부 알고리즘 또는 별도 단계의 책임이며, `StereoParams` 는 그 결과
> (정렬 기준 intrinsics + baseline)를 받는 자리다.

---

## 7. Factory 와 external 백엔드

```cpp
// backend: "sgbm" — OpenCV SGBM
//          "nsdnet", "ai", "external" — NSDNet (TensorRT 빌드 필요)
CNDCAM_API std::unique_ptr<ICalcDepth> createCalcDepth(std::string_view backend = "sgbm");
```

```mermaid
flowchart TB
    CALL["createCalcDepth(backend)"] --> SW{"backend"}
    SW -->|"sgbm"| S["make_unique&lt;SgbmStereoBackend&gt;()<br/>(CPU, CUDA 빌드는 GPU)"]
    SW -->|"nsdnet / ai / external"| E["NsdnetStereoBackend<br/>(빌드에 없으면 nullptr + 경고)"]
    SW -->|"그 외"| N["nullptr"]
```

### 7.1 SgbmStereoBackend — SGBM 스테레오 백엔드

정렬된 좌우 영상에서 시차와 depth를 계산하는 OpenCV SGBM 백엔드. NSDNet과 같은 `ICalcDepth` 계약을 사용한다.
`CNDCAM_WITH_CUDA` 와 OpenCV `cudastereo` 가 있는 빌드는 GPU(`cv::cuda::StereoSGM`)에서, 그 밖의 빌드는
CPU(`cv::StereoSGBM`)에서 매칭한다. 실행 중에 고르지 않으며 `sgbmCudaAvailable()` 과 `Frame::depth_compute` 가 어느 쪽인지
알려 준다. CUDA 경로의 제약(시차 범위 64/128/256, WLS 없음, P1/P2 는 `sgbm_cuda_p1`/`sgbm_cuda_p2`)은
[SGBM_BACKEND.md](SGBM_BACKEND.md) §12 에 있다.

```mermaid
flowchart LR
    LR["정렬 좌/우 (image_rect)"] --> G["그레이 변환"]
    G --> SGBM["cv::StereoSGBM 또는 cv::cuda::StereoSGM<br/>→ 시차 disparity"]
    SGBM --> Z["Z = fx·baseline / disparity<br/>→ depth(Z16, mm)"]
    L2["좌 이미지"] --> C["color(BGR8)"]
    Z & C --> F["Frame"]
```

- **입력 가정**: 좌/우가 이미 **rectified**(왜곡 제거 + 에피폴라 수평 정렬 → 1D 시차탐색 가능). 런타임 정렬은 `cndcam_rectify` 담당.
- **메트릭 depth**: `Z = fx·baseline / disparity`. 따라서 `open()` 에 **캘리브의 정렬 fx(`left_intrinsics.fx`) 와 `baseline_m`** 를 넘겨야 정확하다(0 이면 추정값 → 부정확, 경고).
- **튜닝**: `StereoParams` 의 `min_disparity`/`num_disparities`(16 배수)/`block_size`/`downscale`/`disp_filter` 등으로 매처와 후처리를 조정한다.
- **출력**: `depth`=Z16(mm, `depth_scale=0.001`), `disparity`=DISPARITY_F32(depth 와 같은 격자, 출력 px), `disparity_baseline_m`, `color`=좌 이미지(BGR8), `distortion_model=None`(정렬 입력), optional `confidence`=GRAY8.
- **confidence 출력**: WLS 사용 시 confidence map을 활용하고, 그렇지 않으면 valid disparity mask 기반으로 0~255 confidence 를 구성한다. 다운스트림 평가/마스킹/후속 필터링에 사용할 수 있다.
- **성격**: GPU 추론 엔진(TensorRT) 없이 쓸 수 있는 선택지. NSDNet과 같은 `ICalcDepth` 계약으로 공존한다.

### 7.2 런타임 필터 재설정

`ICalcDepth` 는 기본 no-op 인 `setFilterParams()` 를 갖고 있고, `SgbmStereoBackend` 는 이를 override 한다.

```mermaid
flowchart LR
    UI["런타임 UI / callback"] --> SET["setFilterParams(params)"]
    SET --> APPLY["필터 계열 파라미터만 반영"]
    APPLY --> KEEP["matcher 재생성 없이 유지"]
```

- 런타임에서 바꿀 수 있는 것은 WLS 계열이다.
  - `disp_filter`
  - `wls_lambda`, `wls_sigma`
  - `conf_threshold`
- matcher 재생성이 필요한 값은 대상이 아니다.
  - `fx`
  - `baseline_m`
  - `num_disparities`
  - `block_size`
  - `downscale`

즉, 필터 비교/토글은 재오픈 없이 가능하지만, 핵심 stereo matcher 형상 자체를 바꾸는 값은
재오픈 대상으로 남겨 둔다.

### 7.3 데모 앱에서 어떻게 확인하나

`cndcam-viewer` 의 CNS 세션(`apps/session/cns_session.cpp`)이 이 경로를 한 번에 묶는다.

- 기본값은 `disp_filter=none`
- 뷰어에서는 Controls 패널의 SGBM 행(WLS On/Off)으로 비교할 수 있다
- 후처리 필터는 뷰어의 Depth > Post-Processing 에서 켠다(엔진 설정이 아니다)

패널, cndcam_config.yaml, preset 키 전체는 [../../apps/CNDCAM_VIEWER.md](../../apps/CNDCAM_VIEWER.md)에 따로 정리되어 있다.

### 7.4 NSDNet 선택과 실패 처리

`nsdnet`, `ai`, `external`은 모두 NSDNet 백엔드의 이름이다. `CNDCAM_HAS_NSDNET`이
없는 빌드에서는 경고와 함께 nullptr를 반환하므로 생성 결과를 확인한다. `external`은
미구현 자리표시자가 아니다.

## 8. 외부 알고리즘 드롭인 전략

새 계산 엔진은 `ICalcDepth`를 구현하고 factory에 별도의 이름을 등록한다. 이미 NSDNet을
가리키는 `external` 별칭을 재사용하면 기존 호출의 의미가 달라지므로 주의한다.

1. 정렬 좌우 입력을 처리하고 `Frame`과 intrinsics를 채우는 백엔드 구현.
2. Z16 값과 `depth_scale`의 단위 계약, CPU/CUDA 입력 지원 여부 명시.
3. factory 분기와 CMake 소스·의존성 추가.
4. 호출 애플리케이션에서 생성 실패, Status, 출력 수명과 성능 확인.

ROS 2 에서는 이 저장소의 `cndcam_ros` 패키지(`ros2/`)가 같은 공개 C++ API 로 `stereo_depth_node` 를 만든다
([ros2/DESIGN_KO.md](../../ros2/DESIGN_KO.md)).

---

## 9. Jetson + CUDA

- factory는 `sgbm`과 build-time 조건부 `nsdnet`을 지원한다.
- `ICalcDepth`는 기본 host `calc()` 외에 optional CUDA 입력 capability를 제공한다.
- `StereoPipeline`은 backend가 CUDA 입력을 지원하면 CUDA rectification 결과를 직접 전달한다.
- 소스가 device 뷰(`StereoFrame::cuda_left/right`)를 주면 host 업로드 없이 그대로 rectify 한다.
  캡처 크기가 rectification 크기와 같고, backend 가 CUDA 입력을 받을 때만이며,
  하나라도 어긋나면 host 쌍으로 내려간다.
- `StereoPipeline::prefersCudaInput(w, h)` 가 그 판정을 미리 답한다. 소스가 host download 를
  끌지 결정할 때 쓰라고 있는 것이다(`IStereoHostFrames`).
- host 쌍이 비어 있는데 device 경로도 못 탄 프레임은 `process()` 가 false 를 반환하고, 그
  이유를 한 번 로그로 남긴다. 조용한 false 는 카메라가 멈춘 것처럼 보이기 때문이다.
- 빌드 옵션은 `CNDCAM_WITH_CUDA`(CUDA 정렬·SGBM GPU 경로)와 `CNDCAM_WITH_NSDNET`(TensorRT)이다.


---


## 10. 빌드 구성

| 항목 | 내용 |
|---|---|
| 타깃 | `calcdepth` (별칭 `cndcam::calcdepth`, SHARED) |
| 의존 | `cndcam::core`, `cndcam::depthcam`, `cndcam::rectify`, OpenCV(core/imgproc/calib3d/ximgproc). `CNDCAM_WITH_CUDA`: CUDA Toolkit, OpenCV cudawarping/cudaimgproc, 있으면 cudastereo(SGBM GPU 경로). `CNDCAM_WITH_NSDNET`: TensorRT(nvinfer, nvinfer_plugin, `CNDCAM_TENSORRT_ROOT`) |
| 항상 포함 | `sgbm_stereo_backend` |
| 조건부 | `sgbm_cuda`(SGBM GPU 경로), `nsdnet_stereo_backend` + `trt/`(NSDNet), `nsdnet_cuda`(NSDNet + CUDA) |
| 패키징 | `cndcam_calcdepthConfig.cmake` (`find_dependency(cndcam_core)`) |
| export | `EXPORT_NAME calcdepth` → `cndcam::calcdepth` 링크 이름 통일 |

- 공개 API 는 `Frame`/`ICalcDepth`/`StereoPipeline` 만 노출(OpenCV PRIVATE) → cndcam_depthcam 과 동일 ABI 원칙.

---

## 11. 부록

### 11.1 파일 맵

```
cndcam_calcdepth/
├─ include/cndcam/
│  ├─ icalc_depth.hpp          # ICalcDepth (calc(left,right), calcCuda), ICudaInputLease
│  ├─ stereo_pipeline.hpp      # Stereo source + rectify + calc 조합 계층
│  ├─ stereo_params.hpp        # StereoParams (intrinsics, baseline, 매처·필터·모델 설정)
│  └─ calc_depth_factory.hpp   # createCalcDepth("sgbm"|"nsdnet"), sgbmCudaAvailable()
├─ src/
│  ├─ factory.cpp              # 백엔드 분기 (sgbm / nsdnet 및 별칭)
│  ├─ stereo_pipeline.cpp      # StereoPipeline 구현
│  ├─ frame_internal.hpp       # wrapFrame (cv::Mat→Frame, cndcam_depthcam 과 독립 복제)
│  └─ backends/
│     ├─ sgbm_stereo_backend.*     # 정렬 좌/우 → SGBM → Z16 depth
│     ├─ sgbm_cuda.{hpp,cpp,cu}    # SGBM GPU 경로 (cv::cuda::StereoSGM)
│     ├─ sgbm_cuda_limits.hpp      # GPU 경로의 시차 범위·8/4 경로·다운스케일 크기 규칙
│     ├─ nsdnet_stereo_backend.*   # 정렬 좌/우 → TensorRT NSDNet → Z16 depth
│     ├─ nsdnet_cuda.{hpp,cu}      # NSDNet device 경로 커널 (입력 텐서 준비, disparity → depth)
│     ├─ nsdnet_input_pack.hpp     # 정렬 좌우 쌍 → 엔진 입력 텐서(NCHW) 배치
│     ├─ nsdnet_input_bin.hpp      # 파일의 FP32 입력 텐서 읽기 (StereoParams::model_input_bin)
│     ├─ nsdnet_output_geometry.hpp # 결과 해상도(output_width/height)와 intrinsics 계산
│     ├─ nsdnet_shim/              # TensorRT 래퍼가 쓰는 로그 shim
│     └─ trt/TensorRTInference.*   # TensorRT 엔진 로드·추론
├─ cmake/cndcam_calcdepthConfig.cmake.in
└─ CMakeLists.txt
```

### 11.2 설계 원칙 요약 (한 줄)

| 요소 | 한 줄 |
|---|---|
| **cndcam_depthcam 과 경계** | depth 계산 주체로 분기 — 장치=cndcam_depthcam, 호스트SW=cndcam_calcdepth |
| **calc(left,right)** | 캡처와 연산을 분리 — 같은 연산을 실HW/데이터셋에 적용 |
| **StereoPipeline** | stereo source + 정렬 + depth 연산을 하나의 `Frame` 출력 경계로 조합 |
| **StereoParams** | intrinsics + baseline + matcher/filter 정책 (정렬 입력 가정) |
| **백엔드 선택** | SGBM 또는 NSDNet을 같은 ICalcDepth 계약으로 사용 |
| **SGBM 실연산** | 정렬 좌/우 영상으로 시차와 메트릭 depth + confidence 계산 |
| **Z16-mm 계약** | 어떤 알고리즘이든 출력은 Z16 millimeter 정규화 → 다운스트림 무수정 |


---

*작성: 2026-06-30 · 마지막 검토: 2026-12-10 · CNDCAM SDK / cndcam_calcdepth 설계 문서*
