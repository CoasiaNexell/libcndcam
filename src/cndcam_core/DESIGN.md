# cndcam_core 설계·구현 문서

> CNDCAM SDK 의 **기반(foundation) 라이브러리**. 모든 상위 라이브러리(cndcam_depthcam,
> cndcam_calcdepth, cndcam_imageviewer)와 ROS 노드가 공유하는 **공통 데이터 타입과 검증 지표**를
> 정의한다. **header-only**, ROS·OpenCV·CUDA 헤더에는 의존하지 않는다. ISP 설정 타입에는 **Nexell SW ISP 공개 헤더**가 필요하다.
>
> 이 문서는 cndcam_core 의 **기능·구조·동작 방식**, 핵심 타입(`FrameMeta` / `Frame` /
> `StereoFrame` / `ImageBuffer` / `Intrinsics` / `OpenParams` / `StereoOpenParams`)의 **설계 의도와 이유**, **핵심 알고리즘(depth_metrics 의
> 백분위 기반 검증)**, **header-only INTERFACE 라이브러리로 구성한 이유**, 그리고 SDK 전체에서
> 코어를 분리한 **의존성 설계 철학**을 상세히 설명한다.
>
> 관련: [DESIGN.md](../cndcam_depthcam/DESIGN.md),
> 상위 개요 [readme](../../readme.md).

---

## 목차

1. [개요와 역할](#1-개요와-역할)
2. [전체 구조](#2-전체-구조)
3. [ImageBuffer 와 PixelFormat — 비소유 뷰](#3-imagebuffer-와-pixelformat)
4. [Frame / StereoFrame / FrameMeta 와 holder — 소유 모델](#4-frame--stereoframe--framemeta-와-holder)
5. [Intrinsics 와 DistortionModel](#5-intrinsics-와-distortionmodel)
6. [OpenParams / StereoOpenParams 와 DeviceModel](#6-openparams--stereoopenparams-와-devicemodel)
7. [핵심 알고리즘 — depth_metrics](#7-핵심-알고리즘--depth_metrics)
8. [export.hpp 와 CNDCAM_API](#8-exporthpp-와-cndcam_api)
9. [header-only INTERFACE 라이브러리 — 구성과 이유](#9-header-only-interface-라이브러리)
10. [왜 코어를 분리했는가 — 의존성 설계](#10-왜-코어를-분리했는가)
11. [GPU 및 stereo capture 계약](#11-gpu-및-stereo-capture-계약)
12. [사용·확장 가이드](#12-사용확장-가이드)
13. [부록 — 파일 맵 / 타입 요약 / 설계 원칙](#13-부록)

---

## 1. 개요와 역할

### 1.1 cndcam_core 가 담당하는 것

```mermaid
flowchart TB
    CORE["cndcam_core<br/>(header-only, 공통 타입)"]
    CORE --> T["공통 타입<br/>FrameMeta / Frame / StereoFrame / ImageBuffer / Intrinsics / OpenParams / StereoOpenParams"]
    CORE --> M["검증 지표<br/>depth_metrics (computeDepthMetrics / evaluate)"]
    CORE --> E["가시성 매크로<br/>CNDCAM_API"]

    DEPTH["cndcam_depthcam"] --> CORE
    CALC["cndcam_calcdepth"] --> CORE
    VIEW["cndcam_imageviewer"] --> CORE
    ROS["cndcam_ros (ROS 2)"] --> CORE
    TOOLS["tests"] --> CORE
```

- **역할**: SDK 의 모든 모듈이 주고받는 **공통 언어(데이터 계약)** 를 정의한다.
- **위치**: 의존성 그래프의 **최하단**. 상위 모듈이 코어의 공통 타입을 사용한다. 코어의 ISP 설정은 Nexell SW ISP 공개 헤더를 참조한다.
- **불변식**: ROS·OpenCV·V4L2 등 **어떤 무거운 의존성도 포함하지 않는다** →
  Windows/Linux/임베디드/CI 어디서나 부담 없이 포함 가능.

### 1.2 왜 이 타입들이 코어에 있어야 하는가

`Frame` 을 카메라가 만들고(cndcam_depthcam), 뷰어가 표시하고(cndcam_imageviewer), ROS 가 발행한다.
세 모듈이 **같은 `Frame` 정의를 공유**해야 추가 변환·복사 없이 흐른다. 만약 각자 자기 타입을
정의하면 모듈 경계마다 변환 코드가 생기고 결합이 늘어난다. → 공통 타입을 **단일 출처(코어)** 에 둔다.

---

## 2. 전체 구조

cndcam_core 는 공개 헤더 8개와, 구성 때 만들어지는 `build_config.hpp`, 내부용 `detail/portable_crt.hpp` 로 구성된다.
아래 그림은 데이터 타입의 중심인 네 헤더만 보인다. 전체는 표와 [13.1](#131-파일-맵)에 있다.

```mermaid
flowchart LR
    subgraph CORE["cndcam_core/include/cndcam/"]
        IB["image_buffer.hpp<br/>PixelFormat, ImageBuffer"]
        TY["types.hpp<br/>FrameMeta, Frame, StereoFrame,<br/>Intrinsics, OpenParams, StereoOpenParams,<br/>DeviceFamily, DeviceModel, DistortionModel"]
        DM["depth_metrics.hpp<br/>DepthMetrics, ValidationCriteria,<br/>Verdict, compute/evaluate"]
        EX["export.hpp<br/>CNDCAM_API"]
    end
    TY -->|include| IB
    DM -->|include| IB
    note["의존 방향: types/metrics → image_buffer<br/>ISP 설정은 Nexell SW ISP 공개 헤더 참조"]
```

| 헤더 | 내용 | 외부 의존 |
|---|---|---|
| `image_buffer.hpp` | `PixelFormat` enum, `ImageBuffer`(비소유 뷰) | `<cstdint>` |
| `types.hpp` | `FrameMeta`, `Frame`, `StereoFrame`, `Intrinsics`, `OpenParams`, `StereoOpenParams`, `DeviceFamily`, `DeviceModel`, `DistortionModel`, `MemoryItem` | `<memory>`, `<string>` |
| `depth_metrics.hpp` | depth 정상성 지표·판정 (알고리즘) | `<vector>`, `<cmath>`, `<algorithm>` |
| `export.hpp` | 크로스플랫폼 심볼 가시성 매크로 | — |
| `stereo_calibration.hpp` | `StereoCalibration`, `StereoRectifyParams` 등 스테레오 카메라 모델(길이 단위 m) | `types.hpp` |
| `status.hpp` | `StatusCode`, `Status`, `Result` (§6.1) | `<string>` |
| `logging.hpp` | `LogLevel`, `setLogLevel`, `setLogCallback`, `CNDCAM_LOG_*` (§6.1) | `status.hpp` |
| `isp_config.hpp` | Nexell SW ISP 설정 타입 재노출. SW ISP 빌드에서만 설치 | Nexell SW ISP 공개 헤더 |
| `build_config.hpp` (생성) | `CNDCAM_WITH_SWISP` 등 이 빌드의 구성 값. 헤더와 함께 설치 | — |
| `detail/portable_crt.hpp` | `getenv` 같은 CRT 호출의 플랫폼 래퍼. 공개 API 아님 | — |

공통 타입은 표준 라이브러리를 사용하며, `isp_config.hpp`는 Nexell SW ISP 설정 타입을 재노출한다.
OpenCV·ROS 타입은 공개하지 않으며, 설정 타입 사용만으로 SW ISP 런타임 링크가 필요하지는 않다.

---

## 3. ImageBuffer 와 PixelFormat

### 3.1 정의

```cpp
enum class PixelFormat : int {
    Unknown = 0,
    BGR8, RGB8, YUYV, NV12, GRAY8,   // color
    Z16,        // 16bit unsigned, 원시 단위 (depth_scale 로 m 환산)
    DEPTH_F32,  // 32bit float, meters
    BAYER_GRBG16, BAYER_RGGB16, BAYER_BGGR16, BAYER_GBRG16,   // ISP 전 raw Bayer (16bit)
    DISPARITY_F32 // 32bit float disparity, 모델 출력 픽셀 단위
};

struct ImageBuffer {
    const uint8_t* data   = nullptr; // 첫 픽셀 포인터 (비소유)
    int            width  = 0;
    int            height = 0;
    int            stride = 0;        // 한 행의 바이트 수 (row pitch)
    PixelFormat    format = PixelFormat::Unknown;
    bool empty() const { return data == nullptr || width == 0 || height == 0; }
};
```

### 3.2 설계 핵심 — "비소유 뷰(non-owning view)"

`ImageBuffer` 는 픽셀 메모리를 **소유하지 않는다.** 단지 "어디에, 얼마만큼, 어떤 포맷으로" 있는지
가리키는 **뷰**다. 수명은 `FrameMeta::holder` 가 책임진다(§4).

```mermaid
flowchart LR
    IB["ImageBuffer<br/>data / width / height / stride / format"]
    IB -.->|"가리킴(비소유)"| MEM["실제 픽셀 메모리<br/>(소유는 FrameMeta.holder)"]
    note["복사해도 픽셀이 복제되지 않음<br/>→ 가볍고, 소유권 혼동 없음"]
```

### 3.3 왜 이렇게 설계했는가

1. **stride 분리** — `width*채널` 이 아니라 별도 `stride`(row pitch)를 둔다. 정렬/패딩이 있는
   버퍼(GPU/벤더 프레임)도 그대로 표현 가능.
2. **포맷 자기서술** — 버퍼가 스스로 포맷(`PixelFormat`)을 들고 있어, 수신 측이 별도 정보 없이 해석.
   color(BGR8/YUYV…)와 depth(Z16/F32)를 **하나의 enum** 으로 통합 → 같은 타입으로 다룬다.
3. **OpenCV 비노출** — `cv::Mat` 대신 plain 포인터로 표현 → 공개 ABI 가 OpenCV 에 독립(§10).
4. **DCAM 대비** — eSP876 의 color 출력 YUY2 = `PixelFormat::YUYV` 로 그대로 매핑된다.

---

## 4. Frame / StereoFrame / FrameMeta 와 holder

### 4.1 정의

```cpp
struct FrameMeta {
    uint64_t    timestamp_ns = 0;
    uint64_t    seq          = 0;
    // 픽셀 메모리 소유자 (구현 세부 은닉: 내부적으로 cv::Mat 등을 담는다)
    std::shared_ptr<void> holder;

    void setCaptureMeta(uint64_t timestamp, uint64_t sequence);
    void copyCaptureMetaFrom(const FrameMeta& other);
};

struct Frame : public FrameMeta {
    ImageBuffer color;       // 비소유 뷰. 비어 있을 수 있다 (depth 단독 모드)
    ImageBuffer color_right; // 두 번째 눈. 쌍+depth 모드만 채운다
    ImageBuffer depth;       // 생산자가 만든 depth 비소유 뷰 (라이브러리는 필터를 걸지 않는다)
    ImageBuffer confidence;  // Optional per-pixel confidence (GRAY8)
    Intrinsics  intrinsics;
    ImageBuffer disparity;   // optional 엔진 disparity (DISPARITY_F32, px)
    double      disparity_baseline_m; // 정렬 baseline. fx 와 함께 Z <-> disparity 변환
};

struct StereoFrame : public FrameMeta {
    ImageBuffer      left;        // 비소유 뷰. device 전용 캡처에서는 비어 있을 수 있다
    ImageBuffer      right;       // 위와 같다
    CudaImageBuffer  cuda_left;   // 같은 픽셀의 device 뷰. 소스가 GPU 로 캡처할 때만
    CudaImageBuffer  cuda_right;
    StereoIntrinsics intrinsics;
    StereoCaptureMeta capture;    // 좌우 timestamp/sequence/pair delta
};
```

> **`left`/`right` 도 비어 있을 수 있다.** device 로 캡처하는 소스는 같은 프레임을 host 와
> device 양쪽으로 내주지만, 소비자가 `IStereoHostFrames`(cndcam_depthcam) 로 host 사본을
> 끄면 download 를 건너뛰고 `cuda_left/cuda_right` 만 채운다. host 이미지를 읽는 소비자는
> `left.empty()` 를 확인해야 한다.

> **`color` 는 비어 있을 수 있다.** eSP876 의 depth 단독 모드는 컬러 스트림을 아예
> 만들지 않으므로, 소비자는 `color.empty()` 를 확인해야 한다. `color_right` 는 스테레오
> 쌍과 depth 를 함께 주는 모드에서만 채워지고, 그때 `color` 가 왼눈이다. GMSL 카메라는
> 디바이스당 raw 이미지 하나를 올리므로 둘 다 건드리지 않는다.

### 4.2 소유 모델 — holder 가 픽셀을 소유

`color`/`depth` 는 뷰일 뿐, 실제 메모리는 `holder`(`shared_ptr<void>`)가 소유한다.
타입을 `void` 로 둔 이유: 공개 헤더가 **무엇이 소유하는지(예: cv::Mat) 알 필요가 없게** 하기 위함.

```mermaid
flowchart TB
    subgraph PUB["Frame (공개 헤더)"]
        C["color: ImageBuffer (뷰, 비어 있을 수 있음)"]
        CR["color_right: ImageBuffer (선택, 두 번째 눈)"]
        D["depth: ImageBuffer (raw 뷰)"]
        CF["confidence: ImageBuffer (선택 뷰)"]
        H["holder: shared_ptr&lt;void&gt;"]
    end
    subgraph IMPL["내부 (.cpp 전용, 코어는 모름)"]
        MP["MatPair { cv::Mat color; cv::Mat color_right; cv::Mat depth; }"]
    end
    H -->|소유| MP
    C -.->|data 포인터가 가리킴| MP
    CR -.->|data 포인터가 가리킴| MP
    D -.->|data 포인터가 가리킴| MP
    CF -.->|data 포인터가 가리킴| MP
```

### 4.3 수명·복사 규칙

```mermaid
sequenceDiagram
    participant P as 생산자 (어댑터)
    participant F as Frame
    participant Cn as 소비자 (뷰어/ROS)
    P->>F: wrapFrame() — MatPair 를 holder 에 담고 뷰 채움
    F-->>Cn: Frame 전달 (얕은 복사: 포인터 + shared_ptr 카운트++)
    Note over Cn: holder 가 살아있는 한 color/depth 픽셀 유효
    Cn->>Cn: Frame 소멸 → shared_ptr 카운트--
    Note over F: 마지막 참조 소멸 시 픽셀 해제
```

- **얕은 복사**: `Frame` 복사는 포인터 + `shared_ptr` 참조카운트 증가만. 픽셀 복제 없음 → 저렴.
- **수명 안전**: `holder` 가 살아있는 동안 `data` 포인터가 유효함이 보장된다. 여러 소비자가
  동시에 들고 있어도 마지막 참조가 사라질 때 해제(zero-copy 파이프의 토대).
- **메타 공통화**: `timestamp_ns` / `seq` / `holder` 는 `FrameMeta` 에 모여 `Frame` 과
  `StereoFrame` 이 같은 계약을 공유한다. 덕분에 stereo source → depth pipeline 으로 메타를
  전달할 때 `copyCaptureMetaFrom()` 같은 공통 경로를 사용할 수 있다.
- **원본만 담는다**: `Frame.depth` 는 장치나 depth 엔진이 만든 그대로다. 라이브러리는 후처리 필터를 걸지 않고,
  필터는 응용이 `cndcam_depthfilter` 로 건다. 이를 위해 생산자는 아는 한 `disparity_baseline_m` 를 채운다
  (CND 칩, 호스트 스테레오 모두). 호스트 스테레오는 `Frame.disparity` 도 내보낼 수 있다.
- **선택 confidence**: `Frame.confidence` 는 depth 와 픽셀 정렬된 optional `GRAY8` 신뢰도 맵이다.
  backend 가 제공하지 않으면 비어 있고, 제공하면 후속 마스킹/융합/품질 비교에 사용할 수 있다.

> 실제 픽셀↔holder 연결은 각 라이브러리의 내부 헬퍼 `wrapFrame()`(`frame_internal.hpp`)이 수행한다.
> 코어는 "holder 가 소유한다"는 **계약만** 정의하고 구현은 모른다.

---

## 5. Intrinsics 와 DistortionModel

### 5.1 정의

```cpp
enum class DistortionModel : int {
    None = 0,            // 왜곡 없음/이미 rectified → ROS ""
    PlumbBob,            // Brown-Conrady 5계수 → "plumb_bob"
    RationalPolynomial,  // 8계수 → "rational_polynomial"
    Equidistant          // fisheye → "equidistant"
};

enum class CalibrationSource : int {
    Unknown = 0,   // 밝히지 않음. 메트릭 용도로 신뢰 불가
    Estimated,     // 프레임 기하에서 유도. 측정값이 아니다
    HostFile,      // 호스트의 캘리브 파일
    DeviceFlash,   // eSP876 모듈의 플래시에서 읽음 (CND)
    DeviceEeprom,  // GMSL 모듈의 EEPROM 에서 읽음 (CNS)
};

struct Intrinsics {
    int    width = 0, height = 0;
    double fx = 0, fy = 0, cx = 0, cy = 0;
    double depth_scale = 0.001;  // 원시 depth 단위 → meters (Z16 보통 1mm=0.001)
    DistortionModel distortion_model = DistortionModel::None;
    double          distortion[5] = {0,0,0,0,0}; // k1,k2,p1,p2,k3
    CalibrationSource calibration_source = CalibrationSource::Unknown;
};
```

### 5.2 역할과 설계 의도

- **카메라 내부 파라미터를 Frame 에 동반**시킨다. 핀홀 모델(`fx,fy,cx,cy`) + 왜곡계수 + depth 스케일.
- **`depth_scale` 동반**이 핵심: depth 원시값(Z16)을 미터로 환산하는 계수를 프레임이 들고 다녀,
  소비자가 카메라 종류를 몰라도 `m = raw * depth_scale` 로 통일 해석(§7, cndcam_depthcam Z16-mm 계약).
- **DistortionModel 추상화**: 캘리브레이션의 왜곡 표현(plumb_bob, rational polynomial, equidistant)을 공통 enum 으로 매핑.
  다운스트림(ROS `CameraInfo.distortion_model`)이 벤더 무관하게 사용.
- **`calibration_source` 동반**: 같은 `fx` 라도 뒤에 선 근거가 다르고, **숫자만 보아서는
  구분되지 않는다.** 캘리브 파일 없는 GMSL 소스는 `fx = width × 0.8` 이라는 그럴듯한 값을
  내고, eSP876 은 모듈 플래시에서 디코드한 값을 낸다. 메트릭 출력(포인트클라우드, 호버
  판독, 밀리미터 단위 전부)의 정확도가 여기에 달려 있으므로 로그가 아니라 **데이터와 함께
  이동**한다. 기본값이 `Unknown` 인 이유는, 아직 출처를 말하도록 고치지 않은 백엔드가
  측정한 백엔드로 오인되지 않게 하기 위해서다. `isMeasured()` 는 `HostFile`,
  `DeviceFlash`, `DeviceEeprom` 에만 참이다.
  - `StereoIntrinsics` 에도 같은 필드가 있다. `baseline_m` 이 어느 눈에도 속하지 않으므로,
    스테레오 모델 전체의 출처를 물을 때는 그쪽을 읽는다.

```mermaid
flowchart LR
    subgraph 핀홀["3D→2D 투영 (포인트클라우드 생성에 사용)"]
        E1["u = fx · X/Z + cx"]
        E2["v = fy · Y/Z + cy"]
        E3["역투영: X=(u-cx)·Z/fx ..."]
    end
    INTR["Intrinsics"] --> 핀홀
    INTR -->|"distortion_model 매핑"| ROS["ROS CameraInfo<br/>plumb_bob / equidistant ..."]
```

> 이 역투영 식이 cndcam_imageviewer 의 `buildCloud`(depth+intrinsics → 3D 포인트클라우드)에서 그대로 쓰인다.

---

## 6. OpenParams / StereoOpenParams 와 DeviceModel

```cpp
enum class DeviceModel : int {
    CND100 = 0,
    CND110 = 1,
    CNS100 = 2,
    CNS101 = 3
};

struct OpenParams {
    DeviceModel model  = DeviceModel::CND100;
    int         width  = 0, height = 0, fps = 0;   // 0 = 장치 기본값
    std::string serial;          // 다중 카메라 중 특정 시리얼/장치 선택 (빈 값=첫 장치)
    bool        align_to_color = true; // depth→color 정렬 여부 (지원 백엔드만)
};

struct StereoOpenParams {
    DeviceModel model  = DeviceModel::CNS100;
    int         width  = 0, height = 0, fps = 0;   // 눈 하나 기준. 0 = 모델 기본값
    std::string left_serial;     // 빈 값 = 모델의 노드 (CNS: 왼쪽 101, 오른쪽 100)
    std::string right_serial;
    bool        swap_lr = false;
    PixelFormat preferred_format = PixelFormat::BGR8;
    int         sensor_mode = -1;
    // isp (SW ISP 빌드), module_profile, white_balance_calibration, usage_profile ...
};
```

- 카메라를 여는 **요청 사양**. 해상도/fps/시리얼/정렬 토글/제품모델.
- `align_to_color`: true=RGBD 정렬(정확, CPU↑), false=비정렬(빠름, 임베디드 유리). 미지원 백엔드는 무시.
- `serial`: 여러 카메라 중 하나를 고른다(빈 값 = 첫 장치). 값의 해석(장치 시리얼, 장치 노드 경로 `/dev/videoN` 등)은 백엔드가 정한다.
- `model`: public API 에서 사용하는 공식 제품 selector. 현재 `CND100`/`CND110`은 depth camera 경로, `CNS100`/`CNS101`은 stereo raw-source 경로로 매핑된다.
- `StereoOpenParams`: hardware depth camera 가 아닌 stereo raw source 의 오픈 요청 사양이다.
  좌/우 입력 식별자(눈마다 장치 하나), 좌우 swap, 센서 모드, ISP 설정 같은 stereo 캡처 정책을 담는다.

---

### 6.1 Status / Result 와 로깅

모든 모듈이 같은 에러 타입을 쓰도록 코어가 정의한다 (`status.hpp`, `logging.hpp`).

- `StatusCode` — `Ok, InvalidParam, DeviceNotFound, DeviceBusy, PermissionDenied, Timeout, BackendError,
  NotSupported, Disconnected, IoError, CalibError, InternalError`. C API 의 `cndcam_status_t` 와 같은 값이다.
- `Status` — 코드 + 상황별 메시지 + 시스템 코드(errno/`GetLastError`). `Result<T>` 는 값 또는 `Status`.
  `std::error_code` 대신 쓰는 이유: 코드 하나로는 "어느 장치에서 무엇이 모자랐는지" 를 담을 수 없고,
  예외 없이 DLL 경계를 넘길 수 있어야 하기 때문이다(필요하면 `std::error_code` 로의 변환을 얹을 수 있다).
- 로깅 — `CNDCAM_LOG_{DEBUG,INFO,WARN,ERROR}(tag, 스트림식)`. 라이브러리는 `std::cerr` 에 직접 쓰지 않는다.
  `setLogCallback()`/`setLogLevel()` 은 스레드 안전하다(콜백은 락 아래에서 교체되고 `shared_ptr` 로 넘겨져,
  로그 호출 중에 교체되어도 그 호출은 시작한 콜백으로 끝난다).
- 보조 — `beginOperation()` / `takeFailure()` / `codeFromErrno()` / `CNDCAM_MAKE_ERROR` / `CNDCAM_MAKE_ERRNO`.
  어댑터의 `open()`/`grab()` 래퍼가 "마지막으로 로그된 Warn 이상 메시지" 를 `Status` 로 바꿀 때 쓴다
  (스레드별 저장).

> 주의: 코어는 header-only 라서 로그 싱크 같은 정적 상태가 **각 공유 라이브러리마다 복제될 수 있다**.
> Linux(기본 가시성)에서는 하나로 합쳐지는 것을 확인했지만, Windows DLL 에서는 모듈마다 별도 싱크가 될 수
> 있어 실행 파일에서 설정한 `setLogCallback()` 이 SDK DLL 의 로그에 닿지 않을 수 있다(미검증).
> C API 의 `cndcam_set_log_callback()` 은 `depthcam_c` 가 `depthcam` 과 함께 로드되므로 영향이 작다.

---

## 7. 핵심 알고리즘 — depth_metrics

코어의 유일한 "알고리즘"이자 검증의 핵심. **depth 가 정상적으로 출력되는지 정량 판정**한다.
header-only·OpenCV/ROS 비의존이라 검증앱·노드·테스트 어디서나 재사용된다.

### 7.1 핵심 struct

#### 7.1.1 `DepthMetrics`

한 프레임의 depth 이미지를 분석해 얻은 수치 결과다.

```cpp
struct DepthMetrics {
    uint64_t total_pixels = 0;
    uint64_t valid_pixels = 0;
    double   valid_ratio  = 0.0;
    double   min_m        = 0.0;
    double   max_m        = 0.0;
    double   mean_m       = 0.0;
    double   median_m     = 0.0;
    double   stddev_m     = 0.0;
    double   p01_m        = 0.0;
    double   p99_m        = 0.0;
};
```

| 필드 | 설명 |
|---|---|
| `total_pixels` | 전체 depth 픽셀 수 |
| `valid_pixels` | 유효 픽셀 수 (`0`이 아니고 양수인 값) |
| `valid_ratio` | `valid / total` — 센서 커버리지 지표 |
| `min_m`, `max_m` | 절대 최소/최대 거리(m) |
| `mean_m`, `median_m` | 평균 / 중앙값 거리(m) |
| `stddev_m` | 표준편차(m) — 값 분산 정도 |
| `p01_m`, `p99_m` | 1·99 백분위 — 이상치에 강건한 하한/상한 |

#### 7.1.2 `ValidationCriteria`

정상 여부를 판정하는 threshold 값 묶음이다.

```cpp
struct ValidationCriteria {
    double min_valid_ratio      = 0.30;
    double plausible_min_m      = 0.10;
    double plausible_max_m      = 16.0;
    double expected_distance_m  = 0.0;
    double distance_tolerance_m = 0.05;
};
```

| 필드 | 기본값 | 설명 |
|---|---:|---|
| `min_valid_ratio` | 0.30 | 유효 픽셀이 최소 30%는 돼야 함 |
| `plausible_min_m` | 0.10 | `p01`이 10cm 이상이어야 함 |
| `plausible_max_m` | 16.0 | `p99`가 16m 이하여야 함 |
| `expected_distance_m` | 0.0 | 선택값. `>0`이면 알려진 평면 타깃 거리 검증 |
| `distance_tolerance_m` | 0.05 | 기대 거리 허용 오차 ±5cm |

#### 7.1.3 `Verdict`

최종 판정 결과다.

```cpp
struct Verdict {
    bool                     pass = false;
    std::vector<std::string> reasons;
};
```

- `pass=true` 면 통과
- `pass=false` 면 `reasons` 에 실패 사유가 들어간다

### 7.2 두 단계: 지표 계산 → 판정

```mermaid
flowchart LR
    DEPTH["ImageBuffer depth + depth_scale"] --> COMP["computeDepthMetrics()"]
    COMP --> METRICS["DepthMetrics<br/>valid_ratio, min/max/mean/median/stddev,<br/>p01, p99"]
    METRICS --> EVAL["evaluate(metrics, criteria)"]
    EVAL --> VERDICT["Verdict { pass; reasons[] }"]
```

즉 동작은 항상 두 단계다.

1. `computeDepthMetrics()` 가 수치 결과를 계산한다
2. `evaluate()` 가 그 수치를 기준값과 비교해 PASS/FAIL 을 만든다

### 7.3 computeDepthMetrics — 동작

```mermaid
flowchart TB
    A["행마다 stride 로 픽셀 순회"] --> B{"포맷?"}
    B -->|Z16| C["raw==0 → 무효(total++만)<br/>else m = raw·depth_scale"]
    B -->|DEPTH_F32| D["m = float 값"]
    C & D --> E["m>0 → vals 에 수집, sum 누적"]
    E --> F["valid_ratio = valid/total"]
    F --> G["mean, min/max, stddev"]
    G --> H["nth_element 로 p01/p50(median)/p99 부분정렬"]
    H --> RET["DepthMetrics 반환"]
```

입력은 다음 둘이다.

- `depth` (`ImageBuffer`)
- `depth_scale` (원시 depth 값을 meter 로 바꾸는 계수)

#### 7.3.1 포맷 판별

개념적으로는 다음 분기다.

```cpp
if (depth.empty()) return m; // 기본값 DepthMetrics 반환

const bool is_f32 = (depth.format == PixelFormat::DEPTH_F32);
```

현재 지원하는 depth 포맷은 둘이다.

- `PixelFormat::Z16`
- `PixelFormat::DEPTH_F32`

의미:

- `DEPTH_F32` 는 이미 meter 단위
- `Z16` 은 `raw * depth_scale` 로 meter 환산

#### 7.3.2 픽셀 순회 + meter 환산

핵심 루프는 다음 흐름이다.

```cpp
for (int y = 0; y < depth.height; ++y) {
    const uint8_t* row = depth.data + (size_t)y * depth.stride;
    for (int x = 0; x < depth.width; ++x) {
        double d_m;
        if (is_f32) {
            d_m = ((const float*)row)[x];
        } else {
            uint16_t raw = ((const uint16_t*)row)[x];
            if (raw == 0) { ++m.total_pixels; continue; }
            d_m = raw * depth_scale;
        }
        ++m.total_pixels;
        if (d_m <= 0.0) continue;
        vals.push_back(d_m);
        sum += d_m;
    }
}
```

여기서 중요한 포인트는 세 가지다.

1. **stride 로 행 접근**
   - `data + y * stride` 로 행 시작 위치를 잡는다
   - 패딩 있는 버퍼(GPU/벤더 프레임)도 안전하게 읽는다

2. **포맷별 reinterpret**
   - 바이트 포인터를 `float*` 또는 `uint16_t*` 로 해석해 픽셀을 읽는다
   - 공개 API 는 plain buffer 지만 알고리즘은 포맷에 맞게 접근한다

3. **`raw == 0` 무효 처리**
   - Z16 에서 `0`은 “0m”가 아니라 “측정 실패”다
   - `total_pixels` 에는 세고, 유효값 집합 `vals` 에는 넣지 않는다
   - 그래서 `valid_ratio` 가 실제 센서 커버리지 지표가 된다

#### 7.3.3 기본 통계

유효값을 모은 뒤 계산하는 값은 다음과 같다.

- `valid_pixels`
- `valid_ratio`
- `mean_m`
- `min_m`, `max_m`
- `stddev_m`

유효값이 하나도 없으면 여기서 종료한다.

개념적으로는:

```cpp
m.valid_pixels = vals.size();
m.valid_ratio  = valid_pixels / total_pixels;
if (vals.empty()) return m;

m.mean_m = sum / vals.size();
auto [mn, mx] = std::minmax_element(...);
m.stddev_m = sqrt( Σ(v-mean)^2 / N );
```

#### 7.3.4 백분위수 — 이 파일의 알고리즘적 핵심

```cpp
auto percentile = [&vals](double q) -> double {
    size_t idx = static_cast<size_t>(q * (vals.size() - 1));
    std::nth_element(vals.begin(), vals.begin() + idx, vals.end());
    return vals[idx];
};

m.median_m = percentile(0.50);
m.p01_m    = percentile(0.01);
m.p99_m    = percentile(0.99);
```

핵심은 `std::nth_element` 사용이다.

- 전체 정렬은 `O(n log n)`
- `nth_element` 는 필요한 위치의 값만 평균 `O(n)` 에 배치

median / p01 / p99 만 필요한 검증 코드에서는 전체 정렬보다 더 적절하다.

미묘한 점도 있다.

- `nth_element` 는 `vals` 를 재배치한다
- median 계산 후 p01, p99 를 계산하면 이전 배치는 다시 흐트러진다
- 그래도 각 호출은 자기 `idx` 위치의 값만 정확히 보장하므로 결과는 맞다
- 즉, 약간의 중복 작업은 있지만 검증 코드로는 충분히 합리적이다

### 7.4 왜 p01/p99 백분위인가 (강건성)

절대 min/max 로 거리 범위를 판정하면, **먼 배경/노이즈 소수 픽셀**이 최대값을 끌어올려 정상
프레임이 FAIL 난다. 1·99 백분위는 그런 이상치를 무시하므로 강건하다.

```mermaid
flowchart LR
    subgraph BAD["절대 max 판정 (문제)"]
        X1["대부분 1~3m"] --> X2["먼 배경 픽셀 1개 15m"]
        X2 --> X3["max=15m > 한계 → 오탐 FAIL ❌"]
    end
    subgraph GOOD["p99 판정 (해결)"]
        Y1["대부분 1~3m"] --> Y2["p99 ≈ 3.8m (이상치 무시)"]
        Y2 --> Y3["p99 ≤ 16m → PASS ✅"]
    end
```

### 7.5 백분위수 정의

- `p01` (1st percentile)
  - 하위 1% 지점의 값
  - “이 값보다 작은 depth 픽셀이 전체의 1%뿐”이라는 뜻
- `p99` (99th percentile)
  - 하위 99% 지점의 값
  - 사실상 상위 1%를 제외한 강건한 최댓값

즉:

- `p01` ≈ 강건한 최솟값
- `p99` ≈ 강건한 최댓값

한 줄 요약하면, 양쪽 극단 1%를 무시한 “실질적인 최소·최대 거리”다.

### 7.6 evaluate — 판정 기준

```cpp
struct ValidationCriteria {
    double min_valid_ratio  = 0.30;  // 유효 픽셀 최소 비율
    double plausible_min_m  = 0.10;  // p01 하한
    double plausible_max_m  = 16.0;  // p99 상한
    double expected_distance_m  = 0.0;   // >0 이면 평면 타깃 거리 검증
    double distance_tolerance_m = 0.05;
};
```

판정 규칙(하나라도 위배 시 FAIL + 사유 기록):

```mermaid
flowchart TB
    M["DepthMetrics"] --> C1{"total_pixels==0?"}
    C1 -->|yes| F0["FAIL: frame empty"]
    C1 -->|no| C2{"valid_ratio ≥ min?"}
    C2 -->|no| F1["FAIL: 유효율 부족"]
    C2 -->|yes| C3{"p01 ≥ min_m?"}
    C3 -->|no| F2["FAIL: 너무 가까움"]
    C3 -->|yes| C4{"p99 ≤ max_m?"}
    C4 -->|no| F3["FAIL: 너무 멈"]
    C4 -->|yes| C5{"expected>0 &<br/>mean 오차 > tol?"}
    C5 -->|yes| F4["FAIL: 거리 불일치"]
    C5 -->|no| PASS["PASS"]
```

- **빈 프레임 검사**: `total_pixels == 0` 이면 즉시 FAIL
- **유효율 검사**: `valid_ratio < min_valid_ratio` 이면 FAIL
- **거리 하한 검사**: `p01 < plausible_min_m` 이면 FAIL
- **거리 상한 검사**: `p99 > plausible_max_m` 이면 FAIL
- **기대 거리 검사(선택)**: `expected_distance_m > 0` 이면 `mean_m` 이 기대값 ± tolerance 안인지 확인

- `Verdict.reasons` 에 사유를 문자열로 누적 → CLI 가 사람이 읽을 수 있게 출력.
- `expected_distance_m`(선택): 알려진 평면 타깃까지 거리를 알 때 정확도까지 검증.

> **기본값은 카메라 중립의 관대한 정상성 기준**이다. 특정 카메라(예: CND110 0.1~1.0m)로 좁혀
> 검증하려면 코어를 바꾸지 말고 `defaultValidationCriteria()` 로 모델 기준을
> 받아 필요한 항목만 덮어쓴다. 카메라별 수치는 [PROFILES.md](PROFILES.md) 참조.

---

## 8. export.hpp 와 CNDCAM_API

```cpp
#if defined(_WIN32)
#  if defined(CNDCAM_BUILD_SHARED)
#    define CNDCAM_API __declspec(dllexport)
#  elif defined(CNDCAM_USE_SHARED)
#    define CNDCAM_API __declspec(dllimport)
#  else
#    define CNDCAM_API
#  endif
#else
#  define CNDCAM_API __attribute__((visibility("default")))
#endif
```

- **역할**: 공유 라이브러리에서 **공개할 심볼만** 명시 노출하는 크로스플랫폼 매크로.
- Windows: dllexport/dllimport, 그 외(GCC/Clang): visibility("default").
- 상위 라이브러리들이 `CMAKE_CXX_VISIBILITY_PRESET hidden`(기본 숨김) + `CNDCAM_API`(공개 지점)
  조합으로 **API 표면을 최소화**한다. 코어는 그 매크로의 **단일 정의처**다.

> 코어 자체는 header-only(INTERFACE)라 export 할 심볼이 없지만, 매크로를 코어에 두어
> 모든 모듈이 동일 정의를 공유한다. (예: `createDepthCamera` 선언에 `CNDCAM_API` 부착)

---

## 9. header-only INTERFACE 라이브러리

### 9.1 구성

```cmake
add_library(cndcam_core INTERFACE)          # 컴파일 산출물 없음, 헤더만
add_library(cndcam::core ALIAS cndcam_core)
set_target_properties(cndcam_core PROPERTIES EXPORT_NAME core)  # ★ 중요
target_compile_features(cndcam_core INTERFACE cxx_std_17)
target_include_directories(cndcam_core INTERFACE
    $<BUILD_INTERFACE:.../include> $<INSTALL_INTERFACE:include>)
```

```mermaid
flowchart LR
    INT["INTERFACE 라이브러리<br/>(.so/.a 없음)"]
    INT --> P1["include 경로 전파"]
    INT --> P2["C++17 요구 전파"]
    INT --> P3["target_link_libraries(x cndcam::core)<br/>→ 헤더+요구사항만 상속"]
```

### 9.2 왜 header-only / INTERFACE 인가

1. **순수 타입·인라인 함수**만 있다 — `Frame`/`ImageBuffer` 는 구조체, `computeDepthMetrics` 는
   `inline`. 컴파일할 .cpp 가 없으니 라이브러리 바이너리가 불필요.
2. **소비자에 자동 전파** — `cndcam::core` 에 링크하면 include 경로·C++17 요구가 자동 상속.
   소비자는 경로 설정 없이 `#include "cndcam/types.hpp"`.
3. **크로스플랫폼 단순화** — 빌드 산출물이 없어 크로스컴파일/배포에서 깨질 여지가 적다.

### 9.3 핵심 함정 — `EXPORT_NAME core`

`find_package` 경로에서 소비자가 `cndcam::core` 로 링크하는데, NAMESPACE export 의 기본 이름은
타깃명 그대로라 **`cndcam::cndcam_core`** 가 된다 → 불일치로 링크 실패.

```mermaid
flowchart TB
    A["add_library(cndcam_core ...)"] --> B["ALIAS cndcam::core (빌드 트리 내)"]
    A --> C{"install(EXPORT NAMESPACE cndcam::)"}
    C -->|"기본"| D["cndcam::cndcam_core ❌ (소비자는 cndcam::core 기대)"]
    C -->|"EXPORT_NAME core 지정"| E["cndcam::core ✅"]
```

→ `set_target_properties(... EXPORT_NAME core)` 로 빌드 트리 alias 와 설치본 import 이름을
**둘 다 `cndcam::core`** 로 통일. (cndcam_depthcam 등 소비자가 두 경로에서 동일하게 링크)

### 9.4 superbuild ∥ 설치본 소비

- SDK superbuild에서는 `add_subdirectory`로 빌드 트리 alias(`cndcam::core`)를 직접 사용.
- 라이브러리 단독 빌드나 외부 소비자는 `find_package(cndcam_core)`로 설치된
  `cndcam_coreConfig.cmake`를 사용한다.

---

## 10. 왜 코어를 분리했는가

### 10.1 의존성 역전 — 모두가 코어만 본다

```mermaid
flowchart TB
    subgraph 분리전["분리 안 했다면 (강결합)"]
        d1["cndcam_depthcam"] <--> d2["cndcam_imageviewer"]
        d2 <--> d3["ROS 노드"]
        note1["타입이 서로 얽혀 순환/변환 코드 발생"]
    end
    subgraph 분리후["코어 분리 (CNDCAM)"]
        c["cndcam_core (타입)"]
        a1["cndcam_depthcam"] --> c
        a2["cndcam_calcdepth"] --> c
        a3["cndcam_imageviewer"] --> c
        a4["ROS 노드"] --> c
        note2["공통 데이터 계약: 코어 타입 공유"]
    end
```

- **공통 데이터 계약**: 상위 모듈은 코어의 `Frame` 등으로 데이터를 교환한다.
- **모듈 간 의존**: calcdepth는 depthcam·rectify를 사용하며, viewer는 depthfilter와
  선택적 rectify/calibstore 기능을 사용한다. 위 그림은 타입 공유 관점이며 전체 빌드 의존도는 아니다.

### 10.2 효과

| 효과 | 설명 |
|---|---|
| 무변환 파이프 | 카메라→ROS→뷰어가 같은 `Frame` 을 공유 → 경계 변환 코드 0 |
| 독립 개발/교체 | 뷰어를 카메라 없이, 카메라를 뷰어 없이 개발·테스트 |
| 가벼운 코어 | ROS/OpenCV 미포함 → Windows/임베디드/CI 에서 부담 없이 포함 |
| 안정 계약 | 타입 변경 1곳(코어) → 전 모듈 일관 반영 |

### 10.3 ABI 안정성과의 연결

코어가 `cv::Mat` 대신 plain-buffer(`ImageBuffer`)와 `shared_ptr<void> holder` 로 `Frame` 을
정의했기에, 상위 라이브러리의 공개 ABI 가 OpenCV 버전/타입에 독립적이다. 이것이 배포·크로스플랫폼·
C-ABI(cndcam_depthcam §10)·Python 바인딩(`python/`, pybind11)의 토대가 된다.

---

## 11. GPU 및 stereo capture 계약

`CudaImageBuffer`는 device pointer, 크기, pitch, pixel format, device id만 노출한다. CUDA 또는
OpenCV 타입을 공개 헤더에 포함하지 않으므로 CPU-only/비Jetson 소비자의 compile dependency는
늘어나지 않는다. 실제 GPU allocation 수명은 `FrameMeta::holder`가 소유한다.

`StereoCaptureMeta`는 native V4L2가 제공한 좌우 timestamp/sequence와 pair delta를
`StereoFrame`에서 최종 `Frame`까지 보존한다. fallback capture에서는 `valid=false`일 수 있다.
timestamp 는 드라이버가 준 그대로이며 **좌우 비교에만** 쓸 수 있다 — Tegra VI 는 자체 시계로
찍으므로 host 의 CLOCK_MONOTONIC 과 기준점이 달라 그대로 비교할 수 없다(수십 초 차이가 관측됐다).

`StereoFrame` 의 host 뷰(`left`/`right`)와 device 뷰(`cuda_left`/`cuda_right`)는 서로
독립이다. 둘 다 채워질 수도, device 뷰만 채워질 수도 있다(§4.1). device 뷰는 캡처가 돌려쓰는
링 버퍼를 가리키므로 **다음 프레임 한둘 뒤면 덮어쓰인다** — 더 오래 들고 있어야 하는 소비자는
복사해야 한다.

---

## 12. 사용·확장 가이드

### 12.1 소비자(라이브러리/노드)에서 사용

```cmake
# CMake
find_package(cndcam_core REQUIRED)        # 또는 superbuild 에서 add_subdirectory
target_link_libraries(my_target PRIVATE cndcam::core)  # include/C++17 자동 전파
```
```cpp
#include "cndcam/types.hpp"          // FrameMeta, Frame, StereoFrame, Intrinsics, OpenParams, StereoOpenParams
#include "cndcam/depth_metrics.hpp"  // 검증
cndcam::Frame f; /* 생산자가 채움 */
auto m = cndcam::computeDepthMetrics(f.depth, f.intrinsics.depth_scale);
auto v = cndcam::evaluate(m, cndcam::ValidationCriteria{});
```

### 12.2 새 타입/포맷 추가 시 가이드

```mermaid
flowchart TB
    S1["새 PixelFormat 필요 (예: 새 depth 포맷)"] --> A1["image_buffer.hpp enum 에 추가"]
    A1 --> A2["depth_metrics 가 해석해야 하면 분기 추가<br/>(현재 Z16 / DEPTH_F32)"]
    A2 --> A3["C-ABI enum(cndcam_c.h)도 동일 정수로 동기화"]
    S2["새 공통 메타 필드 (예: 추가 캘리브)"] --> B1["Intrinsics/FrameMeta 에 필드 추가"]
    B1 --> B2["기본값 지정 → 기존 소비자 무영향(하위호환)"]
```

원칙: 코어 변경은 **파급이 크므로 보수적으로**. 필드는 **기본값과 함께 추가**해 하위호환을 지킨다.

---

## 13. 부록

### 13.1 파일 맵

```
cndcam_core/
├─ include/cndcam/
│  ├─ image_buffer.hpp   # PixelFormat, ImageBuffer/CudaImageBuffer (비소유 뷰)
│  ├─ types.hpp          # FrameMeta, Frame, StereoFrame, Intrinsics, OpenParams, StereoOpenParams, ...
│  ├─ depth_metrics.hpp  # DepthMetrics/ValidationCriteria/Verdict + compute/evaluate
│  ├─ stereo_calibration.hpp # StereoCalibration, StereoRectifyParams (m 단위)
│  ├─ status.hpp         # StatusCode, Status, Result
│  ├─ logging.hpp        # 로그 수준·콜백, CNDCAM_LOG_*
│  ├─ isp_config.hpp     # Nexell SW ISP 설정 타입 (SW ISP 빌드에서만 설치)
│  ├─ export.hpp         # CNDCAM_API 가시성 매크로
│  └─ detail/portable_crt.hpp # CRT 호출 플랫폼 래퍼 (내부용)
├─ cmake/build_config.hpp.in   # → <build>/.../cndcam/build_config.hpp (설치됨)
├─ cmake/cndcam_coreConfig.cmake.in
└─ CMakeLists.txt        # INTERFACE 라이브러리, EXPORT_NAME core
```

### 13.2 타입 요약

| 타입 | 종류 | 핵심 |
|---|---|---|
| `PixelFormat` | enum | color/depth 포맷 통합 (BGR8…Z16/F32) |
| `ImageBuffer` | struct | 비소유 뷰 (data/width/height/stride/format) |
| `CudaImageBuffer` | struct | CUDA pitch-linear 메모리의 backend-neutral 비소유 뷰 |
| `FrameMeta` | struct | timestamp/seq/holder 공통 메타 + 메타 복사 헬퍼 |
| `Frame` | struct | host/CUDA color+depth(+optional confidence) 뷰 + intrinsics + stereo metadata |
| `StereoFrame` | struct | host/CUDA left/right 뷰 + stereo intrinsics/capture metadata |
| `StereoCaptureMeta` | struct | 좌우 monotonic timestamp, sequence, pair delta |
| `Intrinsics` | struct | fx,fy,cx,cy + depth_scale + 왜곡모델/계수 |
| `OpenParams` | struct | 오픈 요청(해상도/fps/serial/align/model) |
| `StereoOpenParams` | struct | stereo raw source 오픈 요청(좌/우 식별자, swap, 센서 모드, ISP 등) |
| `DeviceFamily` / `DeviceModel` / `DistortionModel` | enum | 제품군 / 제품모델 / 왜곡모델(ROS 매핑) |
| `DepthMetrics` / `ValidationCriteria` / `Verdict` | struct | 검증 지표/기준/결과 |

### 13.3 설계 원칙 요약 (한 줄)

| 요소 | 한 줄 |
|---|---|
| **header-only INTERFACE** | 순수 타입+inline → 바이너리 불필요, include/C++17 자동 전파 |
| **비소유 ImageBuffer + holder 소유** | 얕은 복사로 저렴, 수명은 shared_ptr 가 보장 (zero-copy 토대) |
| **OpenCV/ROS 비의존** | 코어가 가벼워 어디서나 포함, ABI 안정 |
| **depth_scale 동반 + Z16 계약** | 소비자가 카메라 무관하게 m 단위 해석 |
| **p01/p99 검증** | 이상치(먼 배경/노이즈)에 강건한 정상성 판정 |
| **EXPORT_NAME core** | 빌드/설치 두 경로에서 `cndcam::core` 링크 이름 통일 |
| **코어 분리(단방향 의존)** | 상위 모듈이 공통 타입을 공유하여 변환 감소; 기능에 따라 모듈 간 의존 존재 |

---

*작성: 2026-06-29 · 마지막 검토: 2026-12-10 · CNDCAM SDK / cndcam_core 설계 문서*
