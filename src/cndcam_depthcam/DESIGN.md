# cndcam_depthcam 설계·구현 문서

> CNDCAM SDK 의 **카메라 입력 라이브러리**. "칩/드라이버가 depth 를 직접 출력하는 카메라"
> 는 `IDepthCamera` + `Frame` 으로, "좌/우 raw stereo 를 내는 장치"는
> `IStereoRawSource` + `StereoFrame` 으로 흡수한다.
>
> 이 문서는 cndcam_depthcam 의 **기능·구조·동작 방식**과, 적용한 **핵심 패턴(Adapter / Capability /
> Decorator / Factory)이 무엇이고 왜 그렇게 설계했는지**, **핵심 알고리즘**, **C-ABI 의 필요성과
> 구성 이유**를 상세히 설명한다.
>
> 관련 문서: 스테레오 연산 라이브러리는 별도 `cndcam_calcdepth`,
> 상위 개요 [readme](../../readme.md).

---

## 목차

1. [개요와 범위](#1-개요와-범위)
2. [전체 구조](#2-전체-구조)
3. [공개 데이터 모델 (Frame / StereoFrame / ImageBuffer / Intrinsics)](#3-공개-데이터-모델)
4. [핵심 인터페이스 (IDepthCamera / IStereoRawSource)](#4-핵심-인터페이스)
5. [핵심 패턴 1 — Adapter (무엇이고 왜)](#5-핵심-패턴-1--adapter)
6. [핵심 패턴 2 — Capability (고유 기능 분리)](#6-핵심-패턴-2--capability)
7. [핵심 패턴 3 — Decorator (처리 계층)](#7-핵심-패턴-3--decorator)
8. [Factory — 의미·역할·동작](#8-factory--의미역할동작)
9. [핵심 알고리즘과 동작 흐름](#9-핵심-알고리즘과-동작-흐름)
10. [C-ABI — 필요성과 구성 이유](#10-c-abi--필요성과-구성-이유)
11. [현재 CNS GMSL 릴리즈 경로](#11-현재-cns-gmsl-릴리즈-경로)
12. [빌드 구성과 가시성](#12-빌드-구성과-가시성)
13. [확장 가이드 (새 카메라/기능 추가)](#13-확장-가이드)
14. [부록 — 파일 맵 / 에러 처리 / 설계 원칙 요약](#14-부록)

---

## 1. 개요와 범위

### 1.1 cndcam_depthcam 이 담당하는 것

```mermaid
flowchart LR
    subgraph IN["입력: hardware depth camera"]
        DCAM["DCAM eSP876<br/>(on-chip depth)"]
    end
    LIB["cndcam_depthcam"]
    OUT["cndcam::Frame<br/>(color + depth + intrinsics)"]
    IN --> LIB --> OUT
    OUT --> ROS["cndcam_ros (ROS 2)"]
    OUT --> VIEW["cndcam_imageviewer"]
```

- **담당**: 카메라/칩이 **이미 계산된 depth** 를 출력하는 경우. 호스트가 추가 연산 없이 받아 `Frame` 으로 정규화.
- **추가 담당**: 좌/우 raw stereo 입력을 `IStereoRawSource` / `StereoFrame` 으로 정규화하는 캡처 계층.
- **비담당(cndcam_calcdepth 소관)**: raw stereo 로부터 **depth 를 계산**하는 연산 자체.
  - 분기 기준은 "depth 계산 주체가 누구인가": **장치(칩)=IDepthCamera**, **호스트(SW)=IStereoRawSource + cndcam_calcdepth**.

### 1.2 설계 목표

| 목표 | 실현 방법 |
|---|---|
| 카메라/소스 교체가 쉬울 것 | `IDepthCamera` / `IStereoRawSource` + Factory |
| 장치·플랫폼 API 격리 | Adapter 패턴 (V4L2·UVC·Media Foundation 을 .cpp 에 가둠) |
| 카메라별 고유기능 지원하되 인터페이스 오염 없을 것 | Capability 인터페이스 + `queryCapability()` |
| 공개 ABI 안정 (배포/크로스플랫폼/타 언어) | plain-buffer `Frame` (OpenCV 비노출) + C-ABI shim |

---

## 2. 전체 구조

```mermaid
flowchart TB
    subgraph PUB["공개 헤더 (include/cndcam)"]
        IDC["idepth_camera.hpp<br/>IDepthCamera"]
        SRC["istereo_raw_source.hpp<br/>IStereoRawSource"]
        CAP["depth_capabilities.hpp<br/>IExposureControl/IWhiteBalanceControl/<br/>ICaptureModeControl"]
        FAC["factory.hpp<br/>createDepthCamera()<br/>createStereoRawSource()"]
        DEC["decorators/align_decorator.hpp"]
    end
    subgraph CORE["cndcam_core (의존)"]
        FR["Frame / StereoFrame / ImageBuffer / Intrinsics"]
    end
    subgraph IMPL["내부 구현 (src, 비공개)"]
        FACC["factory.cpp"]
        FI["frame_internal.hpp<br/>wrapFrame / wrapStereoFrame"]
        DA["backends/cnd_usb_adapter.{hpp,cpp}<br/>CndUsbAdapter + CndUsbStereoSource"]
        XU["backends/esp876/esp876_xu / esp876_flash / esp876_depth<br/>XU 전송·플래시·페이로드 디코드"]
        LO["backends/esp876/esp876_layout.hpp + stub<br/>벤더 상수 경계 (구현은 리포지토리 밖)"]
        SA["backends/cns_gmsl_adapter.{hpp,cpp}<br/>implements internal backend cns_gmsl"]
    end
    subgraph CABI["C-ABI shim (c_api)"]
        CH["cndcam_c.h"]
        CC["cndcam_c.cpp"]
    end
    IDC --> FR
    SRC --> FR
    FACC --> DA & SA
    DA --> XU
    XU --> LO
    DA --> IDC
    SA --> SRC
    DA & SA --> FI
    FI --> FR
    CC --> FAC
    CC --> CAP
    PUB -.->|OpenCV 비노출| CORE
```

**핵심 경계**: 공개 헤더는 `Frame`/`StereoFrame`/`IDepthCamera`/`IStereoRawSource`/capability 만 노출하고, **OpenCV·V4L2·Media Foundation 같은
구현 의존은 전부 `src/` 의 .cpp 안에 가둔다.** 사용자는 장치 API 를 몰라도 된다.

---

## 3. 공개 데이터 모델

cndcam_depthcam 은 자체 타입을 정의하지 않고 `cndcam_core` 의 공통 타입을 출력한다.

```mermaid
classDiagram
    class FrameMeta {
        +uint64_t timestamp_ns
        +uint64_t seq
        +shared_ptr~void~ holder
    }
    class Frame {
        +ImageBuffer color
        +ImageBuffer depth
        +ImageBuffer confidence
        +Intrinsics intrinsics
    }
    class StereoFrame {
        +ImageBuffer left
        +ImageBuffer right
        +StereoIntrinsics intrinsics
    }
    class ImageBuffer {
        +const uint8_t* data
        +int width
        +int height
        +int stride
        +PixelFormat format
        +empty() bool
    }
    class Intrinsics {
        +int width, height
        +double fx, fy, cx, cy
        +double depth_scale
        +DistortionModel distortion_model
        +double distortion[5]
    }
    FrameMeta <|-- Frame
    FrameMeta <|-- StereoFrame
    Frame *-- ImageBuffer : color/depth/confidence
    StereoFrame *-- ImageBuffer : left/right
    Frame *-- Intrinsics
```

- `Frame` 는 `color`/`depth` 외에 **선택적 `confidence` 버퍼**도 포함한다.
  - 포맷은 보통 `GRAY8`, depth 와 같은 좌표계 기준이다.
  - 백엔드가 confidence 를 제공하지 않으면 비어 있다.

### 왜 plain-buffer 인가 (ABI 핵심)

- `ImageBuffer` 는 픽셀을 **소유하지 않는 뷰**(포인터+크기+stride+포맷)다.
- 실제 픽셀 메모리는 `FrameMeta::holder`(`shared_ptr<void>`)가 소유한다. 내부적으로는 `cv::Mat`
  한 쌍(`MatPair` / `MatStereoPair`)이지만 **공개 헤더는 그 사실을 모른다.**

```mermaid
flowchart LR
    subgraph FRAME["Frame (공개)"]
        C["color: ImageBuffer (뷰)"]
        D["depth: ImageBuffer (뷰)"]
        H["holder: shared_ptr&lt;void&gt;"]
    end
    subgraph HIDDEN["내부 (.cpp 전용)"]
        MP["MatPair { cv::Mat color; cv::Mat depth; }"]
    end
    H --> MP
    C -.->|data 포인터| MP
    D -.->|data 포인터| MP
    note["holder 가 살아있는 한 픽셀 유효<br/>Frame 복사는 얕은 복사(포인터+shared_ptr)"]
```

**효과**: 공개 ABI 가 OpenCV 버전/타입에 독립 → 라이브러리 배포, 크로스플랫폼, C-ABI, 추후 Python
바인딩이 모두 깨지지 않는다. (이 원칙은 cndcam_calcdepth/cndcam_imageviewer 도 동일하게 따른다.)

`wrapFrame()` / `wrapStereoFrame()` 내부 헬퍼(`frame_internal.hpp`)가 `cv::Mat` 들을 holder 로 묶고
`ImageBuffer` 뷰를 채운다 — depth 카메라와 stereo source 어댑터가 공통으로 사용한다.

---

## 4. 핵심 인터페이스

```cpp
class IDepthCamera {
public:
    virtual ~IDepthCamera() = default;
    // 공통부 — 모든 카메라가 반드시 제공
    virtual bool       open(const OpenParams& params = {}) = 0;
    virtual void       close() = 0;
    virtual bool       isOpen() const = 0;
    virtual bool       grab(Frame& out) = 0;       // 컬러+뎁스 한 쌍
    virtual Intrinsics intrinsics() const = 0;
    // 실패 원인 — open()/grab() 이 false 를 돌려준 직후에 읽는다
    virtual Status     lastStatus() const { return Status::Ok(); }
    // 권장 진입점 — bool 대신 원인을 담은 Status 를 돌려준다 (§4.2)
    virtual Status     openDevice(const OpenParams& params = {});
    virtual Status     grabFrame(Frame& out);
    // 고유부 진입점 — 지원하면 포인터, 아니면 nullptr
    virtual void* queryCapability(std::string_view id) = 0;
    // 타입 안전 헬퍼
    template <class Cap> Cap* as() {
        return static_cast<Cap*>(queryCapability(Cap::kId));
    }
};
```

```cpp
class IStereoRawSource {
public:
    virtual ~IStereoRawSource() = default;
    virtual bool             open(const StereoOpenParams& params) = 0;
    virtual void             close() = 0;
    virtual bool             isOpen() const = 0;
    virtual bool             grab(StereoFrame& out) = 0;    // synchronized left/right pair
    virtual StereoIntrinsics intrinsics() const = 0;
    virtual Status           lastStatus() const { return Status::Ok(); }
    virtual Status           openDevice(const StereoOpenParams& params);   // 권장 (§4.2)
    virtual Status           grabFrame(StereoFrame& out);
    virtual void*            queryCapability(std::string_view id) = 0;
    virtual StereoOpenParams defaultOpenParams() const;   // 기본 설정. 없으면 StereoOpenParams{}
};
```

설계 의도:
- **hardware depth** 와 **raw stereo capture** 를 별도 인터페이스로 분리한다. 이미 depth 가 계산된 장치와
  아직 left/right 만 제공하는 장치는 책임이 다르기 때문이다.
- **공통부와 고유부를 분리**한다. 각 계층에서 정말 공통인 것(open/grab/intrinsics)만 순수 가상으로
  두고, 장치별 기능은 인터페이스에 **넣지 않는다**.
- 만약 고유기능을 전부 인터페이스에 넣으면 → CND 의 칩 후처리·sparse 모드, CNS 의 ISP 설정 등이
  모두 한 인터페이스에 섞여 비대해지고, 어떤 카메라는 빈 구현을 강제당한다(인터페이스 분리 원칙 위배).
- 대신 `queryCapability(id)` 로 **런타임에 "이 기능 지원하니?"** 를 묻는다. → §6 Capability.

### 4.1 운영 계약 — 호출자 입장에서 알아야 할 것

| 항목 | `IDepthCamera` / `IStereoRawSource` 공통 계약 |
|---|---|
| `open()` 성공 조건 | 장치/소스 초기화와 내부 상태 준비가 완료되면 `true`, 아니면 `false`. 실패 원인은 `lastStatus()` |
| `open()` 실패 후 상태 | 객체는 계속 유효하며, 다른 파라미터로 `open()` 재시도 가능 |
| `grab()` 호출 전제 | `isOpen()==true` 인 열린 상태에서만 의미가 있음 |
| `grab()` 실패 의미 | 프레임 취득 실패 또는 장치/입력 문제. 예외를 외부로 던지지 않고 `false` 로 표현하며, 원인(`Timeout`/`Disconnected` 등)은 `lastStatus()` |
| `false` 와 `lastStatus()` | `open()`/`grab()` 이 `false` 이면 `lastStatus()` 는 오류다. 성공 시 `Ok`. `openDevice()`/`grabFrame()` 은 구현이 `lastStatus()` 를 채우지 않아도 실패를 `Ok` 로 돌려주지 않는다 |
| `close()` | 여러 번 호출해도 안전한 정리 함수로 취급 |
| `intrinsics()` | 최근 `open()` 으로 확정된 활성 스트림 기준 파라미터를 반환 |
| `queryCapability()` | 지원 시 포인터, 미지원 시 `nullptr`. 카메라 종류 대신 capability 존재로 분기 |

실무적으로는 다음처럼 이해하면 된다.

- `open()` 이 성공하기 전에는 `grab()` 결과를 기대하지 않는다.
- `grab()` 은 구현에 따라 **다음 프레임이 올 때까지 대기(blocking)** 할 수 있다.
  - 예: `cnd_usb`, `cns_gmsl` 은 다음 프레임이 도착할 때까지 기다린다.
  - 파일/합성 source 는 사실상 즉시 반환에 가깝다.
- `timestamp_ns` 의 기준 시계는 백엔드마다 다를 수 있다.
  - 벤더가 제공한 타임스탬프를 ns 로 환산해 쓰거나,
  - 로컬 monotonic clock 계열 값을 채울 수 있다.
  - 따라서 **절대 epoch 시각보다 프레임 순서/간격 판단**에 우선 사용한다.

### 4.2 에러 모델 — `Status` 와 `lastStatus()`

`bool open()/grab()` 은 하위호환을 위해 남기고, 실패 원인은 별도 경로로 전달한다.
(시그니처를 `Status` 로 바꾸면 모든 구현체·데코레이터·앱이 깨진다.)

```cpp
Status s = cam->openDevice(params);          // 권장
if (!s.ok()) {
    // s.code()       StatusCode: DeviceNotFound / PermissionDenied / DeviceBusy / Timeout / ...
    // s.message()    "need two capture nodes on an eSP876 device, found 0"
    // s.systemCode() errno / GetLastError() (없으면 0)
}
Frame f;
Status g = cam->grabFrame(f);                // Timeout(일시적) 과 Disconnected(장치 분실) 구분
```

| `StatusCode` | 의미 | 대표 원인 |
|---|---|---|
| `InvalidParam` | 인자 오류 | 해상도/fps 미지원 조합, `NULL` |
| `DeviceNotFound` | 장치 없음 | `/dev/video*` 없음, 지정한 serial 없음 |
| `DeviceBusy` | 다른 프로세스가 사용 중 | `EBUSY` |
| `PermissionDenied` | 권한 없음 | `EACCES` (udev 규칙/그룹) |
| `Timeout` | 프레임이 오지 않음 | 일시적 드롭, 스트림 정지 |
| `Disconnected` | 장치 분실 | 스트리밍 중 USB 분리, GMSL 링크 끊김 |
| `NotSupported` | 기능/모드 미지원 | 장치가 해당 모드를 제공하지 않음 |
| `IoError` / `BackendError` / `CalibError` / `InternalError` | 그 밖의 I/O·벤더 SDK·캘리브·내부 오류 | |

어댑터 구현 방식:

- `open()`/`grab()` 공개 함수는 얇은 래퍼이고 실제 작업은 `openImpl()`/`grabImpl()` 이 한다.
  래퍼는 시작 시 `beginOperation()` 으로 스레드별 이전 실패를 지우고, 실패하면 `takeFailure()` 로
  `last_status_` 를 채운다.
- 원인 코드가 분명한 지점(장치 없음, 권한/점유 errno, 미지원 모드)은 `CNDCAM_MAKE_ERROR` /
  `CNDCAM_MAKE_ERRNO` 로 코드를 명시한다. 그 밖의 실패는 어댑터가 마지막으로 남긴 Warn 이상 로그를
  메시지로 삼아 `BackendError`(grab 은 `Timeout`) 로 보고한다. 즉 **로그와 `Status` 의 메시지는 같은 문장**이다.
- `AlignDecorator` 같은 데코레이터는 `lastStatus()` 를 inner 로 위임한다.
- 같은 방식을 `ICalcDepth`(`openEngine`/`calcFrame`), `StereoPipeline`(`openWithStatus`/`grabWithStatus`),
  `cndcam_calibstore`(`bool f(..., error)` 와 짝을 이루는 `Status` 형, `calib_status.hpp`)에도 적용했다.
- printf 형식 로그는 `CNDCAM_LOGF(level, tag, fmt, ...)` 로 옮겼다(형식 검사 유지, 끝의 개행은 제거).

스트리밍 중 오류(`Sensor`/`Pipeline` 계층): 워커 스레드는 호출자에게 반환할 곳이 없으므로
`Sensor::setErrorCallback()` / `getLastStatus()` 로 보고한다. 장치 분실(`Disconnected`)은 즉시,
연속 20회 grab 실패는 `Timeout` 으로 한 번 보고하고, `Pipeline::waitForFrames()` 는 큐에 남은
프레임을 먼저 내준 뒤 그 상태를 반환한다. 프레임이 다시 오면 `Ok` 로 복구된다.

`Pipeline::start()` 는 전부 아니면 전무다. 도중에 실패하면 이 호출에서 연 센서를 모두 닫고 시작 전
상태로 되돌린 뒤 원인 `Status` 를 반환하므로 같은 호출을 바로 재시도할 수 있다. 명시적으로 요청한 스트림에
해당하는 센서가 없거나(기본 설정은 한쪽 센서만 있는 장치를 허용), 열린 스트림이 하나도 없으면 `NotSupported` 다.

첫 프레임 지연: 스트림은 첫 grab 에서 시작하고 첫 프레임셋이 수 초 늦게 온다(알려진 특성). `waitForFrames()` 는
첫 프레임셋이 도착하기 전까지는 호출자의 `timeout_ms` 와 무관하게 최소 10 초(`kFirstFrameGraceMs`)를 기다리고,
그 뒤로는 `timeout_ms` 를 그대로 적용한다.

프레임셋 짝짓기: 카메라는 `grab` 한 번에 컬러+뎁스 한 쌍을 주고 두 센서가 그 반쪽씩을 차례로 콜백한다. 그래서 `Pipeline` 은
같은 `timestamp` 의 컬러와 뎁스가 모두 들어왔을 때만 `FrameSet` 을 만든다(한 캡처에 하나). 한 스트림만 요청했으면 그 스트림이
오는 대로 내보낸다. 한쪽이 끝내 오지 않는 경우(깊이 전용 모드)는 짝 없는 콜백이 3번 넘게 이어지면 있는 것만 내보내 멈추지 않게 한다.

센서 공유(`GenericDevice`): CND 장치는 컬러(`/dev/video0`)와 뎁스(`/dev/video2`)가 별도 노드지만 어댑터는
한 번의 `open` 으로 둘을 함께 열고 `grab` 한 번에 짝지은 쌍을 돌려준다. 그래서 Color/Depth `Sensor` 는
어댑터를 각자 열고 읽지 않고 `CameraHub` 를 통해 공유한다 — 첫 센서가 열 때만 `openDevice`, 마지막
센서가 닫을 때만 `close`, 읽는 스레드는 하나이고 그 프레임을 구독한 센서에 나눠 준다. 한쪽 센서를 멈춰도
다른 쪽 스트림은 계속된다. `StreamFrame` 은 `Frame::holder` 를 함께 들고 있어 큐에 쌓인 프레임의
메모리가 다음 grab 에서 해제되지 않는다.

센서 해제 보장: 두 센서는 읽는 스레드 하나(`CameraHub`)를 공유하므로, 한쪽 센서의 `stop()` 이 반환된 뒤에는 그 센서의
콜백이 실행 중이지 않고 다시 실행되지도 않는다. 호출자는 콜백이 쓰던 객체를 그 시점에 해제해도 된다. 방식은 구독 해제가 진행 중인
콜백 디스패치를 기다리는 방식이다(자기 콜백 안에서 호출하면 기다리지 않고 반환한다).

자동 재연결: `Config::enableAutoReconnect(true, retry_interval_ms)` 를 켜면 장치 분실(`Disconnected`)을 호출자에게 넘기지 않고
`Pipeline` 이 자기 스레드로 처리한다. 센서의 읽기 스레드는 자기 센서를 닫았다 다시 열 수 없으므로 별도 스레드가 죽은 장치를
해제하고, 장치가 돌아올 때까지 `retry_interval_ms` 간격으로 같은 설정의 `start()` 를 반복한다. 그동안 `waitForFrames()` 는 호출자가 준
시간만큼만 기다렸다가 "재연결 중"이라고 밝힌 `Timeout` 을 돌려준다(첫 프레임 마진은 적용하지 않는다). 분실과 복구는
`Pipeline::setReconnectCallback()` 으로 받는다(분실은 `Disconnected`, 복구는 `Ok`; 내부 스레드에서 호출되며 그 안에서
`stop()`/`start()` 를 부르면 안 된다). 같은 분실을 두 센서가 보고하므로 시작 세대 번호로 한 번만 처리한다. `stop()` 은 재시도를
어느 시점에서든 끝낸다. 끄면(기본값) 분실은 `waitForFrames()` 의 `Disconnected` 로 전달된다.

### 4.3 로깅

라이브러리는 `std::cerr` 에 직접 쓰지 않는다. 모든 진단은 `CNDCAM_LOG_{DEBUG,INFO,WARN,ERROR}(tag, 스트림식)`
(`cndcam/logging.hpp`) 으로 나가며, 앱은 `setLogCallback()` 으로 싱크를, `setLogLevel()` 로 수준을 정한다.
콜백이 없으면 기본 콘솔 싱크(Warn 이상 stderr, 그 미만 stdout)가 쓰인다. `setLogCallback()` 은 락으로 보호되어
스트리밍 중 어느 스레드에서 호출해도 안전하며, 콜백 자체는 임의 스레드에서 호출되므로 스레드 안전해야 한다.

생명주기 상태:

```mermaid
stateDiagram-v2
    [*] --> Created : createDepthCamera()
    Created --> Open : open(params) == true
    Created --> Created : open() == false (실패)
    Open --> Open : grab(Frame&) 반복
    Open --> Closed : close()
    Closed --> Open : open() 재호출 가능
    Closed --> [*] : 소멸
```

```mermaid
stateDiagram-v2
    [*] --> Created : createStereoRawSource()
    Created --> Open : open(params) == true
    Created --> Created : open() == false
    Open --> Open : grab(StereoFrame&) 반복
    Open --> Closed : close()
    Closed --> Open : open() 재호출 가능
    Closed --> [*] : 소멸
```

---

## 5. 핵심 패턴 1 — Adapter

### 5.1 Adapter 란 무엇인가

> **Adapter(어댑터) 패턴**: 서로 호환되지 않는 인터페이스를, 클라이언트가 기대하는 인터페이스로
> **변환(흡수)** 하는 구조 패턴. 벤더 API 가 제각각이어도, 우리 측 인터페이스(`IDepthCamera` 또는
> `IStereoRawSource`) 모양으로 바꿔 꽂는다.

cndcam_depthcam 에서:
- 클라이언트가 기대하는 인터페이스 = **`IDepthCamera`** (open/grab/intrinsics/queryCapability).
- stereo 클라이언트가 기대하는 인터페이스 = **`IStereoRawSource`** (open/grab/intrinsics/queryCapability).
- 변환 대상(피흡수) = **V4L2/UVC**, **OpenCV VideoCapture** 등 — 모양이 전부 다르다.
- 하드웨어 어댑터 = `CndUsbAdapter`, `CnsGmslAdapter` — 각 벤더/API 를 알맞은 공통 인터페이스로 감싼다.
- 비하드웨어 stereo source = `ImagePairStereoSource`, `SyntheticStereoSource` — 파일/합성 입력을
  `IStereoRawSource` 로 정규화해 테스트·리플레이·스모크 경로를 제공한다.

```mermaid
flowchart TB
    CLIENT["클라이언트<br/>(cndcam_ros, viewer)"]
    CLIENT -->|"IDepthCamera 만 안다"| IDC["IDepthCamera"]
    SCLIENT["스테레오 파이프라인<br/>(rectify + calcdepth)"]
    SCLIENT -->|"IStereoRawSource 만 안다"| SRC["IStereoRawSource"]
    IDC <|.. DA["CndUsbAdapter"]
    SRC <|.. SA["CnsGmslAdapter"]
    DA -->|흡수| EYS["uvcvideo + V4L2 (Linux)<br/>Media Foundation (Windows)"]
    SA -->|Linux 우선| V4L2["native V4L2 MMAP<br/>눈당 캡처 스레드 + 짝짓기<br/>(dma_buf zero-copy, GPU SW ISP)"]
    SA -->|fallback| CV["OpenCV CAP_V4L2"]
    SRC <|.. IPS["ImagePairStereoSource"]
    SRC <|.. SYS["SyntheticStereoSource"]
    IPS -->|파일 입력| FILE["PNG/JPEG image pair"]
    SYS -->|합성 입력| SYN["Generated stereo pattern"]
```

### 5.2 왜 Adapter 로 설계했는가 (설계 이유)

1. **장치·플랫폼 API 격리** — V4L2·Media Foundation 헤더/타입이 공개 API 로 새어나가지 않는다.
   사용자 코드와 다운스트림(ROS/뷰어)은 장치 API 를 몰라도 빌드/동작한다.
2. **카메라/소스 교체·추가의 국소화** — 새 장치 = 새 어댑터 1개. 기존 `IDepthCamera` / `IStereoRawSource`
   / 다운스트림은 **무수정**. (개방-폐쇄 원칙)
3. **플랫폼 분기 흡수** — GMSL 캡처는 옵션으로 분리한다. 각 어댑터를
   빌드 옵션으로 켜고 끄되 인터페이스는 동일.

### 5.3 백엔드/소스 계약 요약

| 이름 | 종류 | 입력/의존 | 출력 | 정렬 | confidence | capability | 상태 |
|---|---|---|---|---|---|---|---|
| `cnd_usb` (XU 전송) | `IDepthCamera` | 커널 uvcvideo + V4L2. **벤더 SDK 불필요** (레이아웃 아카이브 필요) | `Frame(color=BGR8 또는 비어 있음, color_right 선택, depth=Z16 mm)` | 칩 dewarp 내장이라 `distortion=None`. fx/cx 는 `CNDCAM_CND_USB_CALIB` 에서 | 없음 | `ICaptureModeControl` / exposure / depth device — 장치가 답하는 것만 | 실동작, 220 모드 |
| `cnd_usb` (스테레오 소스) | `IStereoRawSource` | 위와 같은 XU 전송, 컬러 핀만 | `StereoFrame(left/right=BGR8)` — 한 프레임의 좌우 절반 | 미정렬 또는 칩 정렬을 캡처 모드로 선택(초기값은 `CNDCAM_CND_USB_STEREO_MODE`) | 해당 없음 | `ICaptureModeControl` | 실동작, 30 모드 |
| `cns_gmsl` | `IStereoRawSource` | Linux native V4L2 MMAP(+dma_buf zero-copy), OpenCV V4L2 fallback | `StereoFrame(left/right=BGR8 + cuda_left/right)` + stereo capture metadata. host 뷰는 소비자가 `IStereoHostFrames` 로 끄면 비어 있다 | 해당 없음 | 해당 없음 | `IStereoSensorControl` / `IStereoSensorModes` / `IStereoHostFrames` / `IStereoRawPlanes` / `IMemoryReport` / `IStereoStreamInfo` / `IStereoIspControl` / `ISensorExposureControl` / `IStereoBoardTemperature` (native 경로, 온도는 CS 보드). 캡처·좌우 짝맞춤·센서는 이 백엔드(`backends/tegra/`), ISP·AE/AWB 는 prebuilt libnexell_swisp(`nexell::swisp::IspSession`). libnexell_swisp 가 없는 플랫폼에서는 빌드되지 않음 | 실장치 경로 |
| `image_pair` | `IStereoRawSource` | 파일 이미지 쌍 | `StereoFrame(left/right=BGR8)` | 해당 없음 | 해당 없음 | 없음 | 테스트용 |
| `synthetic` | `IStereoRawSource` | 합성 패턴 생성 | `StereoFrame(left/right=BGR8)` | 해당 없음 | 해당 없음 | 없음 | 테스트용 |

이 표의 목적은 "무엇이 실장비 경로이고, 무엇이 테스트/자리잡기용 구현인지"를 빠르게 드러내는 것이다.

`cnd_usb` 가 두 줄인 이유: 하나의 백엔드가 두 인터페이스(depth 카메라 /
스테레오 소스)를 가진다. 인터페이스는 팩토리 함수가 나눈다 — 같은 `"cnd_usb"` 키다. 클래스가 둘인 것은
`intrinsics()` 가 반환형만 달라 C++ 이 한 클래스에서 오버로드를 금지하기 때문이다.

### 5.4 CndUsbAdapter

`CndUsbAdapter` 는 CND 제품의 depth 칩 eYs3D eSP876 을 USB 로 여는 `IDepthCamera` 어댑터다. eSP876 은 칩
안에서 depth 를 계산해 color 와 함께 보내므로, host 입장에서는 depth 를 직접 내는 카메라다. 같은 장치를 raw
좌우 영상으로 보는 `CndUsbStereoSource` 도 같은 파일에 있다.

| 전송 | 의존 | 역할 |
|---|---|---|
| XU (기본) | Linux: 커널 uvcvideo + V4L2 와 UVC Extension Unit(`esp876/esp876_xu`). Windows: Media Foundation + KS | 벤더 SDK 없이 연다 |

capability 는 실제로 되는 것만 답한다(§6.3). 노출·화이트밸런스·power line 은 일반 V4L2 컨트롤이라
장치가 `VIDIOC_QUERYCTRL` 에 답하는 것만 쓸 수 있다. depth 출력 형식 레지스터와 플래시만 Extension Unit 을 거친다.

모듈 보드 온도(`IDeviceTemperature`)는 Extension Unit 의 I2C 통과 경로로 읽는다. 계층은 센서 노출 읽기와 같다.

| 계층 | 파일 | 하는 일 |
|---|---|---|
| 공개 capability | `include/cndcam/depth_capabilities.hpp` | `IDeviceTemperature::readTemperature(°C)` |
| 어댑터 | `cnd_usb_adapter.cpp` | `readModuleTemperature()`: 센서 위치(포트 0, 7-bit 0x48)와 °C 변환을 안다 |
| 전송 | `esp876/esp876_xu.cpp` | `XuDevice::readI2c()`: 주소·데이터 폭 8/16 bit 를 고르는 범용 I2C 읽기. 무엇을 읽는지는 모른다 |

센서는 NXP PCT2075TP(LM75 호환)다. 전원 인가 설정(normal, 100 ms 마다 변환)을 그대로 쓰므로 아무것도 쓰지
않는다. Temp 레지스터는 상위 11 bit 가 2의 보수 온도(0.125 °C/LSB)라 `(int16)raw / 256` 이 곧 °C 다.
통과 경로는 16-bit 값을 하위 바이트부터 돌려준다(`readSensorRegister` 와 같다). 응답하는 장치가 없으면 읽기
자체는 성공하고 모든 비트가 1(0xFFFF)이므로, 그 값은 실패로 본다.

depth 는 `esp876/esp876_depth.hpp` 가 Z16 millimetre 로 바꿔 `Frame::depth` 에 싣는다.

| 칩 출력 | 값 | 변환 |
|---|---|---|
| Z14 | 14-bit 거리(mm) | 그대로 |
| D11 | 11-bit disparity | 장치의 ZD 테이블로 mm |
| D8 | 8-bit disparity | 3비트 왼쪽으로 민 뒤 ZD 테이블로 mm |

## 6. 핵심 패턴 2 — Capability

### 6.1 문제: 카메라마다 다른 고유 기능

CND(eSP876)에는 칩 후처리, sparse 모드, 칩 rectification 같은 고유 기능이 있고, 노출·화이트밸런스 지원도
모듈마다 다르다. stereo raw source 에는 ISP 설정, 좌/우 개별 노출 같은 기능이 있다.
이를 전부 인터페이스에 넣으면 비대해지고, 지원 안 하는 구현은 빈 메서드를 떠안게 된다.

### 6.2 해결: capability 인터페이스 + 런타임 질의

각 고유기능을 **별도의 작은 인터페이스**로 정의하고, 어댑터는 자신이 지원하는 것만 **다중 상속**한다.
조회는 `queryCapability(id)` — 지원하면 캐스팅된 포인터, 아니면 `nullptr`.

```cpp
class IExposureControl {
public:
    static constexpr std::string_view kId = "cndcam.ExposureControl"; // 식별자
    virtual bool getAutoExposure(bool&) { return false; }
    virtual bool getExposure(int&) { return false; }
    virtual void setAutoExposure(bool) {}
    virtual void setExposure(int) {}
    // ...
};
// CndUsbAdapter : public IDepthCamera,
//                 public IExposureControl,
//                 public IWhiteBalanceControl,
//                 ...
void* CndUsbAdapter::queryCapability(std::string_view id) {
    if (id == ICaptureModeControl::kId) return static_cast<ICaptureModeControl*>(this);
    if (id == IExposureControl::kId) return static_cast<IExposureControl*>(this);
    if (id == IWhiteBalanceControl::kId) return static_cast<IWhiteBalanceControl*>(this);
    // ...
    return nullptr;
}
```

사용 측은 타입 안전 헬퍼 `as<T>()` 로 질의한다:

```cpp
if (auto* e = cam->as<IExposureControl>()) {   // 지원하는 카메라에서만 non-null
    e->setAutoExposure(false);
    e->setExposure(100);
}
```

```mermaid
flowchart LR
    Q["cam->as&lt;IExposureControl&gt;()"] --> QC["queryCapability(kId)"]
    QC -->|"CndUsbAdapter: 지원"| P["IExposureControl* (this)"]
    QC -->|"미지원"| N["nullptr"]
    P --> USE["setExposure(100)"]
    N --> SKIP["조용히 건너뜀"]
```

### 6.3 왜 문자열 식별자 + 다중상속인가

- **확장성**: 새 기능 = 새 인터페이스 추가 + 해당 어댑터만 상속/등록. `IDepthCamera`·기존 어댑터·
  다운스트림 **무수정**.
- **타입 안전**: `setConfig("exposure","100")` 같은 문자열 설정(파싱, 런타임 오류 위험)을
  컴파일 타임 타입(`setExposure(int)`)으로 대체.
- **느슨한 결합**: 사용 측은 "지원하면 쓰고, 아니면 만다" — 카메라 종류에 분기하지 않는다.

현재 depth 카메라 capability 는 다음처럼 분리되어 있다(`depth_capabilities.hpp`).

- `ICaptureModeControl`: 장치의 캡처 모드 목록과 선택
- `IDepthModeControl`: 같은 선택의 예전 형태. `ICaptureModeControl` 로 전달된다
- `IExposureControl`: auto exposure / exposure
- `IWhiteBalanceControl`: auto white balance / white balance
- `IDepthDeviceControl`: power line frequency
- `ISensorExposureControl`: 센서별 노출과 게인
- `IHardwarePostProcessControl`: 칩의 depth 후처리 블록
- `ISparseModeControl`: 칩의 sparse 모드와 그 파라미터
- `IChipRectification`, `IChipCorrectionStore`: 칩이 쓰는 rectification 과 보정값 저장
- `IDeviceInfo`: 펌웨어 버전 등 장치 정보
- `IDeviceTemperature`: 모듈 보드 온도

`CndUsbAdapter` 는 XU 전송으로 열렸을 때 이 전부를 답한다(`ISparseModeControl` 은 칩 레이아웃이 그 모드를 알 때만).

stereo raw source 쪽은 `stereo_capabilities.hpp` 에 따로 있다.

- `IStereoSyncControl`: hardware sync / 좌우 frame offset
- `IStereoSensorControl`: 좌/우 개별 exposure·gain 과 공용 range. 좌우가 독립 센서라 노출·게인을
  따로 잡는다
- `IStereoIspControl`: SW ISP 설정(AE, AWB, CCM, tone, noise reduction). 출력 형식은 open 때 정해져 여기 없다
- `IStereoSensorModes`: 드라이버가 정의한 sensor mode 목록(해상도 + 지원 fps). 모드 전환은
  `S_FMT` 재실행과 버퍼 재매핑을 요구하므로 조회 전용이고, 적용은 `StereoOpenParams::sensor_mode`
  에 넣고 재오픈하는 쪽이 한다
- `IStereoHostFrames`: 소비자가 device 뷰만 읽는다고 선언하는 스위치. 끄면 캡처가 host
  download 를 건너뛰고 `StereoFrame::left/right` 가 빈 채로 온다. 기본은 켬 — 빈
  `ImageBuffer` 는 기존 소비자가 기대하는 것이 아니다
- `IStereoRawPlanes`: ISP 전의 raw Bayer 영상도 `StereoFrame::raw_left/raw_right` 에 담을지 정하는 스위치
- `IStereoStreamInfo`: 협상된 스트림 정보(Bayer 배열과 비트 수 등)
- `IMemoryReport`: 소스가 할당한 캡처·ISP 버퍼를 눈마다 보고
- `IStereoBoardTemperature`: CS 카메라 보드 온도(°C). 드라이버의 읽기 전용 V4L2 컨트롤
  `camera_board_temperature`(0x009a2200, m°C)를 비디오 노드에서 읽는다. open 때 두 노드 중 컨트롤이 있는 쪽을
  `VIDIOC_QUERY_EXT_CTRL` 로 한 번 찾고, 읽기는 `VIDIOC_G_EXT_CTRLS` 의 errno 를 상태로 바꾼다(EINVAL
  NotSupported, ENODEV Disconnected, EIO IoError, ERANGE BackendError)

`CnsGmslAdapter` 는 `IStereoSensorControl` 을 native V4L2 경로로 열렸을 때만, `IStereoIspControl` 을 SW ISP
세션이 있을 때만, `IStereoBoardTemperature` 를 온도 컨트롤이 있는 노드를 찾았을 때만(CS 보드) 노출한다. OpenCV fallback 은 driver-private 컨트롤에 접근할 방법이 없다. 나머지는 항상 노출하고,
`IStereoSyncControl` 은 노출하지 않는다.

---

## 7. 핵심 패턴 3 — Decorator

### 7.1 Decorator 란

> **Decorator(데코레이터) 패턴**: 동일 인터페이스를 유지한 채 객체를 **감싸서 동작을 추가**하는
> 구조 패턴. 상속이 아니라 "감싸기(composition)"로 기능을 덧입힌다.

cndcam_depthcam 에서는 **"인터페이스를 바꾸지 않는 처리"** 에만 데코레이터를 쓴다. 예: `AlignDecorator`
(depth→color 정렬). Adapter(카메라 흡수)와 역할이 다르다 — Adapter 는 "다른 인터페이스를 IDepthCamera 로",
Decorator 는 "IDepthCamera 를 감싸 IDepthCamera 로(+처리)".

**AlignDecorator 구현(depth→color 재투영):** `AlignParams{color_intrinsics, R, t}`(depth→color 외부파라미터,
외부 파라미터 파일/벤더에서 확보)로 grab 결과 depth 를 color 프레임에 재투영한다 — deproject(K_depth⁻¹·[u,v,1]·Z)
→ 강체변환(R·P+t) → project(K_color) → **Z버퍼로 최근접 유지**. 구현은 `src/align.cpp` 에 있으며,
정렬 후에는 depth 를 새 버퍼로 교체하고 intrinsics 를 color 기준으로 갱신한다. 원본 color 메모리는 holder 로 유지하고,
confidence 는 픽셀 대응이 깨지므로 비운다. `color_intrinsics` 미지정 시 **패스스루**(무손상) — 기존 사용처 호환.
GMSL 패시브(SGBM)는 depth 가 이미 좌(color)와 같은 프레임이라 정렬 불필요 → 본 데코레이터는 depth 센서≠color
센서인 HW 뎁스(IDepthCamera) 경로용.

```cpp
class AlignDecorator final : public IDepthCamera {
    std::shared_ptr<IDepthCamera> inner_;
public:
    bool grab(Frame& out) override {
        if (!inner_->grab(out)) return false;
        detail::alignDepthToColor(out, params_); // ← 추가 처리
        return true;
    }
    void* queryCapability(std::string_view id) override {
        return inner_->queryCapability(id); // ★ 고유기능을 inner 로 위임
    }
    // open/close/isOpen/intrinsics 도 inner_ 로 전달
};
```

### 7.2 설계 핵심 — capability 위임

데코레이터의 함정: 카메라를 감싸면 안쪽의 고유기능(노출 제어 등)이 가려질 수 있다. 이를 막기 위해
`queryCapability()` 를 **inner 로 그대로 위임**한다. 즉 `AlignDecorator(CndUsbAdapter)` 로 감싸도
`as<IExposureControl>()` 가 여전히 동작한다.

```mermaid
flowchart LR
    C["cam = AlignDecorator(CndUsbAdapter)"]
    C -->|grab| G["inner.grab → alignDepthToColor"]
    C -->|"as&lt;IExposureControl&gt;()"| QC["queryCapability 위임"]
    QC --> INNER["CndUsbAdapter::queryCapability"]
    INNER --> CAP["IExposureControl* 반환 ✅"]
```

> `alignDepthToColor()` 는 현재 구현되어 있으며, 헤더에는 `CNDCAM_API` 로 export 된 선언만 두고
> 구현은 `src/align.cpp` 에 숨겨 ABI 경계를 유지한다. 데코레이터는 **벤더 무관 정렬이 필요할 때**(예: DCAM 후처리)
> 쓰는 일반화 지점이다.

---

## 8. Factory — 의미·역할·동작

### 8.1 의미와 역할

> **Factory(팩토리) 패턴**: 객체 **생성 로직을 한 곳에 캡슐화**하고, 클라이언트는 "무엇을 원하는지"
> (공식 제품 모델 또는 legacy backend 이름)만 전달한다. 구체 클래스(`CndUsbAdapter` 등)를 클라이언트가 직접 알 필요가 없다.

```cpp
// factory.hpp
CNDCAM_API std::string_view toString(DeviceFamily family);                    // "cnd", "cns"
CNDCAM_API std::string_view toString(DeviceModel model);                      // "cnd100" ...
CNDCAM_API std::shared_ptr<IDepthCamera> createDepthCamera(std::string_view backend); // "cnd100", "cnd110" (legacy "cnd_usb")
CNDCAM_API std::shared_ptr<IDepthCamera> createDepthCamera(DeviceModel model);
CNDCAM_API std::shared_ptr<IDepthCamera> createDepthCamera(DeviceFamily family);
CNDCAM_API std::shared_ptr<IStereoRawSource> createStereoRawSource(std::string_view backend); // "cns100", "cns101" (legacy "cns_gmsl" 등)
CNDCAM_API std::shared_ptr<IStereoRawSource> createStereoRawSource(DeviceModel model);
CNDCAM_API std::shared_ptr<IStereoRawSource> createStereoRawSource(DeviceFamily family);
CNDCAM_API StereoOpenParams defaultStereoOpenParams(DeviceFamily family);     // 소스 없이 기본 설정. 없으면 StereoOpenParams{}
```

### 8.2 동작

```mermaid
flowchart TB
    CALL["createDepthCamera(model)"] --> P["getProductProfile(model)"]
    P --> SW{"profile.kind"}
    SW -->|"DepthCamera (CND100 / CND110)"| D["createDepthCamera(profile.backend)<br/>= &quot;cnd_usb&quot;"]
    SW -->|"그 외"| N["nullptr"]
    D --> RET["shared_ptr&lt;IDepthCamera&gt;"]
```

```mermaid
flowchart TB
    CALL["createDepthCamera(name)"] --> SW{"public/legacy 문자열"}
    SW -->|"cnd100 / cnd110"| D["createDepthCamera(DeviceModel::CND*)"]
    SW -->|"cnd_usb"| D["make_shared&lt;CndUsbAdapter&gt;()"]
    SW -->|"그 외"| N["nullptr"]
    D --> RET["shared_ptr&lt;IDepthCamera&gt;"]
```

```mermaid
flowchart TB
    CALL["createStereoRawSource(model)"] --> P["getProductProfile(model)"]
    P --> SW{"profile.kind"}
    SW -->|"StereoSource (CNS100 / CNS101)"| S["createStereoRawSource(profile.backend)<br/>= &quot;cns_gmsl&quot;"]
    SW -->|"그 외"| N["nullptr"]
    S --> RET["shared_ptr&lt;IStereoRawSource&gt;"]
```

```mermaid
flowchart TB
    CALL["createStereoRawSource(name)"] --> SW{"public/legacy 문자열"}
    SW -->|"cnd_usb<br/>(Linux, Windows)"| U["make_shared&lt;CndUsbStereoSource&gt;()"]
    SW -->|"cns100 / cns101"| M["createStereoRawSource(DeviceModel::CNS*)"]
    SW -->|"cns_gmsl<br/>(CNDCAM_WITH_GMSL_STEREO)"| S["make_shared&lt;CnsGmslAdapter&gt;()"]
    SW -->|"image_pair<br/>(CNDCAM_WITH_STEREO_TEST_SOURCES)"| I["make_shared&lt;ImagePairStereoSource&gt;()"]
    SW -->|"synthetic<br/>(CNDCAM_WITH_STEREO_TEST_SOURCES)"| Y["make_shared&lt;SyntheticStereoSource&gt;()"]
    SW -->|"그 외"| N["nullptr"]
    U & M & S & I & Y --> RET["shared_ptr&lt;IStereoRawSource&gt;"]
```

```cpp
std::shared_ptr<IDepthCamera> createDepthCamera(std::string_view backend) {
    if (backend == "cnd100") return createDepthCamera(DeviceModel::CND100);
    if (backend == "cnd110") return createDepthCamera(DeviceModel::CND110);
    if (backend == "cnd_usb")      return std::make_shared<CndUsbAdapter>();   // eSP876 over USB (CND product path)
    return nullptr;             // 미지원/미컴파일 → nullptr
}

std::shared_ptr<IStereoRawSource> createStereoRawSource(std::string_view backend) {
#if defined(CNDCAM_HAS_CND_USB_STEREO)   // Linux, Windows
    if (backend == "cnd_usb") return std::make_shared<CndUsbStereoSource>();  // the same eSP876, raw L+R
#endif
    if (backend == "cns100") return createStereoRawSource(DeviceModel::CNS100);
    if (backend == "cns101") return createStereoRawSource(DeviceModel::CNS101);
#ifdef CNDCAM_WITH_GMSL_STEREO
    if (backend == "cns_gmsl") return std::make_shared<CnsGmslAdapter>();
#endif
#ifdef CNDCAM_WITH_STEREO_TEST_SOURCES
    if (backend == "image_pair")          return std::make_shared<ImagePairStereoSource>();
    if (backend == "synthetic")           return std::make_shared<SyntheticStereoSource>();
#endif
    return nullptr;
}

// 모델 오버로드는 제품 프로필의 backend 이름으로 위 문자열 팩토리를 부른다.
// CNS100/CNS101 → "cns_gmsl": CNDCAM_WITH_GMSL_STEREO 없이 빌드하면 nullptr.
std::shared_ptr<IStereoRawSource> createStereoRawSource(DeviceModel model) {
    const auto& profile = getProductProfile(model);
    if (profile.kind != DeviceKind::StereoSource) return nullptr;
    return createStereoRawSource(toString(profile.backend));
}
```

### 8.3 왜 Factory 인가 (설계 이유)

1. **런타임 선택** — public API 는 제품 모델(`CND100`, `CND110`, `CNS100`, `CNS101`)로 선택하고, legacy 툴/bring-up 은 backend 문자열도 계속 쓸 수 있다. 재컴파일 불필요.
2. **조건부 컴파일 은닉** — `#ifdef CNDCAM_WITH_GMSL_STEREO` 같은 빌드 옵션 분기를 팩토리 한 곳에 모은다.
   클라이언트는 공식 모델만 넘기면 되고, 내부 매핑은 팩토리가 맡는다. legacy backend 가 빌드 안 됐으면 `nullptr` 로 안전 실패.
3. **구체 타입 비노출** — 클라이언트는 `CndUsbAdapter` 헤더를 include 하지 않는다(벤더 격리 유지).
4. **일관된 생성점** — hardware depth camera 와 stereo raw source 가 각각 한 곳의 팩토리에서 생성돼 수명/소유가 통일.

> 동일 철학이 cndcam_calcdepth 의 `createCalcDepth("sgbm"|"nsdnet")` 에도 적용된다.

---

## 9. 핵심 알고리즘과 동작 흐름

### 9.1 grab 파이프라인 (공통 형태)

모든 하드웨어 어댑터와 stereo source 의 `grab()` 은 다음 4단계를 따른다:

```mermaid
flowchart LR
    A["1. 장치에서 프레임 취득<br/>(ioctl / 파일 / 합성)"]
    B["2. (옵션) 처리<br/>align, 포맷 변환"]
    C["3. wrapFrame: cv::Mat→Frame<br/>holder 에 소유, ImageBuffer 뷰 채움"]
    D["4. 메타 채움<br/>intrinsics, seq++, timestamp_ns"]
    A --> B --> C --> D
```

### 9.1.1 메모리 수명과 복사 비용

`wrapFrame()` / `wrapStereoFrame()` 의 핵심 역할은 `cv::Mat` 소유권을 `FrameMeta::holder` 로 넘기고,
공개 API 에는 `ImageBuffer` 뷰만 남기는 것이다.

```mermaid
flowchart LR
    MAT["cv::Mat 들"] --> WRAP["wrapFrame / wrapStereoFrame"]
    WRAP --> HOLD["holder(shared_ptr<void>)"]
    WRAP --> VIEW["ImageBuffer 뷰"]
    HOLD --> LIFE["Frame 복사 시 수명 공유"]
```

- `Frame` / `StereoFrame` 복사는 **얕은 복사**다. 픽셀 자체를 다시 복사하지 않고 포인터와 `shared_ptr` 만 공유한다.
- 어댑터가 벤더 버퍼를 그대로 오래 보장할 수 없을 때는 `cv::Mat::clone()` 으로 **한 번만 깊은 복사**한 뒤 holder 에 넣는다.
- 파일/합성 source 도 public contract 관점에서는 동일하다. 소비자는 "holder 가 살아 있는 동안 버퍼 유효"만 믿으면 된다.
- `confidence` 가 채워진 경우에도 동일 원칙을 따른다. 정렬/재투영으로 픽셀 대응이 깨지면 confidence 는 비워질 수 있다.

### 9.2 depth 정규화 — Z16 milimeter 계약

다운스트림이 카메라 종류를 몰라도 되도록, depth 출력 단위를 **공통 계약**으로 통일한다.

- **포맷**: `PixelFormat::Z16` (16-bit unsigned, 원시 단위).
- **스케일**: `Intrinsics::depth_scale` 로 미터 환산. `meters = raw * depth_scale`.
  - CND(eSP876): `0.001`(1mm) 정규화 → `raw=1000` 이 1m.

```mermaid
flowchart LR
    RAW["raw Z16 (uint16)"] -->|"× depth_scale"| M["거리(m)"]
    subgraph 예시
        E1["raw 4000 × 0.001 = 4.0 m"]
        E2["raw 1000 × 0.001 = 1.0 m"]
    end
```

이 계약 덕분에 뷰어·검증앱·ROS CameraInfo 가 **모든 카메라에 동일 코드**로 동작한다.

### 9.3 검증 알고리즘 — p01/p99 백분위 (depth_metrics)

depth 출력 정상성 판정에서 **절대 min/max 대신 1·99 백분위수**를 쓴다. 먼 배경/노이즈 소수
픽셀이 절대 최대값을 끌어올려 오탐(FAIL)나는 것을 막는다.

```mermaid
flowchart LR
    D["depth 프레임"] --> V["유효 픽셀(>0) 추출"]
    V --> S["정렬 → p01, p99, median, mean, stddev, valid_ratio"]
    S --> J{"ValidationCriteria 비교"}
    J -->|"valid_ratio≥0.3 &<br/>p01≥min & p99≤max"| PASS
    J -->|else| FAIL["사유 목록 반환"]
```

### 9.4 정렬 경로 — `AlignDecorator`

depth 와 color 좌표계를 맞추는 공통 경로는 `AlignDecorator` 다(§7). 벤더와 무관하게 외부 `R,t` 로
depth 를 color 프레임에 재투영한다. reprojection 비용이 들고 confidence 는 비워진다.

- 이미 depth 가 color 프레임 기준인 stereo 경로(SGBM 결과 등)에는 정렬을 다시 적용하지 않는다.

---

## 10. C-ABI — 필요성과 구성 이유

### 10.1 왜 C-ABI 가 필요한가

C++ 라이브러리를 그대로 외부에 노출하면 다음이 깨진다:

```mermaid
flowchart TB
    PROB["C++ 직접 노출의 문제"]
    PROB --> P1["이름 맹글링(name mangling)이<br/>컴파일러/버전마다 다름"]
    PROB --> P2["STL/예외/템플릿 ABI 불안정<br/>(libstdc++ vs libc++ 등)"]
    PROB --> P3["타 언어(Python/C#/Rust)에서<br/>C++ 심볼 직접 호출 불가"]
    PROB --> P4["OpenCV 등 의존 타입이<br/>경계로 새어나감"]
    SOL["→ 안정적인 C 경계(C-ABI shim) 제공"]
    P1 & P2 & P3 & P4 --> SOL
```

- **C ABI 는 사실상 표준** — 거의 모든 언어가 C 함수를 호출(FFI)할 수 있다. Python `ctypes`/`pybind11`,
  C#, Rust, Java JNI 모두 C 경계를 통한다.
- **버전/컴파일러 독립** — C 심볼은 맹글링이 없어 `.so`/`.dll` 경계가 안정적.

### 10.2 어떻게 구성했는가

```mermaid
flowchart LR
    subgraph C["C 경계 (cndcam_c.h)"]
        H["불투명 핸들<br/>cndcam_camera_t"]
        FN["C 함수<br/>create/open/grab/...<br/>last_status/last_message/log"]
        ST["plain struct<br/>cndcam_frame_t"]
        EN["enum (format/model)"]
    end
    subgraph CPP["C++ 구현 (cndcam_c.cpp)"]
        IMPL["struct cndcam_camera {<br/> shared_ptr&lt;IDepthCamera&gt; cam;<br/> Frame last; }"]
    end
    FN --> IMPL
    IMPL --> CXX["createDepthCamera / grab / as&lt;Cap&gt;"]
```

구성 원칙:
1. **불투명 핸들** — `typedef struct cndcam_camera* cndcam_camera_t;`. 내부는 C 측에 숨긴다.
   내부 구조체가 `shared_ptr<IDepthCamera>` 와 **마지막 Frame** 을 보관한다.
2. **plain struct 로 데이터 전달** — `cndcam_frame_t` 는 포인터+크기+stride+intrinsics 만 담는다.
   C++/OpenCV 타입 없음. enum 값은 `PixelFormat` 과 **동일 정수**로 맞춰 변환 비용 0.
3. **버퍼 수명 규약** — grab 결과 포인터는 "다음 grab/close/destroy 전까지 유효(비소유)".
   핸들이 `Frame last` 를 보관해 holder(픽셀)를 살려둔다.

```mermaid
sequenceDiagram
    participant PY as 외부(예: Python ctypes)
    participant C as cndcam_c (C 경계)
    participant CPP as IDepthCamera (C++)
    PY->>C: cndcam_create("cnd110")
    C->>CPP: createDepthCamera() → shared_ptr 보관
    PY->>C: cndcam_open(cam, MID, 640,480,30, NULL)
    C->>CPP: cam->openDevice(params) → 0 / -(StatusCode)
    PY->>C: cndcam_grab(cam, &frame_t)
    C->>CPP: cam->grabFrame(last)
    Note over C: last.color/depth 포인터를<br/>frame_t 로 복사(얕음)
    C-->>PY: 0 + frame_t(buffers valid until next call)
    PY->>C: cndcam_last_message(cam)  (실패 시)
    C-->>PY: "need two capture nodes ... found 0"
    PY->>C: cndcam_destroy(cam)
```

4. **반환코드 규약** — `0`=성공, `<0`=실패이며 값은 `-(cndcam_status_t)` 이다(`cndcam::StatusCode` 와 같은 값:
   `-1` 인자오류, `-2` 장치 없음, `-3` 사용 중, `-4` 권한, `-5` 타임아웃, `-8` 분실 …).
   부호만 보는 호출자와 호환되며, 상세는 `cndcam_status_name()` 으로 이름을 얻는다.
5. **원인 조회** — `cndcam_last_status()` / `cndcam_last_system_code()` / `cndcam_last_message()`. 핸들이 있으면
   그 핸들의 마지막 open/grab, `NULL` 이면 호출 스레드의 마지막 실패(`cndcam_create()` 가 `NULL` 을 돌려준
   이유를 알려준다). 메시지 포인터는 다음 호출 전까지 유효하다.
6. **로그** — `cndcam_set_log_callback(fn, user)` / `cndcam_set_log_level()`. 콜백은 임의 스레드에서 호출될 수
   있고 언제든 교체할 수 있다.
7. **예외 차단** — 모든 진입점이 `try/catch` 로 감싸져 있어 C++ 예외는 `CNDCAM_ERR_INTERNAL` 로 바뀐다.

### 10.3 현재 C-ABI 의 범위와 한계

현재 C-ABI 는 intentionally small surface 이다.

- 포함:
  - 생성/파괴
  - open/close/is_open
  - `grab()`
  - 상태 코드·원인 조회(`cndcam_last_*`)·로그 콜백
- 아직 미포함:
  - exposure / white balance / depth device 등 capability
  - stereo raw source 계열 API
  - `AlignDecorator` 설정

즉, C-ABI 는 현재 **가장 공통적인 depth-camera 경로**만 노출한다. capability 전체를 C 로 복제하지 않은 이유는
ABI 표면을 작게 유지하고, 실제 필요가 확인된 기능부터 단계적으로 늘리기 위해서다.

> Python 바인딩(`python/`, 모듈 `cndcam`)은 C-ABI 가 아니라 pybind11 로 C++ API 를 직접 감싼다
> ([PYTHON_API_REFERENCE](../../doc/PYTHON_API_REFERENCE.md)). C-ABI 와 plain-buffer 는 C 와 그 밖의 언어(ctypes 등)의
> 부착점으로 유지한다.

---

## 11. 현재 CNS GMSL 릴리즈 경로

- CNS 좌우 카메라(눈마다 `/dev/videoN` 하나) 입력은 Linux native V4L2 MMAP을 우선 사용한다.
- 눈마다 dequeue 스레드(`captureDequeueLoop`)가 버퍼를 받아 쥐고, 짝짓기 스레드(`pairingLoop`)가
  timestamp 로 짝을 맞추고, ISP 스레드(`ispLoop`)가 짝을 SW ISP 세션에 넘긴다. 짝짓기는 timestamp 만
  있으면 되므로 ISP 앞에 둔다. 그래서 버려지는 프레임은 변환 비용이 들지 않는다.
- 두 센서는 하드웨어로 프레임 동기된다(드라이버가 한쪽을 dual-sync master, 다른 쪽을 slave 로
  arm). 그래도 짝짓기는 필요하다 — 버퍼가 V4L2 에 늦게
  올라온 눈은 직전 프레임을 들고 있어서, 그대로 쌍을 만들면 한 프레임(33.3 ms) 어긋난다.
  짝짓기 스레드는 어긋난 경우 **뒤처진 눈의 다음 프레임을 한 번만** 기다리고, 간격이 줄 때만
  교체한다. 상한이 핵심이다 — 상한 없이 재시도하면 스트림이 중단(starve)된다.
- `CNDCAM_WITH_JETSON_CAPTURE` 빌드에서는 raw Bayer 를 Nexell SW ISP(`nexell::swisp::IspSession`)가 GPU 에서
  처리한다. 버퍼는 `VIDIOC_EXPBUF` 로 내보낸 dma_buf 그대로(`nexell::swisp::Buffer::fromDmaBuf()`) 넘겨 업로드가
  없다. 내보내지 못한 버퍼는 매핑을 읽는다. ISP 가 다 읽을 때까지 버퍼를 드라이버에 돌려주지 않는다.
- 자동 노출과 화이트밸런스는 SW ISP 세션의 루프가 돌린다. `StereoOpenParams::isp`(`IspConfig`)의
  `ae.enabled`, `awb.enabled` 로 켜고 끈다.
- host download 는 선택이다. 소비자가 `IStereoHostFrames` 로 끄면 `StereoFrame::left/right`
  가 비고 device 뷰만 채워진다.
- ISP 가 앞 짝을 처리하는 동안 온 짝은 변환 전에 버린다. 그래서 처리 지연이 입력 backlog 로 쌓이지 않는다.
- native 초기화 실패 시 OpenCV `CAP_V4L2` 비동기 경로로 fallback한다. 이 경로도 같은 하드웨어
  동기를 쓰므로 timestamp 로 캡처를 되돌리는 재시도는 하지 않는다.
- 센서마다 장치 노드가 따로 있다. 한 장치가 좌우 영상을 한 프레임에 담아 보내는 side-by-side 입력은 없다.
  image-pair, synthetic 입력은 별도 소스(`CNDCAM_WITH_STEREO_TEST_SOURCES`)다.

---

## 12. 빌드 구성과 가시성

### 12.1 빌드 옵션

| 옵션 | 기본 | 효과 |
|---|---|---|
| `CNDCAM_WITH_GMSL_STEREO` | ON (Linux 만) | GMSL stereo adapter build (Linux native V4L2 MMAP, OpenCV V4L2 fallback) |
| `CNDCAM_WITH_STEREO_TEST_SOURCES` | ON | Build non-hardware stereo sources such as synthetic and image-pair inputs |
| `CNDCAM_BUILD_C_API` | ON | C-ABI shim(`depthcam_c`) 빌드 |
| `CNDCAM_WITH_JETSON_CAPTURE` | CUDA 컴파일러가 있는 Jetson 에서 ON, 그 밖은 OFF | Nexell SW ISP 를 GPU 에서 쓰는 CNS 캡처. Jetson 에서 OFF 면 GMSL 카메라를 빌드하지 않는다(경고) |
| `CNDCAM_ESP876_LAYOUT_LIB` / `CNDCAM_ESP876_LAYOUT_SRC` | 비어 있음 | eSP876 레이아웃 모듈. 비우면 `prebuilt/esp876_layout/` 에서 아키텍처에 맞는 아카이브를 찾고, 없으면 stub 이 들어가 eSP876 이 열리지 않는다 |

- `cnd_usb_adapter` 는 항상 소스에 포함된다.

### 12.2 심볼 가시성

```mermaid
flowchart LR
    HID["CMAKE_CXX_VISIBILITY_PRESET hidden<br/>(기본 모든 심볼 숨김)"]
    API["CNDCAM_API 매크로<br/>(공개할 심볼에만 default 가시성)"]
    HID --> RESULT["공개 API 표면 최소화<br/>(factory 함수 등만 export)"]
    API --> RESULT
```

- 라이브러리 타깃은 `cndcam::depthcam`(별칭), C-ABI 는 `cndcam::depthcam_c`.
- `find_package(cndcam_depthcam)` 로 설치본 사용 가능(`cndcam_depthcamConfig.cmake`, `find_dependency(cndcam_core)`).

---

## 13. 확장 가이드

### 13.1 새 hardware depth 카메라 추가

```mermaid
flowchart TB
    S1["1. backends/foo_adapter.{hpp,cpp}<br/>class FooAdapter : public IDepthCamera"]
    S2["2. open/grab/intrinsics/close 구현<br/>+ wrapFrame 으로 Frame 채움"]
    S3["3. factory.cpp 에 분기 추가<br/>if (backend=='foo') make_shared&lt;FooAdapter&gt;()"]
    S4["4. CMakeLists 에 소스/옵션 추가"]
    S5["5. (선택) capability 다중상속<br/>+ queryCapability 등록"]
    S1 --> S2 --> S3 --> S4 --> S5
    NOTE["IDepthCamera / Frame / 다운스트림은 무수정"]
```

### 13.2 새 stereo raw source 추가

```mermaid
flowchart TB
    S1["1. sources/foo_stereo_source.{hpp,cpp}<br/>class FooStereoSource : public IStereoRawSource"]
    S2["2. open/grab/intrinsics/close 구현<br/>+ wrapStereoFrame 으로 StereoFrame 채움"]
    S3["3. factory.cpp 에 분기 추가<br/>if (backend=='foo') make_shared&lt;FooStereoSource&gt;()"]
    S4["4. CMakeLists 에 소스/옵션 추가"]
    S5["5. (선택) stereo capability 등록<br/>IStereoSyncControl / IStereoSensorControl"]
    S1 --> S2 --> S3 --> S4 --> S5
```

하드웨어를 붙이는 stereo adapter 는 `backends/` 에, 파일/합성/리플레이 같은 비하드웨어 입력은
`sources/` 에 둔다. 이 분리는 "실장비 adapter" 와 "테스트용 source" 의 역할을 섞지 않기 위한 규칙이다.

`backends/` 안은 한 단계 더 나뉘는데, 기준은 "칩 의존이 있나"가 아니라 **"어댑터인가"**다.

**어댑터는 칩 의존이 있어도 `backends/` 바로 밑에 둔다.** `*_adapter.{hpp,cpp}` 는 이 모듈이
바깥에 내놓는 구현체 목록이고, 그 목록은 한눈에 보여야 한다 — `factory.cpp` 가 고르는 대상이
정확히 이것들이기 때문이다. `cnd_usb_adapter` 가 eSP876 에 묶여 있다는 사실은 폴더가 아니라
그 파일이 `esp876/` 를 include 한다는 데서 드러나면 된다.

칩 이름 폴더(`esp876/`, `tegra/`)에는 **그 칩에서만 쓰이는 것**이 들어간다. 대부분은 칩에
직접 묶인 기계장치다 — 레지스터 전송, 플래시 읽기, 페이로드 디코드, 캡처 드라이버.
다만 기준은 "칩 코드인가"가 아니라 "그 칩만 쓰는가"다. 소비자가 한 칩뿐이면 코드 자체가
플랫폼 중립이어도 그 폴더에 둔다. 어느 쪽이든 어댑터가 아니고, 어댑터 목록을 읽는 사람이
함께 볼 필요도 없다.

폴더 이름은 보드가 아니라 **실리콘**을 가리킨다 — `jetson/` 이 아니라 `tegra/` 인 이유이고,
나중에 다른 AP(`exynos/` 등)가 붙을 때 기준이 하나로 유지되기 때문이다. 칩 폴더 안의 파일도
**코드가 그 칩에 묶인** 파일은 같은 접두사를 단다(`tegra_v4l2_capture`, `tegra_eye_capture`). 이름만 범용처럼 보이는 파일이 칩 폴더에 앉아 있으면 "이건 왜
여기 있나"를 매번 다시 따져야 하는데, 접두사가 그 질문을 없앤다.

**둘째 AP가 붙을 때 `exynos_v4l2_capture` 를 새로 쓰는 게 아니다.** V4L2 는 커널 표준이라
버퍼 큐 부분은 어느 SoC에서도 같고, 달라지는 건 컨트롤 체계·raw 정렬·타임스탬프 클럭·
zero-copy import 뿐이다. 그래서 그때 할 일은 커널 표준 부분을 공용 엔진으로 빼내고
칩 폴더에는 쿼크만 남기는 것이다. 그 이음새를 어디에 그을지는 추측할 필요가 없다 —
`cnd_usb_adapter` 안의 `CaptureNode` 가 Tegra 아닌 두 번째 V4L2 소비자이고, 둘의 교집합이
곧 공용 엔진이다. 구현이 하나일 때 추상화를 그리지 않기 위해 지금은 미뤄 둔다.

### 13.3 새 고유기능 추가 (예: depth preset)

1. `capabilities.hpp` 에 `class IDepthPreset { static constexpr kId=...; virtual void setPreset(int)=0; };`
2. 지원 어댑터가 `public IDepthPreset` 다중상속 + `queryCapability` 에 등록.
3. 사용 측: `if (auto* p = cam->as<IDepthPreset>()) p->setPreset(n);`
4. (선택) C-ABI 에 `cndcam_set_preset()` 추가.

→ `IDepthCamera`·기존 어댑터·다운스트림 **무수정**.

---

## 14. 부록

### 14.1 파일 맵

```
cndcam_depthcam/
├─ include/cndcam/
│  ├─ idepth_camera.hpp        # IDepthCamera + as<Cap>()
│  ├─ istereo_raw_source.hpp   # IStereoRawSource + as<Cap>()
│  ├─ capabilities.hpp         # umbrella header for depth/stereo capability interfaces
│  ├─ factory.hpp              # createDepthCamera() / createStereoRawSource()
│  ├─ depth_capabilities.hpp   # depth-camera-specific capabilities
│  ├─ stereo_capabilities.hpp  # stereo-source-specific capabilities
│  ├─ device_calibration.hpp   # 모듈이 가진 스테레오 캘리브레이션 읽기 (eSP876 flash)
│  ├─ usb_device_probe.hpp     # USB 장치 열거 (CND)
│  ├─ v4l2_device_probe.hpp    # V4L2 노드 열거
│  ├─ gmsl_device_probe.hpp    # GMSL 노드 열거 (CNS)
│  ├─ context.hpp / device.hpp / pipeline.hpp / frame.hpp / stream_profile.hpp
│  │                           # Context/Device/Sensor/Pipeline/FrameSet: CND 장치 열거, 센서별 스트림, 프레임 묶음
│  ├─ isp_config_io.hpp        # IspConfig YAML 읽기/쓰기 (SW ISP 빌드에서만)
│  ├─ version.hpp              # 라이브러리 버전
│  └─ decorators/
│     └─ align_decorator.hpp   # AlignDecorator (capability 위임)
├─ src/
│  ├─ factory.cpp              # public model / internal backend selector
│  ├─ frame_internal.hpp       # wrapFrame / wrapStereoFrame
│  ├─ align.cpp                # AlignDecorator
│  ├─ context.cpp / device.cpp / pipeline.cpp # 상위 API 구현
│  ├─ usb_device_probe.cpp / v4l2_device_probe.cpp / gmsl_device_probe.cpp
│  ├─ version.cpp
│  ├─ backends/                # 어댑터만. 한 칩에만 필요한 것은 한 단계 아래
│  │  ├─ cnd_usb_adapter.*    # implementation file for internal backend `cnd_usb`
│  │  ├─ cns_gmsl_adapter.*   # eye thread 2개 + 짝짓기/노출 루프 (internal backend `cns_gmsl`)
│  │  ├─ esp876/              # eSP876 depth ASIC 자체가 요구하는 것
│  │  │  ├─ esp876_xu.*          # UVC Extension Unit 전송
│  │  │  ├─ esp876_flash.*       # 같은 전송 위의 on-chip flash 읽기, 보호 장치를 둔 캘리브 쓰기
│  │  │  ├─ esp876_depth.hpp     # Z14/D11/D8 페이로드 디코드 + ZD 테이블
│  │  │  ├─ esp876_layout.hpp    # 벤더 상수 경계 (구현은 리포지토리 밖)
│  │  │  ├─ esp876_layout_stub.cpp # 아카이브가 없을 때의 stub
│  │  │  └─ esp876_*_win.*       # Windows: Media Foundation 캡처·컨트롤·장치 기술자
│  │  └─ tegra/               # NVIDIA Tegra SoC (VI 드라이버와, 없는 하드웨어 ISP)
│  │     ├─ tegra_v4l2_capture.* # VI 용 MMAP capture: sensor_mode, MSB 정렬 raw, dma_buf zero-copy
│  │     └─ tegra_eye_capture.*  # 눈 하나의 캡처 + 프레임별 센서 상태
│  └─ sources/
│     ├─ image_pair_stereo_source.* # 파일 기반 stereo source
│     └─ synthetic_stereo_source.*  # 합성 stereo source
├─ c_api/
│  ├─ include/cndcam/cndcam_c.h  # C 경계(불투명 핸들 + plain struct + 상태코드/원인/로그)
│  └─ src/cndcam_c.cpp           # C++ 구현 래핑
├─ cmake/cndcam_depthcamConfig.cmake.in
└─ CMakeLists.txt
```

### 14.2 에러 처리 정책

| 계층 | 정책 |
|---|---|
| 어댑터 `open/grab` | 실패 시 `false` 반환 + `lastStatus()` 에 원인(`Status`). `false` 인데 `lastStatus()` 가 `Ok` 인 상태는 없다(§4.1). 벤더 예외는 어댑터 내부에서 잡아 로그+`Status`. |
| `openDevice/grabFrame` | 같은 동작을 `Status` 로 반환(권장 진입점). |
| `Context`/`Device`/`Sensor`/`Pipeline` | 전부 `Status`/`Result<T>` 반환. 스트리밍 중 오류는 `Sensor::setErrorCallback`, `Pipeline::waitForFrames()`. |
| Factory | 미지원/미컴파일 백엔드 → `nullptr`. C-ABI 에서는 `cndcam_last_message(NULL)` 에 이유가 남는다. |
| C-ABI | 예외를 경계 밖으로 던지지 않음. 반환코드 `-(status)` + `cndcam_last_*`. |

로그 기대치는 계층별로 다음과 같다.

- 벤더 SDK 를 직접 다루는 어댑터는 **원인 로그를 `CNDCAM_LOG_*` 로 남기고** `false` + `Status` 를 반환한다.
  라이브러리 코드에서 `std::cerr` 직접 출력은 쓰지 않는다(§4.3).
- Factory 는 선택 실패만 표현하고 `nullptr` 을 반환한다.
- C-ABI 는 C 호출자에게 예외를 넘기지 않고 **반환코드 + `cndcam_last_*`** 로 실패를 전달한다.

### 14.3 설계 원칙 요약 (한 줄 정리)

| 패턴/요소 | 한 줄 요약 |
|---|---|
| **Adapter** | 제각각인 벤더 API 를 `IDepthCamera` 또는 `IStereoRawSource` 로 흡수 → 장치 교체가 어댑터 1개 추가로 끝남 |
| **Capability** | 고유기능을 인터페이스에 넣지 않고 `queryCapability`/`as<T>()` 로 런타임 질의 → 인터페이스 비대화·강제 빈구현 방지 |
| **Decorator** | 인터페이스 유지 처리(정렬 등)를 감싸기로 추가, `queryCapability` 위임으로 고유기능 보존 |
| **Factory** | 생성 로직 캡슐화 + 런타임 백엔드 선택 + 조건부 컴파일 은닉 |
| **plain-buffer Frame** | OpenCV 비노출로 ABI 안정 (배포/크로스플랫폼/타언어) |
| **C-ABI shim** | 맹글링 없는 C 경계로 언어/컴파일러 독립, Python 등 부착점 |
| **Z16-mm 계약** | depth 단위 통일 → 다운스트림이 카메라 무관 단일 코드 |

---

*작성: 2026-06-26 · 마지막 검토: 2026-12-10 · CNDCAM SDK / cndcam_depthcam 설계 문서*
