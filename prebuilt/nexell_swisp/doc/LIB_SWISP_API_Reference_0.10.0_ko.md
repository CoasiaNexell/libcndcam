<!-- 처음 버전은 ~/work/Nexell_SW_ISP_API_Reference_0.9.2.html (2026-11-19)을 Markdown으로 옮긴 것(1.3절 그림만 mermaid로 다시 그림). 그 뒤 0.10.0까지의 변경을 반영했다(부록 C). -->

# Nexell SW ISP API Reference 0.10.0

libnexell_swisp 0.10.0 · 2026-12-03 (0.9.2 대비 바뀐 것: [부록 C](#부록-c-변경-이력))

**목차**

- 1. 개요
- 2. 데이터 타입
- 3. 에러와 로그
- 4. API 함수
- 5. 센서 연결 (SensorControl)
- 6. 사용 예제
- 부록 A. 성능과 자원
- 부록 B. 설치와 프로파일
- 부록 C. 변경 이력

## 1. 개요

### 1.1 Nexell SW ISP란

Nexell SW ISP는 카메라 센서의 RAW Bayer 영상을 사람이 보거나 비전 알고리즘에 넣을 수 있는 영상(BGR8 또는 Gray8)으로 바꿔 주는 **GPU 기반 소프트웨어 ISP**다. 하드웨어 ISP를 쓰지 않고 Jetson의 GPU(CUDA)에서 동작하므로, 하드웨어 ISP가 지원하지 않는 센서나 스테레오 카메라에도 같은 화질 처리를 적용할 수 있다.

라이브러리는 `libnexell_swisp.so`, C++17 API는 namespace `nexell::swisp`, 헤더는 `<nexell/swisp/...>`다.

### 1.2 주요 기능

| 기능 | 내용 |
|---|---|
| 영상 처리 | Black level 보정, lens shading 보정, demosaic, noise reduction(luma·chroma), color correction(CCM), tone curve(sRGB·gamma, contrast, lift), sharpening |
| AE (자동 노출) | 영상 밝기를 측정해 센서의 exposure·gain을 직접 조절한다. Flicker(50/60 Hz) 방지, 측광 영역(ROI), 노출 보정(EV) 지원 |
| AWB (자동 화이트밸런스) | 조명의 색온도를 추정해 센서의 R/B 밸런스를 조절하고, 그 밸런스에 맞는 CCM을 적용한다 |
| 스테레오 | 좌우 카메라 한 쌍을 한 세션으로 처리한다. 두 카메라가 같은 노출·화이트밸런스를 쓰므로 좌우 영상의 밝기와 색이 맞는다 |
| Zero-copy 입출력 | 캡처 버퍼(dma_buf)를 복사 없이 입력으로 받고, 결과를 GPU 메모리에 둔 채 다음 단계(예: depth 계산)로 넘길 수 있다 |
| 프로파일 | 카메라 모듈별 특성(센서, 렌즈, 색 캘리브레이션, 튜닝 값)을 YAML 파일로 관리한다. 기본 프로파일은 라이브러리와 함께 설치된다(부록 B) |

AF(자동 초점)는 지원하지 않는다.

### 1.3 라이브러리가 하는 일과 앱이 하는 일

SW ISP는 **카메라를 열지 않는다.** 캡처는 앱(또는 libcndcam 같은 카메라 SDK)이 하고, SW ISP는 넘겨받은 프레임을 처리한다. 덕분에 실시간 카메라뿐 아니라 녹화한 RAW 파일이나 테스트 영상도 같은 API로 처리할 수 있다.

```mermaid
flowchart LR
    subgraph APP["앱 (또는 카메라 SDK)"]
        S["카메라 센서"]
        C["캡처 (V4L2 등)"]
        SC["SensorControl 구현<br/>센서 값을 읽고 쓰는 창구"]
    end
    subgraph ISP["Nexell SW ISP (IspSession)"]
        P["ISP 처리 (GPU)<br/>BLC · LSC · demosaic · NR · CCM · tone · sharpen"]
        A["AE / AWB<br/>세션의 자체 thread에서 동작"]
    end
    S --> C
    C -- "RawFrame (RAW + 센서 상태)" --> P
    P -- "Frame (결과 영상 + AE/AWB 상태)" --> APP
    P -- "영상 통계" --> A
    A -- "exposure · gain · balance 쓰기" --> SC
    SC --> S
```

*앱은 캡처와 센서를, SW ISP는 영상 처리와 AE/AWB 판단을 맡는다*

| SW ISP가 맡는 일 | 앱이 맡는 일 |
|---|---|
| RAW → BGR8/Gray8 변환<br>AE/AWB 판단과 센서 값 쓰기(SensorControl을 통해)<br>프로파일 읽기와 설정 값 검사 | 카메라 열기·스트리밍·캡처<br>좌우 프레임 짝 맞추기(스테레오)<br>센서 드라이버 접근(SensorControl 구현)<br>각 프레임이 찍힌 센서 상태 전달 |

AE/AWB는 **실제 센서가 연결된 세션에서만** 동작한다. Open할 때 `SensorControl`을 넘기면 세션이 자체 thread에서 AE/AWB를 돌리고 센서 값을 바꾼다. 넘기지 않으면(녹화 영상 재생 등) AE/AWB는 동작하지 않고, 각 프레임에 적힌 센서 상태에 맞춰 영상만 처리한다.

> CNS GMSL 스테레오 카메라를 쓰는 경우, libcndcam의 depth camera API가 캡처와 SensorControl을 이미 구현하고 있다. 이 문서의 API는 직접 캡처를 구현하거나 녹화 영상을 처리하는 경우에 필요하다.

### 1.4 기본 사용 흐름

1. `RawParams`에 입력 크기, Bayer 패턴, 비트 수를 채우고, `defaultConfig()`로 기본 ISP 설정을 가져온다.
2. `openRaw()`로 세션을 연다. 실시간 카메라라면 `SensorControl`도 함께 넘긴다.
3. 프레임마다 RAW 버퍼와 그 프레임의 센서 상태를 `RawFrame`에 담아 `process()`를 호출하고, 결과 영상을 `Frame`으로 받는다.
4. 필요하면 동작 중에 `setConfig()`로 설정을 바꾼다(다음 프레임부터 적용).
5. 끝나면 세션을 닫는다(`close()` 또는 소멸).

### 1.5 지원 환경

| 항목 | 내용 |
|---|---|
| 플랫폼 | NVIDIA Jetson Orin 계열 (GPU sm_87) |
| OS | JetPack 6.2 (Ubuntu 22.04, CUDA 12.6) · JetPack 7.2 (Ubuntu 24.04, CUDA 13.2). JetPack마다 패키지가 따로 있다(부록 B.1) |
| 언어 | C++17. 구조체에 `std::string`, `std::vector`가 들어 있어 C ABI가 아니므로, 같은 컴파일러와 표준 라이브러리로 빌드한 앱에서 쓴다 |
| 의존 | CUDA runtime, EGL, OpenCV(JetPack 6.2: 4.10, JetPack 7.2: 4.14. `/usr/local`에 설치) |
| 입력 | RAW Bayer 8~16비트, 크기는 짝수, Mono(카메라 1대) 또는 Stereo(2대) |

### 1.6 헤더 구성

| 헤더 | 내용 |
|---|---|
| `session.hpp` | `IspSession`과 open 파라미터. 대부분의 앱은 이것 하나만 include하면 된다 |
| `types.hpp` | Buffer, 센서 상태, 출력 Frame 등 공통 타입 |
| `isp_config.hpp` | 사용자가 바꿀 수 있는 ISP 설정(`IspConfig`) |
| `isp_config_io.hpp` | `IspConfig`를 YAML 파일로 읽고 쓰기 |
| `sensor_control.hpp` | 앱이 구현하는 센서 인터페이스 |
| `status.hpp`, `log.hpp` | 에러 코드, 로그 설정 |
| `version.hpp`, `platform.hpp`, `cuda.hpp`, `export.hpp` | 버전 정보, 플랫폼 상수, CUDA 포인터 도우미, export 매크로 |

## 2. 데이터 타입

모두 namespace `nexell::swisp`에 있다. 크기 기준은 aarch64(LP64)다: `int` 32비트, `size_t` 64비트, `float`/`double`은 IEEE 754. `enum class`는 값을 숫자로 저장하거나 주고받지 말고 이름으로 쓴다.

### 2.1 열거형

| 타입 | 값 | 의미 |
|---|---|---|
| `PixelFormat` | `Bgr8`, `Gray8` | 출력 포맷. Gray8은 밝기만 출력하며 NR·CCM·sharpening을 하지 않는다(stereo matching 입력처럼 색이 필요 없을 때) |
| `BayerPattern` | `Rggb`, `Grbg`, `Gbrg`, `Bggr` | RAW 영상 왼쪽 위 화소의 색 순서 |
| `Eyes` | `Mono` (1), `Stereo` (2) | 카메라 수 |
| `Buffer::Kind` | `None`, `Host`, `DmaBuf`, `Native` | 버퍼가 있는 메모리 종류(2.2절) |
| `AeMetering` | `Average`, `Center` | 측광 방식. Average는 전체를 같은 비중으로, Center는 가운데에 더 큰 비중을 둔다 |
| `CcmMode` | `Off`, `Sensor` | 색 보정. Sensor는 현재 화이트밸런스에 맞게 캘리브레이션된 CCM을 쓴다 |
| `ToneCurve` | `Gamma`, `Srgb` | 선형 밝기를 표시용 값으로 바꾸는 곡선 |
| `SharpenProfile` | `Off`, `Natural`, `Crisp` | Natural은 약한 unsharp mask, Crisp는 더 강한 sharpening과 local contrast |
| `LumaNrMethod` | `Bilateral`, `Nlm` | 밝기 NR 필터. Bilateral은 경계를 보존하는 가중 평균(기본), Nlm(non-local means)은 패치 유사도로 가중하며 더 느리다. 0.10.0에서 추가 |
| `StatusCode` | 3.1절 | 에러 코드 |
| `LogLevel` | `Trace` … `Off` | 로그 레벨(3.3절) |
| `Platform`, `NativeKind` | Jetson 빌드: `Platform::Jetson`, `NativeKind::CudaDevicePointer` | `platform.hpp`의 상수 `kPlatform`, `kNative`의 타입 |

### 2.2 Buffer — 영상 버퍼

입력과 출력 영상을 가리키는 구조체다. **메모리를 소유하지 않고 가리키기만 한다.** 직접 채우기보다 아래 생성 함수를 쓴다(4.5절).

| Kind | 메모리 | 쓰는 경우 | 생성 함수 |
|---|---|---|---|
| `Host` | CPU 메모리 | 파일에서 읽은 RAW, CPU에서 만든 영상. GPU로 한 번 복사된다 | `Buffer::fromHost()` |
| `DmaBuf` | Linux dma_buf | V4L2 캡처 버퍼를 복사 없이 넘길 때(실시간 카메라 권장) | `Buffer::fromDmaBuf()` |
| `Native` | GPU 메모리(Jetson: CUDA device pointer) | 이미 GPU에 있는 영상. 결과 영상(`Frame::image`)도 이 종류다 | `Buffer::fromNative()`, `cuda::buffer()` |

| 필드 | 타입 | 설명 |
|---|---|---|
| `kind` | `Kind` | 어떤 필드가 유효한지 |
| `host` / `native` | `void*` | Host·Native 버퍼의 주소 |
| `dmabuf_fd`, `dmabuf_offset` | `int`, `size_t` | dma_buf fd(호출자가 소유)와 시작 위치. offset은 현재 0만 지원 |
| `width`, `height` | `int` | 픽셀 단위 크기 |
| `pitch` | `size_t` | 한 행의 시작에서 다음 행의 시작까지 바이트 수 |

### 2.3 RAW 입력 형식과 출력 형식

| 데이터 | 형식 | 조건 |
|---|---|---|
| RAW 입력 | 샘플당 `uint16_t`(little-endian), Bayer 모자이크. 값은 MSB 정렬: 저장 값 = 샘플 × 2^(16 − bits). 예를 들어 10비트 RAW는 ×64로 저장되어 포화 값이 65472다 | bits 8~16, width·height 짝수, pitch ≥ width × 2 |
| BGR8 출력 | 화소당 3바이트(B, G, R), tone curve를 거친 표시용 값(기본 sRGB) | pitch는 세션이 정한다 |
| Gray8 출력 | 화소당 1바이트 밝기 | NR·CCM·sharpening 없음 |

### 2.4 SensorState — 프레임이 찍힐 때의 센서 상태

ISP는 프레임마다 그 프레임이 **실제로 찍힌** 센서 상태를 알아야 한다. Gain에 따라 노이즈 제거 강도와 black level이 달라지고, AWB는 센서가 이미 적용한 R/B 밸런스를 빼고 조명 색을 추정하기 때문이다.

센서에 쓴 값은 몇 프레임 뒤에야 영상에 나타난다. 그래서 "지금 드라이버에 설정된 값"이 아니라 "이 프레임에 적용돼 있던 값"을 넣어야 하며, 이 지연을 맞추는 것은 앱의 몫이다.

| 필드 | 타입 | 단위 | 기본값 | 설명 |
|---|---|---|---|---|
| `exposure_us` | `int` | µs | 0 | 노출 시간 |
| `gain` | `int` | 센서 드라이버 단위 | -1 | 총 gain. x1에 해당하는 값은 센서마다 다르며 `SensorInfo::gain_factor`로 알 수 있다. -1은 모름(x1로 처리) |
| `red_balance`, `blue_balance` | `int` | 256 = x1 | 256 | 센서가 적용 중인 R/B digital gain |

### 2.5 Open 파라미터

#### ProfileParams — 어떤 프로파일을 쓸지

보통은 모두 비워 두면 된다. 그러면 라이브러리와 함께 설치된 기본 프로파일을 쓰고, 장비별 수정 파일(overrides)이 있으면 그 위에 얹는다. 자세한 규칙은 부록 B.2.

| 필드 | 기본값 | 설명 |
|---|---|---|
| `module_profile` | `""` (설치된 기본 모듈) | **내부 빌드 전용.** 배포되는 라이브러리는 설치된 모듈만 쓰며, 비어 있지 않으면 `openRaw`·`sensorInfo`·`defaultConfig`가 `NotSupported`로 끝난다("supported by internal builds only"). 내부 빌드(YAML 프로파일)에서는 직접 만든 모듈 프로파일(`module.yaml`) 경로 |
| `usage_profile` | `""` (모듈이 지정한 것. CNS 모듈은 `usage/view_low_light.yaml`) | 용도별 설정 파일 경로(예: 밝은 곳 화면 표시용 `usage/view_high_light.yaml`). 사용자가 만든 usage 파일은 `/var/lib/nexell_swisp/usage/<이름>.yaml`에 두고 여기에 그 경로를 준다(라이브러리가 그 폴더를 찾지는 않는다). usage 파일에서는 `isp_config`만 읽고, `tuning` 섹션은 무시하며 키마다 경고한다 |
| `awb_calibration` | `""` (overrides, 없으면 모듈의 것) | 색 캘리브레이션 파일. 읽지 못하면 AWB와 CCM이 꺼진다 |
| `overrides` | `/var/lib/nexell_swisp/overrides.yaml` | 장비별 수정 파일. 파일이 없으면 그냥 넘어간다. `""`이면 쓰지 않는다. `isp_config`와 `awb_calibration`만 읽고, `tuning` 섹션은 무시하며 키마다 경고한다(0.10.0에서 isp_config로 옮긴 10개 키는 `tuning` 아래에 있어도 isp_config로 읽는다) |

상대 경로는 실행 위치 기준이다. 앱 설정 파일 기준 경로를 쓰려면 앱이 절대 경로로 바꿔서 넘긴다.

#### RawParams — 세션을 열 때의 설정

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `eyes` | `Eyes` | Stereo | 카메라 1대 또는 2대 |
| `width`, `height` | `int` | 0 (필수) | 카메라 1대의 입력 크기. 짝수 |
| `pattern` | `BayerPattern` | Gbrg | 입력 영상의 Bayer 패턴 |
| `bits` | `int` | 10 | 샘플 비트 수(8~16) |
| `output` | `PixelFormat` | Bgr8 | 출력 포맷 |
| `sensor_mode` | `int` | -1 | 센서 readout 모드 번호. 모드에 맞는 lens shading과 튜닝 값을 고르는 데 쓴다. 모르면 -1(이때 `shading_corner_field`도 0이면 lens shading 보정을 하지 않음) |
| `shading_corner_field` | `float` | 0 | 모드 번호를 모를 때 lens shading 기하를 직접 지정 [0, 1]. 0이면 `sensor_mode`를 따른다 |
| `sensors` | `SensorControl*` | nullptr | 실제 센서. 넘기면 AE/AWB가 동작한다(5장). 세션보다 오래 살아 있어야 한다 |
| `profile` | `ProfileParams` |  | 위 표 |
| `isp` | `IspConfig` |  | 시작할 ISP 설정. `defaultConfig(profile)`로 채운 뒤 필요한 것만 바꾼다 |

#### RawFrame — 프레임 하나의 입력

| 필드 | 타입 | 설명 |
|---|---|---|
| `raw[2]` | `Buffer` | 카메라별 RAW 영상. [0] = 왼쪽, [1] = 오른쪽. Mono는 [0]만 |
| `sensor[2]` | `SensorState` | 이 프레임이 찍힌 센서 상태(2.4절) |
| `frames_elapsed` | `int` | 직전 `process()` 이후 센서가 내보낸 프레임 수(이 프레임 포함, 기본 1). 앱이 프레임을 버렸다면 그만큼 크게 넣는다. AE가 자기가 쓴 값이 반영될 때까지 기다리는 데 쓴다 |
| `timestamp_ns` | `uint64_t` | 앱의 timestamp. 결과 Frame에 그대로 복사된다 |

#### SensorInfo — 센서 구동에 필요한 정보

모듈 프로파일에 적힌 센서 정보다. 직접 캡처를 구현하는 앱이 모드를 고르고 gain 단위를 변환할 때 쓴다(`sensorInfo()`, 4.1절).

| 필드 | 타입 | 설명 |
|---|---|---|
| `sensor`, `lens` | `std::string` | 센서와 렌즈 이름 |
| `modes` | `std::vector<SensorMode>` | Readout 모드 목록(번호, 크기, 지원 fps, 센서 안에서의 창 위치 `read_x`/`read_y`). 드라이버가 알려주는 크기·fps가 있으면 그쪽이 우선이다 |
| `gain_factor` | `int` | x1에 해당하는 드라이버 gain 값 |
| `analog_code_per_x`, `digital_code_per_x` | `int` | Analog·digital gain 컨트롤의 x1당 코드 값 |
| `analog_gain_max`, `digital_gain_max` | `float` | Analog·digital gain 최대 배율 |
| `isp_apply_latency_frames` | `int` | 센서에 쓴 값이 몇 프레임 뒤에 나타나는지. -1은 측정되지 않음 |

### 2.6 IspConfig — 사용자 설정

앱이 바꿀 수 있는 ISP 설정이다. 일반 카메라 스택(Android Camera2, libcamera, Argus 등)이 공통으로 제공하는 항목과, 0.10.0부터는 프로파일 `tuning`에 있던 10개 항목(NR 필터 반경·방식, shading 강도·상한, sharpen gain floor, toe)이 들어 있다. 센서 특성, 렌즈 곡선, sharpen profile의 세부 상수, AE 단계 크기는 계속 프로파일이 관리한다.

- **구조체 전체를 주고받는다.** `config()`로 읽고, 바꿀 필드만 고친 뒤 `setConfig()`로 넘긴다.
- **시작 값은 `defaultConfig()`에서 가져온다.** `IspConfig{}`의 기본값은 프로파일이 없을 때의 대비용이다.
- **범위를 벗어난 값은 거부하지 않고 범위 안으로 맞춘다**(clamp). NaN·Inf는 기본값으로 바뀐다. 무엇이 바뀌었는지는 `IspApplyResult::adjusted`로 알려준다(3.2절).
- 바뀐 설정은 다음 프레임부터 좌우 카메라에 동시에 적용된다. 0.10.0에서 추가된 항목도 같다(필터 반경·방식은 GPU 파라미터만 바뀌고 버퍼를 다시 잡지 않는다).
- **센서 모드별 상한**: 설치된 프로파일에 모드마다 감당할 수 있는 필터 반경의 상한이 정해져 있다(CNS: mode 0(4000x3000)의 `luma_nr.radius` 1). 열 때와 `setConfig()` 때 이보다 큰 값은 상한으로 낮추고 `adjusted`로 알린다. 그래서 `config()`는 실제로 적용된 값을 돌려준다. `defaultConfig()`는 센서 모드를 모르므로 프로파일 값(예: 4)을 그대로 돌려준다.
- **0.10.0은 0.9.x와 바이너리 호환이 아니다.** 필드가 늘어 `IspConfig`의 크기와 배치가 바뀌었다(aarch64 기준 `sizeof(IspConfig)` 104 → 144 바이트). 0.9.x 헤더로 빌드한 앱은 다시 빌드해야 한다. SONAME이 `libnexell_swisp.so.0.10`으로 바뀌었으므로 다시 빌드하지 않은 앱은 0.10 라이브러리를 잘못 로드하지 않고, 실행할 때 `.so.0.9`를 찾지 못해 바로 실패한다.

| 필드 | 타입 | 범위 | 기본값 | 설명 |
|---|---|---|---|---|
| `ae.enabled` | `bool` |  | true | AE 사용. 센서가 연결되지 않은 세션에서는 false로 바뀐다 |
| `ae.flicker_hz` | `int` | 0, 50, 60 | 60 | 조명의 전원 주파수. 노출 시간을 반주기 단위로 맞춰 형광등 깜빡임을 없앤다. 0은 사용 안 함 |
| `ae.exposure_max_us` | `int` | ≥ 장치 최소값 | 16667 | AE가 쓸 최대 노출 시간(µs). 짧게 하면 motion blur가 줄고, 길게 하면 어두운 곳의 노이즈가 줄어든다. 나머지 밝기는 gain으로 채운다 |
| `ae.exposure_min_us` | `int` | 0 또는 [장치 최소값, exposure_max_us] | 0 | 최소 노출 시간(µs). 0은 장치 최소값 |
| `ae.gain_max` | `float` | [1, 16] | 16 | Analog gain 상한(배율) |
| `ae.target` | `float` | (0, 0.9] | 0.18 | 목표 밝기. Black부터 포화까지를 0~1로 본 선형 값이며 0.18이 중간 회색이다 |
| `ae.ev_stops` | `float` | [−2, 2] | 0 | 노출 보정(stop 단위). +는 더 밝게, −는 더 어둡게 |
| `ae.metering` | `AeMetering` |  | Center | 측광 방식 |
| `ae.roi` (`x`, `y`, `w`, `h`) | `float` | w, h는 [0.1, 1] | 0, 0, 1, 1 | 측광 영역. 프레임 크기 대비 비율이며 좌우 카메라에 같게 적용된다 |
| `ae.speed` | `float` | [0.25, 2] | 1 | AE 수렴 속도 배율. 0.5는 약 두 배 느리게, 2는 약 두 배 빠르게(대신 overshoot가 커짐) |
| `awb.enabled` | `bool` |  | true | AWB 사용. 끄면 마지막 밸런스와 CCM이 유지된다. 센서나 색 캘리브레이션이 없으면 false로 바뀐다 |
| `ccm.mode` | `CcmMode` |  | Sensor | 색 보정 사용 여부 |
| `tone.curve` | `ToneCurve` |  | Srgb | Tone curve 종류 |
| `tone.gamma` | `float` | (0, 4] | 2.2 | Gamma 값(Gamma 곡선일 때만). 1이면 선형 출력 |
| `tone.contrast` | `float` | [0, 1] | 0 | 중간 톤을 가파르게, 양 끝을 완만하게 하는 S-curve 강도 |
| `tone.lift` | `float` | [0, 0.12] | 0 | Black과 white는 그대로 두고 중간 톤만 밝게 |
| `tone.toe_sigmas` | `float` | [0, 1] | 0.17 | 어두운 쪽 toe. 현재 gain의 read noise sigma 단위로, black 근처의 노이즈 점을 검게 누르는 정도. 0은 끔. *0.10.0, 이전 `tuning.tone.toe_sigmas`* |
| `shading.strength` | `float` | [0, 4] | 1 | 렌즈 shading 보정을 얼마나 적용할지. 0은 보정 안 함, 1은 측정한 렌즈 곡선 그대로, 1보다 크면 과보정. *0.10.0, 이전 `tuning.shading`* |
| `shading.gain_limit` | `float` | [1, 4.6] | 4.6 | 보정 gain의 상한. 1이면 보정이 꺼진다. CNS 모듈의 모서리는 4.53배가 필요하므로 4.6은 실제로 걸리지 않는다 |
| `shading.high_gain_limit` | `float` | [1, gain_limit] | 4.6 | 센서 gain이 최대일 때의 보정 상한. `high_gain_from_x`부터 log gain에 비례해 `gain_limit`에서 이 값까지 낮아진다(어두울 때 모서리 노이즈 증폭을 줄임). gain_limit과 같으면 낮추지 않는다 |
| `shading.high_gain_from_x` | `float` | [1, 16] | 4 | 보정 상한을 낮추기 시작하는 센서 gain(배율) |
| `chroma_nr.enabled`, `.strength` | `bool`, `float` | [0, 3] | true, 1.5 | 색 노이즈 제거. 강도는 현재 gain에서 추정한 노이즈의 배수 |
| `chroma_nr.radius` | `int` | [1, 4] | 3 | 색 NR 필터 반경(1/4 해상도 셀 단위). 센서 모드의 상한이 있으면 그 이하. *0.10.0, 이전 `tuning.chroma_nr`* |
| `chroma_nr.coarse_radius` | `int` | [0, 4] | 2 | 거친 단계의 반경(16화소 셀 단위). 0은 그 단계를 끔 |
| `luma_nr.enabled`, `.strength` | `bool`, `float` | [0, 3] | true, 1.0 | 밝기 노이즈 제거. 강하게 하면 미세한 디테일도 함께 줄어든다 |
| `luma_nr.method` | `LumaNrMethod` |  | Bilateral | 밝기 NR 필터 방식. *0.10.0, 이전 `tuning.luma_nr`* |
| `luma_nr.radius` | `int` | [1, 4] | 2 | 밝기 NR 필터 반경(화소). 센서 모드의 상한이 있으면 그 이하(CNS mode 0은 1). 설치된 usage 프로파일 2종은 4 |
| `sharpen.profile` | `SharpenProfile` |  | Off | Sharpening. Stereo matching이 같은 출력을 쓰므로 depth를 계산할 때는 끈다 |
| `sharpen.strength` | `float` | [0, 2] | 1 | Sharpening 강도 배율 |
| `sharpen.gain_floor` | `float` | [0.01, 1] | 0.5 | 센서 gain x16에서 남는 sharpening 강도의 비율. x2부터 log gain에 비례해 줄어든다(local contrast는 그 절반만큼). 1이면 줄이지 않는다. *0.10.0, 이전 `tuning.sharpen.gain_floor`* |
| `want_raw` | `bool` |  | false | 세션은 사용하지 않는다. libcndcam depth camera API에서 RAW 영상을 함께 받을 때 쓰는 스위치다 |

NR과 sharpening, CCM은 Gray8 출력에서는 효과가 없다.

### 2.7 Frame — 처리 결과

`process()`가 채워 주는 결과다. [0]은 왼쪽, [1]은 오른쪽 카메라다.

| 필드 | 타입 | 설명 |
|---|---|---|
| `image[2]` | `Buffer` (Native) | 결과 영상(GPU 메모리). 다음 GPU 단계에 복사 없이 넘길 수 있다. **다음 `process()` 호출 전까지만 유효** |
| `host_image[2]` | `Buffer` (Host) | 같은 영상의 CPU 메모리 사본. `setHostOutput(true)`일 때만 채워진다. `holder`를 들고 있는 동안 유효 |
| `holder` | `std::shared_ptr<const void>` | 복사해 두면 `host_image`가 그동안 유지된다 |
| `stats[2]` | `std::vector<ZoneStats>` | 16 × 12 구역의 밝기 통계. AE/AWB가 동작할 때만 |
| `sensor[2]`, `sensor_gain_factor` |  | 입력으로 준 센서 상태와 x1당 gain 값(0 = 모름) |
| `ae` | `AeResult` | AE 상태(아래 표) |
| `awb` | `AwbResult` | AWB 상태(아래 표) |
| `timing[2]` | `EyeTiming` | ISP 단계 시각(steady_clock ns): `uploaded_ns`, `processed_ns`, `downloaded_ns`. 캡처 관련 필드는 앱이 채우는 용도이며 세션은 0으로 둔다 |
| `sequence` | `uint64_t` | 세션이 내보낸 프레임 번호 |
| `timestamp_ns` | `uint64_t` | 입력 `RawFrame::timestamp_ns` 그대로 |
| `ae_written_ns` | `uint64_t` | AE가 마지막으로 센서에 값을 쓴 시각(steady_clock ns). 0은 아직 없음 |
| `config_id` | `uint32_t` | 이 프레임에 적용된 설정. `setConfig()`가 돌려준 `config_id`와 비교해 새 설정이 언제부터 적용됐는지 알 수 있다. 0은 open 때의 설정 |

#### AeResult

| 필드 | 설명 |
|---|---|
| `active` | AE가 동작 중(센서가 연결되어 있고 `ae.enabled`) |
| `state` | 0 init, 1 search, 2 track, 3 lock(목표 밝기에 수렴). 결과는 프레임보다 한 사이클 늦게 반영된다 |
| `metered`, `committed` | 이번 사이클에 측광했는지, 센서에 새 노출 값을 썼는지 |
| `at_limit` | 노출·gain이 설정 범위 끝에 닿아 더 밝게(어둡게) 할 수 없음 |
| `exposure_us`, `gain`, `gain_x` | 센서에 쓴 노출(µs), gain(드라이버 단위), gain 배율 |
| `exposure_min_us`, `exposure_max_us`, `gain_max_x` | AE가 실제로 쓰는 범위(설정과 장치 한계를 합친 값) |
| `scene_log2`, `target_log2`, `error_stops` | 측정 밝기와 목표 밝기(log2), 그 차이(stop) |
| `worst_saturation` | 가장 많이 포화된 구역의 포화 비율 |
| `write_failures`, `frames_dropped` | 센서가 거부한 쓰기 횟수(다시 시도함), 측광 사이에 버려진 프레임 수 |

#### AwbResult

| 필드 | 설명 |
|---|---|
| `active`, `metered`, `write` | AWB 동작 중, 이번 사이클에 측광함, 센서에 새 밸런스를 씀 |
| `cct` | 추정한 색온도(K) |
| `red[2]`, `blue[2]` | 센서에 적용된 R/B 밸런스(256 = x1) |
| `ccm[9]` | 그 밸런스에 맞는 3×3 CCM(행 우선). 그 밸런스로 찍힌 첫 프레임부터 적용된다 |

#### ZoneStats, MemoryItem

| 타입 | 필드 | 설명 |
|---|---|---|
| `ZoneStats` | `logsum_r/g/b`, `cells`, `sat_r/gr/gb/b` | 한 구역의 black을 뺀 선형 밝기 log2 합과 포화 샘플 수. 평균은 `logsum / cells`(G는 `/ (2 × cells)`) |
| `MemoryItem` | `name`, `bytes`, `count`, `host` | 세션이 잡은 버퍼 하나의 이름, 합계 크기, 개수, CPU 메모리 여부 |

### 2.8 매크로와 상수

| 이름 | 헤더 | 설명 |
|---|---|---|
| `NEXELL_SWISP_VERSION_MAJOR/MINOR/PATCH/STRING` | `version.hpp` | 컴파일할 때의 헤더 버전(0, 10, 0, `"0.10.0"`) |
| `NEXELL_SWISP_PLATFORM_JETSON` | `platform.hpp` | Jetson 빌드에서 1. `#if`로 플랫폼별 코드를 나눌 때 |
| `NEXELL_SWISP_NATIVE_CUDA` | `platform.hpp` | `Buffer::Kind::Native`가 CUDA device pointer이면 1 |
| `kPlatform`, `kNative` | `platform.hpp` | 위와 같은 정보의 `constexpr` 상수 |
| `NEXELL_SWISP_API`, `NEXELL_SWISP_HIDDEN` | `export.hpp` | 라이브러리 내부용 심볼 공개 표시. 앱에서는 쓸 일이 없다 |

## 3. 에러와 로그

### 3.1 Status — 에러 코드

실패할 수 있는 함수는 `Status`를 돌려준다. `Status`에는 에러 코드(`StatusCode`)와 원인을 설명하는 메시지가 들어 있다. 스테레오 세션에서는 메시지 앞에 어느 카메라인지(`left:`/`right:`)가 붙고, GPU나 드라이버가 알려준 원인이 함께 들어간다.

```cpp
bool ok() const;                 // 성공 여부. if (status) 처럼 bool로도 쓸 수 있다
StatusCode code() const;
const std::string& message() const;
std::string toString() const;    // 예: "InvalidParam: right: input is 1280x720, the session 1920x1080"
```

| StatusCode | 값 | 의미 |
|---|---|---|
| `Ok` | 0 | 성공 |
| `InvalidParam` | 1 | 세션이 받을 수 없는 크기·비트 수·버퍼 |
| `BackendError` | 6 | GPU나 드라이버가 작업을 거부함(메모리 부족, dma_buf import 실패 등) |
| `NotSupported` | 7 | 이 플랫폼이나 빌드에서 지원하지 않는 기능 |
| `IoError` | 9 | 프로파일이나 캘리브레이션 파일을 읽지 못함 |

그 밖의 값: DeviceNotFound (2), DeviceBusy (3), PermissionDenied (4), Timeout (5), Disconnected (8), CalibError (10), InternalError (11). 값은 libcndcam의 `cndcam::StatusCode`와 같아서 cast로 바로 바꿀 수 있다

#### 함수별 실패 원인

| 함수 | 실패하면 | 코드와 원인 |
|---|---|---|
| `openRaw` | `nullptr`를 돌려주고, `status`에 원인 | **InvalidParam**: width·height가 0 이하이거나 홀수, bits가 8~16 밖<br>**IoError**: 설치된 프로파일(`cns/module.bin`)이 없거나 바뀌었음(무결성 검사 실패, 로그에 "profile bundle: ...: integrity check failed"가 Error로 남음), usage·overrides 파일이 있는데 형식이 틀림<br>**NotSupported**: GPU ISP가 없는 플랫폼, 배포 라이브러리에 `module_profile`을 지정함<br>**BackendError**: GPU 자원 부족 등으로 ISP를 열 수 없음 |
| `process` | `Status`로 원인. `out`은 일부만 채워졌을 수 있으니 쓰지 않는다 | **InvalidParam**: 입력 버퍼가 비었거나 크기가 세션과 다름<br>**NotSupported**: dma_buf offset이 0이 아님<br>**BackendError**: dma_buf import, GPU 처리, CPU로의 복사 중 실패 |
| `sensorInfo` | `Status`로 원인 | **IoError**: 프로파일을 읽을 수 없음(무결성 검사 실패 포함)<br>**NotSupported**: 배포 라이브러리에 `module_profile`을 지정함 |
| `defaultConfig` | 읽은 파일까지만 반영한 설정을 돌려줌 | **IoError**(`*status`): 프로파일 파일 중 일부를 읽지 못함<br>**NotSupported**(`*status`): 배포 라이브러리에 `module_profile`을 지정함(내장 기본값을 돌려줌) |
| `setConfig` | `accepted = false` | 세션이 이미 닫힘 |

설정 값이 범위를 벗어나거나 색 캘리브레이션 파일이 없는 경우는 실패로 처리하지 않는다. 값은 범위 안으로 맞추고, 캘리브레이션이 없으면 AWB·CCM만 끈 채 세션을 연다. 두 경우 모두 Warn 로그를 남긴다.

#### AE/AWB의 센서 쓰기 실패

AE/AWB는 세션의 자체 thread에서 센서 값을 쓰기 때문에, 쓰기에 실패해도 앱의 함수 호출이 실패하지 않는다. 대신 다시 시도하고, 결과 필드와 로그로 알려준다.

| 상황 | 동작 |
|---|---|
| 센서가 노출·gain 쓰기를 거부 | 바로 몇 번 다시 시도하고, 안 되면 다음 프레임에 다시 시도한다. `ae.write_failures`가 늘어난다 |
| 센서가 밸런스 쓰기를 거부 | 받아들여질 때까지 매 프레임 다시 시도하며 Warn 로그를 남긴다 |
| 센서의 범위나 현재 값을 읽을 수 없음 | `IspConfig`의 범위만으로 AE를 시작한다 |

### 3.2 IspApplyResult — 설정이 어떻게 적용됐는지

`setConfig()`는 값을 거부하지 않고 받아들일 수 있는 값으로 고쳐서 적용한다. 무엇을 고쳤는지 확인하려면 `adjusted`를 본다.

| 필드 | 설명 |
|---|---|
| `accepted` | 세션이 열려 있으면 true |
| `config_id` | 이 설정이 적용된 프레임의 `Frame::config_id`에 찍히는 번호 |
| `adjusted` | 고친 필드 목록(`IspAdjustment{field, reason}`). 그대로 받아들였으면 비어 있다 |

| 고친 이유 | 예 (field: reason) |
|---|---|
| 범위 밖 | `luma_nr.strength`: "5 is outside [0, 3]; set to 3" |
| NaN·Inf | `tone.gamma`: "not a number; set to 2.2" |
| 허용되지 않는 값 | `ae.flicker_hz`: "45 is not 0, 50 or 60; set to 0" |
| 다른 필드와 맞지 않음 | `ae.exposure_min_us`: "... is above exposure_max_us; set to ..." |
| 이 세션에서 쓸 수 없음 | `ae.enabled`: 센서가 없는 세션에서 false로 바뀜 |
| 센서 모드의 상한 | `luma_nr.radius`: "4 is above what sensor mode 0 affords (1); set to 1" |
| 출력 포맷에서 효과 없음 | `chroma_nr.enabled`: "no effect on GRAY8 output" |

### 3.3 로그

세션이 어떤 프로파일로 열렸는지, 꺼진 처리 단계, AE/AWB의 재시도, 실패 원인 등 라이브러리의 모든 메시지는 로그로 나온다. 콜백을 등록하지 않으면 Info 이하는 stdout, Warn 이상은 stderr에 `[tag] message` 형식으로 출력된다. 문제가 생기면 먼저 open 시점의 로그를 확인하는 것이 좋다. 실제로 읽은 프로파일 파일이 모두 나온다.

| Tag | 내용 |
|---|---|
| `IspSession` | Open 내용, 읽은 프로파일과 캘리브레이션, 설정 조정 |
| `IspEngine` | 노이즈 모델, NR·sharpening 상태 |
| `TegraSwIsp` | GPU·EGL 오류 |
| `AE`, `AWB` | AE/AWB 시작과 상태, 센서 쓰기 재시도 |

로그 레벨 값은 libcndcam의 `cndcam::LogLevel`과 같다. libcndcam depth camera API를 쓰는 앱은 SW ISP 로그가 자동으로 libcndcam 로그로 연결되므로, `cndcam::setLogLevel()`/`setLogCallback()`만 설정하면 된다.

## 4. API 함수

`IspSession`의 함수는 `session.hpp`에 있다. 한 세션의 `process()`는 한 thread(이하 "처리 thread")에서만 호출한다. 표의 "Thread-safe"는 처리 thread가 `process()`를 실행하는 동안 다른 thread에서 호출해도 된다는 뜻이다. 모든 함수는 Linux 사용자 공간에서만 호출하며, signal handler에서는 호출하지 않는다.

### 4.1 세션 준비

#### defaultConfig

```cpp
static IspConfig IspSession::defaultConfig(const ProfileParams& profile = ProfileParams{},
                                           Status* status = nullptr);
```

| 목적 | 카메라 모듈에 맞게 튜닝된 제품 기본 설정을 가져온다. `RawParams::isp`의 시작 값으로 쓴다. 세션을 열지 않는다 |
|---|---|
| 파라미터 | `profile`: 쓸 프로파일(보통 기본값). `status`: 결과를 받을 곳(생략 가능) |
| 반환값 | `IspConfig`. 항상 유효한 값이다 |
| 에러 | 프로파일 파일 일부를 읽지 못하면 읽은 것까지만 반영하고 `*status` = IoError. 배포 라이브러리에 `module_profile`을 주면 내장 기본값과 NotSupported |
| 스레드 | Reentrant |

#### sensorInfo

```cpp
static Status IspSession::sensorInfo(const ProfileParams& profile, SensorInfo& out);
```

| 목적 | 모듈 프로파일의 센서 정보(모드 목록, gain 단위, 반영 지연)를 가져온다. 직접 캡처를 구현할 때 센서 모드를 고르고 SensorControl을 구현하는 데 쓴다 |
|---|---|
| 반환값 | Ok면 `out`이 채워진다. 프로파일을 못 읽으면 IoError, 배포 라이브러리에 `module_profile`을 주면 NotSupported |
| 스레드 | Reentrant |

#### installedModuleProfile · usageProfilePath

```cpp
static std::string IspSession::installedModuleProfile();
static std::string IspSession::usageProfilePath(const ProfileParams& profile = ProfileParams{});
```

| 목적 | 실제로 어떤 프로파일 파일이 쓰이는지 확인한다. `installedModuleProfile()`은 `module_profile`을 비웠을 때 쓰는 기본 모듈 파일, `usageProfilePath()`는 적용될 usage 프로파일의 경로를 돌려준다 |
|---|---|
| 반환값 | 경로. 해당 파일이 없으면 빈 문자열. `installedModuleProfile()`은 배포 라이브러리에서 `/usr/share/nexell_swisp/profiles/cns/module.bin`(설치된 프로파일 묶음, B.2), 내부 빌드에서 `.../cns/module.yaml`을 돌려준다. 어느 쪽이든 `cns/` 아래이므로, 설치된 usage 프로파일은 그 폴더의 `../usage/`다. `usageProfilePath()`의 기본값은 `/usr/share/nexell_swisp/profiles/usage/view_low_light.yaml` |
| 스레드 | Reentrant |

#### openRaw

```cpp
static std::unique_ptr<IspSession> IspSession::openRaw(const RawParams& params, Status& status);
```

| 목적 | ISP 세션을 연다. 프로파일을 읽고 GPU 자원을 준비하며, `params.sensors`가 있으면 AE/AWB를 시작한다 |
|---|---|
| 파라미터 | `params`: 2.5절(`width`, `height` 필수). `status`: 결과 |
| 반환값 | 성공하면 세션, 실패하면 `nullptr`와 `status`에 원인(3.1절) |
| 조건 | 센서를 넘긴다면 센서가 이미 스트리밍 중이어야 하고, SensorControl 객체가 세션보다 오래 살아 있어야 한다 |
| 시간 | 프로세스의 첫 세션은 CUDA 초기화 때문에 약 70 ms, 그 뒤로는 4~10 ms |
| 자원 | GPU 메모리 Stereo 1080p 약 62~71 MiB(부록 A.2). 센서가 있으면 AE/AWB thread 1개 |
| 스레드 | Reentrant |

### 4.2 프레임 처리

#### process

```cpp
Status IspSession::process(const RawFrame& in, Frame& out);
```

| 목적 | RAW 프레임 하나(스테레오면 좌우 한 쌍)를 처리해 결과 영상을 받는다. 호출이 끝나면 결과가 준비되어 있다(동기 호출). 센서가 연결된 세션에서는 이 프레임의 통계가 AE/AWB에 전달되고, 그 상태가 `out.ae`, `out.awb`에 담긴다 |
|---|---|
| 파라미터 | `in`: 카메라별 RAW 버퍼와 그 프레임의 센서 상태(2.5절). `out`: 결과(2.7절) |
| 반환값 | Ok면 `out` 사용 가능. 아니면 원인(3.1절) |
| 버퍼 수명 | 입력 버퍼는 호출이 끝날 때까지만 유효하면 된다(돌아온 뒤 재사용·반환 가능). 결과 `image[]`는 다음 `process()` 전까지, `host_image[]`는 `holder`를 들고 있는 동안 유효 |
| 시간 | Stereo 1080p: dma_buf·GPU 입력 약 4.2 ms, CPU 입력·출력 약 6.4 ms(부록 A.1) |
| 스레드 | 처리 thread에서만 |

#### wait

```cpp
bool IspSession::wait(const Frame& frame);
```

| 목적 | 프레임의 GPU 작업이 끝날 때까지 기다린다. 현재 `process()`는 완료된 프레임만 돌려주므로 바로 true를 돌려준다. 향후 비동기 처리를 위한 자리다 |
|---|---|
| 스레드 | Thread-safe |

### 4.3 설정 변경

#### config · setConfig

```cpp
IspConfig IspSession::config() const;
IspApplyResult IspSession::setConfig(const IspConfig& config);
```

| 목적 | 동작 중에 ISP 설정을 읽고 바꾼다. `config()`로 현재 설정을 읽고, 바꿀 필드만 고쳐 `setConfig()`로 넘긴다. 다음 프레임부터 좌우 카메라에 동시에 적용된다. AE 범위를 바꾸면 AE가 새 범위로 다시 수렴한다 |
|---|---|
| 반환값 | `config()`: 현재 설정(아직 적용 전인 새 설정이 있으면 그것). `setConfig()`: 적용 결과(3.2절) |
| 시간 | 바로 돌아온다. 호출 뒤 첫 프레임부터 적용 |
| 스레드 | Thread-safe |

#### setHostOutput · hostOutput

```cpp
void IspSession::setHostOutput(bool on);
bool IspSession::hostOutput() const;
```

| 목적 | 결과 영상을 CPU 메모리로도 받을지 정한다. CPU에서 영상을 쓰거나 저장할 때 켠다. 결과를 GPU에서만 쓴다면 꺼 두어야 복사 비용이 들지 않는다. 기본값은 off |
|---|---|
| 비용 | 카메라당 프레임마다 1080p BGR8 기준 약 6.2 MB 복사(메모리는 pool에서 재사용), 처리 시간 약 0.4 ms 증가 |
| 스레드 | Thread-safe. 다음 `process()`부터 적용 |

### 4.4 세션 정보와 종료

#### eyes · width · height · output · sensorMode · isOpen

```cpp
Eyes IspSession::eyes() const;
int IspSession::width() const;      // 카메라 1대의 영상 폭
int IspSession::height() const;
PixelFormat IspSession::output() const;
int IspSession::sensorMode() const; // open 때 준 sensor_mode
bool IspSession::isOpen() const;
```

세션을 열 때 정한 값을 돌려준다. 모두 Thread-safe다. `isOpen()`은 `close()` 후 false가 된다.

#### memoryUsage

```cpp
std::vector<MemoryItem> IspSession::memoryUsage() const;
```

| 목적 | 세션이 잡은 메모리를 항목별로 확인한다(출력 버퍼, NR 버퍼, 통계 등). 메모리 사용량을 점검할 때 쓴다. 캡처 버퍼는 앱의 것이라 포함되지 않는다 |
|---|---|
| 스레드 | 처리 thread에서 호출 권장. open·close와 동시에 호출하지 않는다 |

#### close · ~IspSession

```cpp
void IspSession::close();
IspSession::~IspSession();          // close()를 호출한다
```

| 목적 | AE/AWB를 멈추고 GPU 자원을 반환한다. 센서 설정은 그대로 둔다(마지막 노출·gain이 남는다). 여러 번 호출해도 안전하다. 세션은 `unique_ptr`이므로 범위를 벗어나면 자동으로 닫힌다 |
|---|---|
| 조건 | `process()`가 실행 중이 아닐 때. 닫은 뒤에는 이미 받은 `Frame::image[]`를 쓰지 않는다(`holder`로 잡은 `host_image`는 계속 유효). SensorControl 객체는 `close()`가 끝난 뒤에 정리한다 |
| 시간 | 2~6 ms. AE/AWB가 동작 중이었다면 최대 100 ms 더 걸릴 수 있다 |
| 스레드 | 처리 thread에서(또는 처리가 끝난 뒤) |

### 4.5 Buffer 생성

```cpp
static Buffer Buffer::fromHost(const void* data, int width, int height, size_t pitch);
static Buffer Buffer::fromDmaBuf(int fd, int width, int height, size_t pitch, size_t offset = 0);
static Buffer Buffer::fromNative(const void* handle, int width, int height, size_t pitch);
// Jetson 빌드 (cuda.hpp)
Buffer nexell::swisp::cuda::buffer(const void* device_ptr, int width, int height, size_t pitch);
void*  nexell::swisp::cuda::pointer(const Buffer& b);   // Native가 아니면 nullptr
```

메모리 종류에 맞는 `Buffer`를 만든다(2.2절). 메모리를 복사하거나 소유하지 않는다. `cuda::pointer()`는 결과 영상(`Frame::image`)의 CUDA 포인터를 꺼내 다음 CUDA 처리에 넘길 때 쓴다. 모두 inline이며 어느 thread에서나 호출할 수 있다. `fromDmaBuf()`의 offset은 현재 0만 지원한다.

### 4.6 설정 파일 읽기·쓰기

```cpp
bool nexell::swisp::readIspConfig(const std::string& path, IspConfig& config, std::string& error);
bool nexell::swisp::writeIspConfig(const std::string& path, const IspConfig& config, std::string& error);
```

| 목적 | ISP 설정을 코드 대신 파일로 관리할 때 쓴다(`isp_config_io.hpp`). `writeIspConfig()`는 모든 필드를 쓰고, `readIspConfig()`는 파일에 있는 필드만 `config`에 덮어쓴다. 그래서 파일에는 바꿀 항목만 적으면 된다 |
|---|---|
| 형식 | YAML(확장자가 `.json`이면 JSON). 최상위 키 `isp_config` 아래에 구조체 필드 이름 그대로 쓴다. bool은 on/off, true/false, yes/no, 1/0 |
| 에러 | false를 돌려주고 `error`에 파일과 키를 알려준다. 이때 `config`는 바뀌지 않는다. 파일이 없거나, 형식이 틀리거나, 모르는 키(오타 방지를 위해 무시하지 않음)나 타입이 맞지 않는 값이 있을 때. 범위 검사는 하지 않는다(`setConfig()`가 함) |
| 스레드 | Reentrant |

```yaml
%YAML:1.0
isp_config:
  ae: { flicker_hz: 50, ev_stops: 0.5 }
  sharpen: { profile: natural }
```

### 4.7 버전 확인

```cpp
const char* nexell::swisp::libraryVersion();     // "0.10.0"
const char* nexell::swisp::libraryCommit();      // 빌드한 소스 커밋
const char* nexell::swisp::libraryCommitDate();
const char* nexell::swisp::libraryBuildType();   // "Release"
```

| 목적 | 실제로 로드된 라이브러리의 버전을 확인한다. 헤더의 `NEXELL_SWISP_VERSION_STRING`은 컴파일할 때의 버전이므로, 패키지를 업데이트한 뒤 어느 버전이 동작 중인지는 이 함수로 확인한다. 로그나 앱의 About 화면에 표시하면 문의 대응에 도움이 된다 |
|---|---|
| 호환 | 1.0 전까지는 같은 minor끼리만 호환된다(0.10.x, SONAME `libnexell_swisp.so.0.10`). 같은 minor 안의 업데이트는 앱을 다시 빌드하지 않고 패키지만 바꾸면 된다. **0.10.0은 0.9.x와 호환되지 않는다**(`IspConfig`의 배치가 바뀜). 0.9.x로 빌드한 앱은 `find_package(nexell_swisp 0.10)`로 다시 빌드해야 한다 |
| 스레드 | Thread-safe |

### 4.8 로그 설정

```cpp
using LogCallback = std::function<void(LogLevel level, const char* tag, const char* message)>;
void nexell::swisp::setLogCallback(LogCallback callback);
void nexell::swisp::setLogLevel(LogLevel level);   // 기본 Info
LogLevel nexell::swisp::logLevel();
```

| 목적 | 라이브러리 로그를 앱의 로그 시스템으로 보내거나, 출력할 레벨을 정한다. 빈 콜백을 넘기면 기본 출력(stdout/stderr)으로 돌아간다. 레벨보다 낮은 메시지는 만들지 않으므로 비용이 들지 않는다 |
|---|---|
| 참고 | 프로세스 전체에 적용되는 설정이다. `message` 끝에는 줄바꿈이 없다 |
| 스레드 | Thread-safe. 언제든 호출할 수 있다 |

## 5. 센서 연결 (SensorControl)

AE/AWB가 센서를 직접 조절하려면 센서 값을 읽고 쓰는 창구가 필요하다. 라이브러리는 V4L2나 센서 드라이버를 직접 다루지 않으므로, 앱이 `SensorControl`(`sensor_control.hpp`)을 구현해 `RawParams::sensors`로 넘긴다. 센서마다 다른 드라이버 차이는 이 구현 안에서 처리한다.

- **단위**: 노출은 µs, gain은 센서 드라이버 단위(`SensorInfo::gain_factor`가 x1), 밸런스는 256 = x1. `sensor` 0은 왼쪽, 1은 오른쪽.
- **Thread**: 세션의 AE/AWB thread에서 호출된다. 앱의 캡처나 `process()`와 동시에 불릴 수 있으므로 thread-safe하게 구현한다.
- **반환값**: 쓰기 함수는 센서에 적용했으면 true, 센서가 거부했으면 false(세션이 다시 시도한다). 읽기 함수는 값을 알 수 없으면 false.
- **반영 지연**: 쓴 값이 실제로 적용된 프레임부터 그 값을 `RawFrame::sensor`에 넣는 것은 앱의 몫이다.

| 함수 | 목적 | false를 돌려주면 |
|---|---|---|
| `bool exposureRange(int sensor, int& min_us, int& max_us)`<br>`bool gainRange(int sensor, int& min, int& max)` | 현재 모드에서 드라이버가 허용하는 노출·gain 범위. AE가 장치 한계를 넘지 않게 한다 | `IspConfig` 범위만 쓴다 |
| `bool exposure(int sensor, int& us)`<br>`bool gain(int sensor, int& value)`<br>`bool balance(int sensor, int& red, int& blue)` | 지금 센서 값. AE/AWB가 현재 상태에서 출발하도록 시작할 때 읽는다 | 범위 중간·x1·256에서 시작 |
| `bool setExposure(int sensor, int us)`<br>`bool setGain(int sensor, int value)` | AE가 정한 노출·gain을 센서에 쓴다 | 다시 시도 |
| `bool setBalance(int sensor, int red, int blue)` | AWB가 정한 R/B 밸런스를 센서에 쓴다. 그 밸런스에 맞는 CCM은 세션이 해당 프레임부터 적용한다 | 다시 시도 |
| `void prepareGainWrites(int sensor)` | AE가 처음 gain을 쓰기 전에 한 번 불린다. 드라이버가 총 gain 컨트롤을 쓰기 전에 설정이 필요하면 여기서 한다. 기본 구현은 아무것도 하지 않는다 | — |

## 6. 사용 예제

### 6.1 녹화된 RAW 처리 (센서 없음)

파일에서 읽은 1080p 스테레오 RAW를 처리한다. 센서가 없으므로 AE/AWB는 동작하지 않고, 녹화 당시의 센서 상태에 맞춰 처리한다.

```cpp
#include <nexell/swisp/session.hpp>
namespace sw = nexell::swisp;

sw::RawParams p;
p.width = 1920; p.height = 1080;
p.pattern = sw::BayerPattern::Grbg;
p.sensor_mode = 3;
p.isp = sw::IspSession::defaultConfig(p.profile);

sw::Status status;
auto isp = sw::IspSession::openRaw(p, status);
if (!isp) { std::fprintf(stderr, "%s\n", status.toString().c_str()); return; }

sw::RawFrame in;
in.raw[0] = sw::Buffer::fromHost(left16,  1920, 1080, 1920 * 2);   // uint16, MSB 정렬
in.raw[1] = sw::Buffer::fromHost(right16, 1920, 1080, 1920 * 2);
for (auto& s : in.sensor) {             // 녹화할 때의 센서 상태
    s.exposure_us = 16667; s.gain = rec_gain;
    s.red_balance = rec_red; s.blue_balance = rec_blue;
}

isp->setHostOutput(true);               // CPU에서 저장할 것이므로
sw::Frame out;
if (sw::Status s = isp->process(in, out); s.ok()) {
    // out.host_image[0], [1]: BGR8 영상
} else {
    std::fprintf(stderr, "%s\n", s.toString().c_str());
}
```

### 6.2 실시간 카메라 (AE/AWB 사용)

직접 캡처를 구현하는 경우다. 센서 창구를 구현해 넘기면 AE/AWB가 동작한다. 캡처 버퍼는 dma_buf로 복사 없이 넘긴다.

```cpp
struct MySensors : sw::SensorControl {   // AE/AWB thread에서 불리므로 thread-safe하게
    bool exposureRange(int s, int& lo, int& hi) override { /* VIDIOC_QUERYCTRL 등 */ }
    bool gainRange(int s, int& lo, int& hi) override     { /* ... */ }
    bool exposure(int s, int& us) override               { /* VIDIOC_G_CTRL 등 */ }
    bool gain(int s, int& v) override                    { /* ... */ }
    bool balance(int s, int& r, int& b) override         { /* ... */ }
    bool setExposure(int s, int us) override             { /* VIDIOC_S_CTRL, 적용될 프레임 기록 */ }
    bool setGain(int s, int v) override                  { /* ... */ }
    bool setBalance(int s, int r, int b) override        { /* ... */ }
} sensors;

sw::SensorInfo info;
sw::IspSession::sensorInfo(p.profile, info);   // 모드 목록, gain 단위, 반영 지연
/* 센서 스트리밍 시작 */
p.sensors = &sensors;                          // AE/AWB 사용
auto isp = sw::IspSession::openRaw(p, status);

while (capturing) {
    in.raw[0] = sw::Buffer::fromDmaBuf(left_fd,  1920, 1080, pitch);   // zero-copy
    in.raw[1] = sw::Buffer::fromDmaBuf(right_fd, 1920, 1080, pitch);
    in.sensor[0] = /* 이 프레임이 찍힌 센서 상태 */;
    in.sensor[1] = /* ... */;
    in.frames_elapsed = 1 + dropped;            // 버린 프레임이 있으면 더한다
    if (!isp->process(in, out)) break;
    /* out.image[]를 다음 GPU 처리에 사용. out.ae.state == 3 이면 노출 수렴 */
    /* 처리가 끝났으므로 캡처 버퍼를 드라이버에 돌려준다 */
}
isp.reset();                                    // 세션을 먼저 닫고
/* 그다음 센서 스트리밍 정지, sensors 정리 */
```

### 6.3 동작 중 설정 바꾸기

```cpp
sw::IspConfig c = isp->config();
c.ae.flicker_hz = 50;
c.sharpen.profile = sw::SharpenProfile::Natural;
sw::IspApplyResult r = isp->setConfig(c);       // 다른 thread에서 호출해도 된다
for (const auto& a : r.adjusted)
    std::printf("%s: %s\n", a.field.c_str(), a.reason.c_str());
// out.config_id == r.config_id 인 프레임부터 새 설정이 적용된 영상
```

### 6.4 호출 순서 요약

| 단계 | 주의할 점 |
|---|---|
| 1. `defaultConfig()`, `RawParams` 준비 | 프로파일이 설치되어 있어야 한다 |
| 2. (실시간) 센서 스트리밍 시작 → `openRaw()` | SensorControl은 세션보다 오래 살아 있어야 한다 |
| 3. 프레임마다 `process()` | 한 thread에서만. 입력 크기 = 세션 크기. 결과 `image[]`는 다음 호출 전까지만 유효하므로, 더 오래 쓰려면 복사한다 |
| 4. 필요할 때 `setConfig()` | 아무 thread에서나 |
| 5. 처리 루프 정지 → `close()` → 센서 정리 | `process()`가 실행 중일 때 닫지 않는다 |

## 부록 A. 성능과 자원

측정 환경: Jetson Orin, 전원 모드 MAXN_SUPER(GPU clock 고정 안 함), 1920×1080, BGR8 출력, 기본 설정(AE·AWB·NR on, sharpening off). 300회 측정.

### A.1 처리 시간

1920×1080 스테레오 한 쌍의 처리는 4~7 ms로, 30 fps 프레임 주기(33.3 ms) 안에 충분히 끝난다.

| 동작 | 조건 | p50 (ms) | p99 (ms) |
|---|---|---|---|
| `process` | Stereo, dma_buf·GPU 입력 | 4.17 | 4.27 |
| `process` | Stereo, CPU 입력 + CPU 출력 | 6.39 | 6.57 |
| `process` | Mono, CPU 입력 | 3.21 | 3.34 |
| `process` | Stereo 640×480, CPU 입력 | 1.45 | 1.50 |
| `openRaw` | 프로세스의 첫 세션(CUDA 초기화 포함) | 약 71 |  |
| `openRaw` | 두 번째 세션부터 | 4~10 |  |
| `close` | AE/AWB 없음 | 2~6 |  |

`setConfig()`로 바꾼 설정은 호출 뒤 첫 프레임부터 적용된다.

### A.2 메모리

| 세션 | GPU 메모리 |
|---|---|
| Stereo 1920×1080, CPU 입력 | 70.6 MiB |
| Stereo 1920×1080, dma_buf·GPU 입력 | 62.2 MiB |
| Mono 1920×1080 | 35.3 MiB |
| Stereo 640×480 | 10.6 MiB |

| 항목 (1920×1080 카메라 1대) | 개수 | 크기 (바이트) | 조건 |
|---|---|---|---|
| 출력 버퍼 | 3 | 19,906,560 | 항상 |
| Luma NR 버퍼 | 2 | 8,294,400 | 항상 |
| Chroma NR 버퍼 | 4 | 4,408,320 | 항상 |
| CPU 입력 업로드 버퍼 | 1 | 4,423,680 | CPU 입력일 때 |
| 통계(16×12 구역) | 1 | 6,144 | AE/AWB 사용 시 |

CPU 메모리: 프로세스의 첫 세션에서 약 26 MB(대부분 CUDA context), 그다음 세션부터 1~2.4 MB가 늘어난다. CPU 출력을 켜면 카메라당 프레임마다 6.2 MB의 pinned 메모리를 쓰며, pool에서 재사용한다. 캡처 버퍼(1080p 기준 카메라당 약 16.6 MB)는 앱이 따로 잡는다.

### A.3 데이터 경로와 thread

| 입력·출력 | 방식 |
|---|---|
| dma_buf 입력 | EGL로 import, 복사 없음. 같은 fd는 처음 한 번만 import하고 세션을 닫을 때 해제한다 |
| GPU(Native) 입력 | 복사 없음 |
| CPU 입력 | GPU로 한 번 복사 |
| 출력 | GPU 버퍼. CPU 출력을 켜면 pinned 메모리로 한 번 더 복사 |

`process()`는 호출한 thread에서 실행된다. 세션은 센서가 연결된 경우에만 AE/AWB용 thread를 하나 만든다.

## 부록 B. 설치와 프로파일

### B.1 설치

SW ISP는 Debian 패키지 `libnexell-swisp`로 배포된다. CUDA와 OpenCV 버전이 JetPack마다 달라서 패키지도 JetPack별로 나뉜다.

| 패키지 | JetPack | CUDA | OpenCV |
|---|---|---|---|
| `libnexell-swisp_0.10.0_arm64.deb` | 6.2 (L4T R36.4) | 12.6 | 4.10 |
| `libnexell-swisp_0.10.0+jp7_arm64.deb` | 7.2 (L4T R39.2) | 13.2 | 4.14 |

```bash
sudo apt install ./libnexell-swisp_0.10.0_arm64.deb
# 같은 버전을 다시 설치할 때
sudo apt install --reinstall ./libnexell-swisp_0.10.0_arm64.deb
```

패키지 이름은 버전과 상관없이 `libnexell-swisp` 하나다. 0.10.0을 설치하면 0.9.x를 **교체**한다(`.so.0.9`가 지워지고 `.so.0.10`이 설치됨). 두 버전을 함께 설치할 수는 없으므로, 0.9.x로 빌드한 앱(libcndcam 등)은 0.10.0을 설치하기 전후에 다시 빌드한다.

OpenCV는 패키지 의존성에 들어 있지 않으므로 표의 버전을 `/usr/local`에 미리 설치해 둔다. 설치할 때 OpenCV를 찾지 못하면 경고가 나온다. 시스템 기본 OpenCV(4.5 등)와 섞어 링크하면 안 된다.

| 설치 위치 | 내용 |
|---|---|
| `/usr/lib/libnexell_swisp.so*` | 라이브러리 |
| `/usr/include/nexell/swisp/` | 헤더 |
| `/usr/lib/cmake/nexell_swisp/` | CMake 패키지 |
| `/usr/share/nexell_swisp/profiles/` | 기본 프로파일(B.2) |
| `/usr/share/nexell_swisp/LICENSE` | 라이선스 |
| `/var/lib/nexell_swisp/` | 장비별 수정 파일(overrides)을 두는 폴더. 패키지를 지워도 남는다 |
| `/var/lib/nexell_swisp/usage/` | 사용자가 만든 usage 프로파일을 두는 폴더(설치 때 빈 폴더로 만듦). 패키지를 지워도 남는다 |

#### 앱 빌드

```cmake
find_package(nexell_swisp 0.10 REQUIRED)   # 0.10.x만 받는다. 0.9를 요구하면 0.10은 찾지 못한다
target_link_libraries(my_app PRIVATE nexell::swisp)
```

### B.2 프로파일

프로파일은 카메라 모듈의 특성(센서, 렌즈, lens shading, 색 캘리브레이션)과 ISP 기본 설정, 튜닝 값을 담은 파일이다. 기본 카메라 모듈의 프로파일이 라이브러리와 함께 설치되므로 보통은 따로 지정할 필요가 없다.

| 파일 (`/usr/share/nexell_swisp/profiles/`) | 내용 |
|---|---|
| `cns/module.bin` | 설치된 프로파일 묶음: 공통 ISP 설정과 튜닝, CNS 모듈(센서·렌즈·lens shading), 색 캘리브레이션, 센서 특성. 암호화되어 있고 무결성을 검사하므로 읽거나 고칠 수 없다. 한 바이트라도 바뀌면 세션이 열리지 않는다(IoError, 패키지를 다시 설치) |
| `usage/view_low_light.yaml`, `usage/view_high_light.yaml` | 용도별 설정(YAML, `isp_config`만): 화면 표시용, L6 모듈 측정값. 200 lux 이하(CNS 모듈의 기본), 400 lux 이상 |
| `overrides_example.yaml` | 장비별 수정 파일의 예시 |

#### 설정이 쌓이는 순서

세션을 열 때 아래 순서로 읽고, 같은 항목은 나중에 읽은 값이 이긴다. 그 위에 앱이 `setConfig()`로 준 값이 적용된다.

설치된 프로파일(`cns/module.bin`) → usage 프로파일 → `overrides.yaml` → 앱의 `IspConfig`

usage 프로파일과 `overrides.yaml`에서는 `isp_config`와 `awb_calibration`(overrides만)을 읽는다. `tuning`은 제품에 고정된 내부 상수라서 사용자 파일의 `tuning` 섹션은 무시하고, 무시한 파일과 키를 열 때 로그에 경고로 남긴다(예: `overrides.yaml: tuning.ae.key.max_stops: ignored -- tuning is fixed in this build`). 단, 0.10.0에서 `isp_config`로 옮긴 10개 키는 0.9.x 파일처럼 `tuning` 아래에 있어도 경고와 함께 `isp_config`로 읽는다.

#### 어떤 파일을 고쳐야 하나

| 하고 싶은 것 | 방법 |
|---|---|
| 앱에서 밝기·노이즈 제거·sharpening 등을 바꾸기 | `setConfig()` 또는 `readIspConfig()`로 읽은 파일(4.6절). 프로파일은 고치지 않는다 |
| 특정 장비 한 대의 설정값이나 색 캘리브레이션 바꾸기 | `overrides_example.yaml`을 `/var/lib/nexell_swisp/overrides.yaml`로 복사하고 바꿀 항목만 남긴다. `isp_config`, `awb_calibration` 섹션을 쓸 수 있다(`tuning`은 무시하고 경고. 0.10.0에서 isp_config로 옮긴 10개는 `tuning`에 적어도 isp_config로 읽는다). 라이브러리를 업데이트해도 지워지지 않는다. 바꾼 뒤에는 세션을 다시 열어야 적용된다 |
| 용도별 설정을 직접 만들기 | 설치된 `usage/` 파일을 `/var/lib/nexell_swisp/usage/<이름>.yaml`로 복사해 고치고, `ProfileParams::usage_profile`에 그 경로를 준다. 라이브러리를 업데이트해도 지워지지 않는다 |
| 다른 카메라 모듈(센서·렌즈) 쓰기 | 배포 라이브러리에서는 지원하지 않는다(`module_profile`은 NotSupported). 내부 빌드 전용이다 |

설치된 프로파일(`/usr/share/nexell_swisp/`)은 직접 고치지 않는다. 패키지를 업데이트하면 덮어써지고, `cns/module.bin`은 바꾸면 열리지 않는다.

#### 직접 만든 모듈 프로파일 (내부 빌드 전용)

`ProfileParams::module_profile`로 직접 만든 `module.yaml`을 쓰는 것은 YAML 프로파일로 빌드한 내부 라이브러리(`-DNEXELL_SWISP_PROFILE_YAML=ON`)에서만 된다. 배포되는 라이브러리는 설치된 CNS 모듈만 쓴다. 다른 카메라 모듈이 필요하면 Nexell에 문의한다.

Open 로그에 실제로 읽은 파일 경로가 모두 나오므로(overrides 포함), 의도한 프로파일이 쓰였는지 로그로 확인할 수 있다.

## 부록 C. 변경 이력

| 버전 | 날짜 | 변경 |
|---|---|---|
| 0.10.0 | 2026-12-03 | **API·ABI 변경**: SONAME `libnexell_swisp.so.0.10`, 0.9.x로 빌드한 앱은 다시 빌드. 프로파일 `tuning`의 10개 항목(NR 필터 반경·방식, shading 강도·상한, sharpen gain floor, toe)을 `IspConfig`로 옮김 (새 타입 `LumaNrMethod`, `LumaNrConfig`, `ChromaNrConfig`, `ShadingConfig`). 설치된 프로파일을 암호화된 `cns/module.bin` 하나로 묶음(사용자 파일의 `tuning`은 무시, `module_profile`은 내부 빌드 전용). usage 파일 이름 변경: `view_low_light.yaml`(기본), `view_high_light.yaml` |
| 0.9.3 | 2026-12-03 | AE 센서 쓰기 실패 로그, 두 눈 측광 불일치 시 다시 쓰기(nudge). 기본 usage 프로파일을 L6 측정 프리셋 2종으로 교체(기본 200lux). 사용자 usage 폴더 `/var/lib/nexell_swisp/usage/`. API 변경 없음 |
| 0.9.2 | 2026-11-19 | 첫 릴리스 |
