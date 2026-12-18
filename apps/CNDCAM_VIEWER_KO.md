# cndcam-viewer 사용 가이드

[English](CNDCAM_VIEWER.md) | 한국어

`cndcam-viewer` 는 CND(USB) 카메라와 CNS(GMSL) 카메라를 창 하나에서 보는 뷰어다. 두 카메라는 각자의
**세션**으로 돈다.

```mermaid
flowchart LR
    subgraph CND["CND 세션"]
        USB["CND100 / CND110<br/>(USB)"] --> CHIP["칩이 rectify + depth"]
    end
    subgraph CNS["CNS 세션"]
        GMSL["CNS100 / CNS101<br/>(GMSL)"] --> ISP["SW ISP"] --> RECT["Rectifier"] --> CALC["SGBM / NSDNet"]
        PAIR["저장한 이미지 쌍"] --> RECT
    end
    CHIP --> VIEW["cndcam_imageviewer"]
    CALC --> VIEW
```

| | CND 세션 | CNS 세션 |
|---|---|---|
| 카메라 | CND100, CND110 | CNS100, CNS101, 저장한 이미지 쌍 |
| depth 계산 | 카메라 칩 | 호스트 (SGBM 또는 NSDNet) |
| 플랫폼 | Linux PC, Jetson, Windows | Jetson (Linux) |
| 고르는 것 | 장치, Image Mode, 해상도, fps | 카메라 노드, 해상도, fps, 캘리브레이션, depth 엔진 |

---

## 1. 실행

### 1.1 빌드와 실행

SDK superbuild 가 함께 빌드한다(`CNDCAM_BUILD_APPS`, 기본 ON).

```bash
cmake -S src/standalone -B build                         # Jetson: -C cmake/jetson.cmake
cmake --build build -j --target cndcam_viewer
./build/apps/cndcam-viewer                               # Windows: build\apps\Release\cndcam-viewer.exe
```

CNS 카메라는 장치 노드 권한이 필요하면 `sudo` 로 실행한다. SSH 로 접속해 보드 화면에 띄울 때는
`DISPLAY=:<n>` 을 앞에 붙인다.

`libcndcam` 디렉터리에서 실행한다. 저장 파일(`capture/`)이 작업 디렉터리 기준으로 만들어진다.

### 1.2 CLI 옵션

| 옵션 | 뜻 |
|---|---|
| `--config <file>`, `--config=<file>` | 읽을 `cndcam_config.yaml`. 없으면 `CNDCAM_CONFIG` 환경 변수, 그다음 기본 위치([5.1](#51-위치와-규칙)) |
| `--help`, `-h` | 도움말 |

시작 기본값과 튜닝은 [cndcam_config.yaml](#5-cndcam_configyaml)에서 정하고, 실행 중 카메라·해상도·캘리브레이션·depth 엔진은
Controls 패널에서 바꾼다. 모르는 인자를 주면 `Unknown option` 을 출력하고 끝난다.

### 1.3 처음 열기

시작 세션과 CNS의 초기 카메라·모드·엔진·자동 연결은 `cndcam_config.yaml`의 `startup`에서 정한다.
기본 설정은 CNS / 좌101 / 우100 / NSDNet / 1920x1080 30fps이며, CNS에 진입하면 자동 연결한다.
`startup.cns.auto_apply: 0`이면 **Apply**를 누를 때까지 카메라를 열지 않는다. `auto_apply: 1`은 `left_camera`, `right_camera`를 서로 다른 노드로 모두 정해야 한다. CND는 기존처럼 장치를 선택하고 Apply로 연다.
자세한 항목과 예제는 [5. cndcam_config.yaml](#5-cndcam_configyaml)를 참고한다.

| 세션 | 첫 Apply 의 기본 모드 |
|---|---|
| CND | `L'+D` 1280x720 30 fps. 없으면 1280x720 의 가장 빠른 `L'+D`, 그다음 장치가 이미 돌던 모드, 그다음 첫 모드 |
| CNS | YAML의 startup.cns 값 (생략 시 1920x1080 30 fps) |

두 번째 Apply 부터는 패널에서 고른 모드로 연다. 여는 동안(CND 는 수 초) 화면 가운데에
`Opening...` 이 뜨고, 새 스트림의 첫 프레임이 화면에 나오면 사라진다. 그동안 창은 멈춘 것처럼
보인다. 열기에 실패하면 툴바 오른쪽 위에 `Fail` 이 뜨고 이유는 터미널 로그에 남는다.

---

## 2. 화면 구성

```
┌──────────────┬────────────────────────────────────────────────────┐
│              │ [Preview] [2D] [3D] [Calibration]        상태 CNS CND│  ← 탭, 세션 버튼
│   Controls   │ Pause Grid  (3D: Reset Diffuse Measure Color)       │  ← 보기 도구
│              ├────────────────────────────────────────────────────┤
│  Source      │                                                    │
│  장치 / 옵션  │                  보기 (Preview / 2D / 3D)          │
│  Apply       │                                                    │
│  Capture     ├────────────────────────────────────────────────────┤
│  HW Controls │  Log: [Sensor] [Temp] [Performance] [Memory] [CPU] │
└──────────────┴────────────────────────────────────────────────────┘
```

- **세션 버튼 (오른쪽 위):** `CNS`, `CND`. 스트리밍 중에 다른 세션을 누르면 확인을 묻는다. 세션을
  바꾸면 지금 세션을 완전히 닫고(카메라, 작업 스레드, 저장 중인 묶음까지) 다른 세션을 처음 상태로 연다.
  CNS 를 빼고 빌드하면(Windows 기본) `CNS` 버튼은 비활성으로 남는다.
- **탭:** Preview(보정 전 좌우 쌍), 2D(컬러와 depth), 3D(포인트 클라우드), Calibration(CNS 세션에서 정렬이 돌 때만).
  보여 줄 것이 없는 탭은 비활성이다.
- **Controls:** 위에서부터 소스와 장치 고르기, Apply, Capture(저장), HW Controls(노출·게인 등),
  후처리. 재캘리브레이션이 레지스터를 쓰는 동안에는 패널·탭·세션 버튼이 잠긴다.
- **Log:** 아래 줄. 섹션 이름과 표기는 두 세션이 같다([6.3](#63-log)).

---

## 3. CND 세션

칩이 rectify 와 depth 를 계산하므로 호스트 연산이 없다. 무엇을 받을지 고르는 것이 이 세션의
전부다.

### 3.1 패널

| 항목 | 반영 시점 | 조건 |
|---|---|---|
| Devices | 고르기만, Apply 에서 연다 | 항상 |
| Image Mode / Resolution / Frame Rate | Apply | 장치가 그 모드를 열거할 때만 |
| HW Controls > Sensor Options | 즉시 | 장치가 지원하는 항목만 |

### 3.2 Image Mode

| 모드 | 받는 것 | 보이는 곳 |
|---|---|---|
| `L'+D` | 정렬된 좌측 영상 + depth | 2D, 3D |
| `L'+R'+D` | rectify 된 쌍(한 핀) + depth(다른 핀) | 2D, 3D |
| `L+R` | rectify 전 쌍만, depth 없음 | 2D |

프라임(`'`)은 칩이 rectify 했다는 뜻이다. CND 세션의 Preview 탭은 비활성이고, `L+R` 쌍은 2D 에 나온다.

- **모드 목록은 장치에서 만든다.** 장치가 열거한 모드를 플래그(depth 유무, rectify 여부, 쌍 여부)로 분류한
  결과다. 화면에 다른 것이 나오지 않는 depth-only, 교대(interleaved), disparity 로 오는 D11 변형은 목록에
  넣지 않는다. 모두 `ICaptureModeControl` 로는 접근할 수 있다.
- **`L+R` 과 나머지 사이를 옮기는 것은 다시 열기다.** 칩은 depth 카메라와 스테레오 원본 소스 두 가지 인터페이스를
  제공하는데 동시에 하나만 열 수 있다. `L+R` 에서도 HW Controls 는 다른 모드와 같고,
  Power Line 만 빠진다.
- **링크 속도가 목록을 바꾼다.** USB 2.0 에서는 `L'+D` 만 나온다(해상도와 fps 는 [README](../readme.md) 의
  표). 쌍 모드는 USB 2.0 대역폭을 넘어 프레임이 오지 않거나 타임아웃이 난다. 판정은 제품이 아니라 협상된
  링크 속도로 한다. 창 제목에 링크 속도가 표시된다.
- **USB 2.0 의 컬러는 MJPG 다.** 호스트가 풀어 BGR 로 올리므로 쓰는 쪽은 같다. 컬러와 depth 짝은 프레임
  카운터 대신 타임스탬프로 맞춘다(JPEG 은 카운터가 든 바이트를 지운다).

### 3.3 노출과 게인

Sensor Options 는 `Auto Exposure`, `Exposure(us)`, `Gain` 이다. 자동 노출이 켜진 동안 두 슬라이더는
잠긴 채 실제 값을 따라가고, 끄면 조정할 수 있다.

- **값은 센서 레지스터에서 읽고 쓴다.** UVC 의 노출 컨트롤은 수동 설정값이라 자동이 도는 동안에는 마지막에
  쓴 값이 그대로 돌아온다. 모듈의 AE 는 센서에 직접 쓰므로, `ISensorExposureControl` 이 카메라를 통해
  S5K3LU 의 노출·analogue gain·digital gain 을 읽는다. 센서가 S5K3LU 가 아니면 `the camera's loop owns this`
  가 뜬다.
- **노출도 센서에 쓴다.** 범위는 지금 모드가 허용하는 integration time 이다. CND110 펌웨어는 UVC 노출을
  밝기 목표로 받아 시간 대신 analogue gain 을 움직이기 때문이다.
- **행이 하나씩이다.** 칩 하나가 두 센서를 같이 돌리므로 두 센서에 같은 값을 쓰고, 센서 0 값을 보인다.
- **`Gain` 은 총 gain 이다.** x1~x64. x16 까지는 analogue, 그 위는 digital 로 나눠 쓴다. 자동 노출이 켜져
  있으면 모듈 AE 가 곧 덮어쓴다.
- `Gain` 행은 스트림이 돌고 센서를 처음 읽은 뒤(1초 안팎)에 나타난다.
- 화이트밸런스는 장치가 그 컨트롤을 가질 때만 나온다.

### 3.4 depth 색 범위

카메라를 고르면 제품의 baseline 으로 정해진다(`apps/common/view_helpers.hpp`): CND110(20 mm) 0.07 ~ 0.94 m,
CND100(60 mm) 0.19 ~ 2.83 m. 표시 색 범위만 바꾸고 depth 값은 바꾸지 않는다.

### 3.5 Calibration 탭

CND 세션에는 Calibration 탭이 없다.
(개발용: `-DCNDCAM_VIEWER_CND_RECALIBRATION=ON` 으로 빌드하면 탭이 다시 켜진다.)

### 3.6 환경 변수 (브링업용)

| 변수 | 값 | 뜻 |
|---|---|---|
| `CNDCAM_CND_USB_CALIB` | 파일 경로 | rectification YAML 을 카메라 모델로 쓴다. 플래시를 읽을 수 있는 모듈에서는 불필요 |
| `CNDCAM_CND_USB_STEREO_MODE` | `raw` / `rectified` | `L+R` 이 쓰는 컬러 전용 모드. 기본 `raw` |

---

## 4. CNS 세션

센서 영상을 받아 호스트에서 ISP, rectify, depth 를 계산한다. Jetson 에서 [nv_s5k3lu 드라이버](../resource/driver/tools/BUILD_GUIDE.md)
가 필요하다.

### 4.1 패널

```
Source        (•) Device  ( ) Image Pair
Left Camera   /dev/video101            ← Device
Right Camera  /dev/video100
ISP Usage     [view_low_light ▾]       ← usage/*.yaml | <이름> (user)
Sensor Mode   [1920x1440 ▾]
Capture FPS   [30 fps ▾]
Calibration   [EEPROM ▾]               ← Device: EEPROM | File
Depth Engine  [SGBM ▾]                 ← SGBM | NSDNet
SGBM Mode ... WLS Sigma                ← SGBM 일 때 (4.5)
[ calib.yaml ][Browse] Calibration File ← File 일 때
[Apply]
```

| 항목 | 반영 시점 | 조건 |
|---|---|---|
| Source | 고르기만 | 항상 |
| Left / Right Camera | Apply | Device |
| ISP Usage | Apply (카메라를 다시 연다) | 항상. 바꾸면 ISP 설정이 그 usage 프로파일의 값에서 다시 시작 |
| Sensor Mode / Capture FPS | Apply | Device, 드라이버에 `sensor_mode` 컨트롤이 있을 때 |
| Calibration (EEPROM / File) | Apply | Device |
| Depth Engine (SGBM / NSDNet) | Apply | 항상 |
| SGBM Mode, SGBM Downscale, Uniqueness Ratio, Disp12 Max Diff, WLS, WLS Lambda, WLS Sigma | Apply | Depth Engine 이 SGBM (WLS 세 항목은 GPU 가 아닐 때, Lambda·Sigma 는 WLS On) |
| Left / Right Image, Input Stage | Apply | Image Pair |
| Calibration File | Apply | File 이거나 Image Pair |
| HW Controls (Exposure L/R, Gain L/R, AE, AWB) | 즉시 | 드라이버가 컨트롤을 가질 때 |

### 4.2 카메라

- 좌우에 서로 다른 노드를 골라야 연다. 한쪽만 고르거나 같은 노드를 양쪽에 고르면 Apply 가 카메라를 열지 않고
  `Fail` 을 띄우며, 이유는 로그에 남는다.
- CNS100 인지 CNS101 인지는 열기 전에 알 수 없다. 장치 노드만 고르고, 모델의 차이는 캘리브레이션(baseline)이
  알려 준다.

### 4.3 Sensor Mode

s5k3lu 는 해상도를 `VIDIOC_S_FMT` 가 아니라 `sensor_mode` 컨트롤로 고른다. 목록은 해상도만 보인다.

해상도와 fps 는 드라이버가 알려 주는 목록(`VIDIOC_ENUM_FRAMESIZES`, `VIDIOC_ENUM_FRAMEINTERVALS`)을 그대로
쓴다. 드라이버가 바뀌면 목록도 따라 바뀐다. 아래는 드라이버 1.7.1 이 알려 주는 목록이다.

| 해상도 | fps | 2D / 3D 목록 |
|---|---|---|
| 4000x3000 | 15, 28 | 없음 (캘리브레이션 모드 없음) |
| 2000x1500 | 10, 15, 30 | 있음 |
| 1920x1440 | 10, 15, 30 | 있음 |
| 1920x1080 | 10, 15, 30 | 있음 (startup 기본, 30 fps) |
| 1280x960 | 15, 30, 60 | 있음 |
| 1280x720 | 15, 30, 60 | 없음 |
| 640x480 | 30, 60, 120 | 없음 |

- 위 fps 는 요청한 값대로 나온다.
- 목록 밖의 fps 는 드라이버가 받아도 그대로 나오지 않는다. 모드마다 최저 fps 가 있어서 그보다 낮게 요청하면
  최저 fps 로 나온다(4000x3000 4.58, 2000x1500 7.52, 1920x1080 9.02, 1280x960 11.45, 1280x720 14.24,
  640x480 21.36 fps).
- **Preview 탭은 모든 모드를 보인다.** 2D/3D 탭은 cndcam_config.yaml 에 NSDNet 엔진이 있는 해상도만 보인다
  (SGBM 이어도 같다). cndcam_config.yaml 에 엔진이 없으면 캘리브레이션에 있는 모드를 모두 보인다.
- 2D/3D 탭에서 지금 열린 모드가 목록에 없는 해상도이면, 그 모드만 `(no depth)` 를 붙여 남긴다.
- 해상도 1~6 은 모두 2x2 비닝한 2000x1500 영상을 가운데에서 자른(crop) 창이다. 캘리브레이션도 crop 으로
  유도한다.
- 처음 열 때는 startup.cns 의 width, height, fps 와 맞는 모드를 왼쪽 카메라 드라이버의 목록에서 고른다.
  sensor_mode 는 auto 로 두거나 생략한다. 숫자를 쓰면 고른 모드와 같아야 한다. 맞는 모드가 없으면 카메라를
  열지 않고, 그 카메라가 지원하는 목록을 로그에 남긴다. 이후 Apply 는 패널 선택을 사용한다.

### 4.4 캘리브레이션

| Source | Calibration | 쓰는 것 |
|---|---|---|
| Device | EEPROM (기본) | 모듈 EEPROM 의 캘리브레이션. 없거나 예전 형식이면 Apply 실패(카메라를 열지 않는다) |
| Device | File | Calibration File 의 파일만. EEPROM 은 읽지 않는다 |
| Image Pair | (항상 파일) | Calibration File 필수. 카메라가 없으므로 EEPROM 은 쓸 수 없다 |

- 대신 쓸 캘리브레이션은 없다. 다른 개체의 캘리브레이션은 그 개체와의 차이만큼 거리가 틀린데 화면으로는 알 수 없어서,
  EEPROM 에 쓸 것이 없으면 실패로 끝내고 이유를 `Calibration: <StatusCode>: ...` 로그로 남긴다(`DeviceNotFound` 는
  EEPROM 을 열지 못함, `CalibError` 는 비었거나 예전 형식). 어느 것을 썼는지는 열 때마다 `[CNS] Calibration ...` 로그에 나온다.
- 파일(또는 EEPROM)에는 해상도별 모드가 여럿 들어 있다([CALIBRATION_FORMAT.md](../doc/CALIBRATION_FORMAT.md)). 여는
  센서 모드와 크기에 맞는 모드를 고르고, 출력이 읽기와 같은 크기인 모드를 쓴다. 맞는 모드가 없으면 Preview 는
  보이지만 2D/3D 는 갱신되지 않는다.
- 고른 모드가 QC 를 통과하지 못했거나 QC 가 없으면 경고한다.
- Calibration File 칸의 Browse 는 `.yaml`, `.yml` 만 보인다.

### 4.5 Depth Engine

| 엔진 | 계산 | 엔진 파일 |
|---|---|---|
| SGBM | CPU (OpenCV StereoSGBM) | 없음 |
| NSDNet | Jetson GPU (TensorRT) | cndcam_config.yaml 이 baseline 과 해상도로 고른다([5.2](#52-nsdnet-엔진)) |

Apply 때 파이프라인을 다시 만들면서 반영된다. NSDNet 은 NSDNet 을 포함한 빌드(`cmake/jetson.cmake`)에서만
된다.

- 엔진은 이식되지 않는다. TensorRT 버전과 GPU 아키텍처에 묶이므로 다른 장비에서 만든 `.engine` 은 대상
  보드에서 다시 만들어야 한다.
- 뷰어의 NSDNet 전처리는 RGB와 `(pixel/255 - mean) / std` 정규화로 고정된다.
  mean은 `(0.485, 0.456, 0.406)`, std는 `(0.229, 0.224, 0.225)`다.
  `depth.model_input`은 읽지만 적용하지 않는다. `depth.model_fit`으로 letterbox/stretch를 선택한다.
- depth 엔진은 후처리 필터를 걸지 않는다. 필터는 Controls 의 Depth > Post-Processing(6.2)이다. WLS 는 SGBM 전용
  매처 옵션으로 남아 있다(아래 SGBM 설정).
- NSDNet 의 3D 포인트 클라우드는 Z16 대신 float disparity 와 baseline 으로 만든다. mm 단위 양자화 계단 현상이 없다.

SGBM 설정: Depth Engine 이 SGBM 이면 그 아래에 다음 항목이 나오고 Apply 때 적용된다. 매 Apply 는 내장 기본값에서
다시 시작하므로 NSDNet 으로 바꾸면 SGBM 값은 남지 않는다. 기본값은 굵게 표시했다.

| 항목 | 값 | 매처 키 |
|---|---|---|
| SGBM Mode | **3way**, hh4, sgbm | `sgbm_mode` |
| SGBM Downscale | **1**, 0.5 | `downscale` |
| Uniqueness Ratio | 5, **10**, 12, 15 | `uniqueness_ratio` |
| Disp12 Max Diff | off(-1), **1**, 2, 4 | `disp12_max_diff` |
| WLS | **On**, Off | `disp_filter` wls / none |
| WLS Lambda | 4000, **8000**, 9000, 16000 | `wls_lambda` |
| WLS Sigma | 1.0, **1.5**, 1.6, 2.0 | `wls_sigma` |

고정값: `min_disparity 0`, `num_disparities 96`, `block_size 5`, `speckle_window_size 100`, `speckle_range 32`,
`pre_filter_cap 63`, `crop 1`, `conf_threshold 0`. SGBM 은 빌드에 CUDA SGBM 경로가 있으면 GPU, 없으면 CPU 에서 돈다(선택 항목 없음). GPU 에서는 WLS 항목이 숨겨지고 `num_disparities` 는 128,
3way·hh4 는 4방향, sgbm 은 8방향이다. sgbm 은 매칭 크기(downscale 적용 후) × disparity × 8 이 int 범위를
넘으면(1920x1080 은 넘지 않고, 1920x1440·2000x1500 은 downscale 1 에서 넘는다) 그 크기에서 4방향으로 돌고 경고를 한 번
남긴다(`8-path SGBM cannot match ...`). 적용한 값은 로그에 `[CNS] SGBM:` 줄로 나온다.

### 4.6 Image Pair

저장한 좌우 이미지 쌍을 파이프라인에 넣어 재생한다.

| 항목 | 내용 |
|---|---|
| Left / Right Image | Browse 로 고른다(png, jpg, bmp, tif) |
| Calibration File | 그 쌍을 찍은 카메라의 캘리브레이션. 필수 |
| Input Stage: Before Rectify (기본) | Save Frame 이 저장한 쌍(ISP 뒤, rectify 전). rectify → depth |
| Input Stage: After Rectify | 이미 rectify 된 쌍. 바로 depth. Preview 도 보정하지 않는다. 캘리브레이션 모드의 입력과 출력 크기가 같아야 한다 |

- 이미지 크기로 캘리브레이션 모드를 고른다. 크기가 맞는 모드가 없으면 `Fail` 이다. 자동 resize 는 없다.
- 파일은 한 번 읽고 같은 쌍을 30 fps 로 반복해 넣는다. 그래서 2D/3D 전환과 후처리 변경이 바로 반영된다.
- RAW(ISP 전) 재생은 없다. 필요하면 [tutorial_stereo](../tutorials/tutorial_stereo/README.md) 를 쓴다.

### 4.7 Preview 의 L/R

Preview 의 좌우 영상은 렌즈 왜곡을 보정한(LDC) 상태다. 정렬은 하지 않으므로 각 카메라의 방향은 그대로이고
직선이 곧게 보인다. Preview 동안은 정렬과 depth 가 돌지 않는다.

- 프레임 크기가 캘리브레이션 창과 달라도, 같은 센서 프레임의 가운데 crop 이면 주점을 옮겨 보정한다. 비닝하지
  않은 4000x3000 처럼 배율이 다르면 보정하지 않고 그 이유를 한 번 출력한다.
- **Save Frame 은 언제나 보정 전 원본을 저장한다.** 저장한 프레임이 캘리브레이션 입력이 될 수 있기 때문이다.

### 4.8 노출과 게인

- Exposure/Gain 범위는 `VIDIOC_QUERY_EXT_CTRL` 로 드라이버에서 읽는다. 슬라이더를 처음 움직이면
  `override_enable` 을 켜고, 세션을 닫을 때 되돌린다.
- 자동 노출(AE)과 자동 화이트밸런스(AWB)는 Nexell SW ISP(`libnexell_swisp`)가 돌린다. 패널의 체크박스로 켜고 끈다.
- depth 색 범위는 캘리브레이션의 baseline 으로 정해진다: 40 mm 미만(20 mm 모듈) 0.07 ~ 0.94 m, 그 외(60 mm 모듈) 0.19 ~ 2.83 m.
  아직 읽은 캘리브레이션이 없거나(시작 직후, 카메라를 열 때 EEPROM 을 읽는다) baseline 이 없으면 제품 프로필의 baseline 을
  쓴다. 정할 때마다 로그에 `[CNS] Depth display range:` 줄로 범위, baseline, 출처(calibration 또는 product profile)가 나온다.

### 4.9 Calibration 탭

소프트웨어 정렬이 돌면 켜진다. 정렬된 좌우 영상과 행 오차(|dy|)을 보고, **Recalibrate [R]** 로 기구적 틀어짐을
보정하고, **Correction ON/OFF [T]** 로 비교한 뒤, 원하면 모듈 EEPROM(먼저 백업)이나 캘리브레이션 파일 옆에
저장한다. 저장하지 않은 보정은 스트림을 닫으면 사라진다. 자세한 동작은
[cndcam_imageviewer README](../src/cndcam_imageviewer/README.md) 의 Calibration View 절.

---

## 5. cndcam_config.yaml

시작 세션과 CNS의 초기 설정, NSDNet 엔진·ISP 프리셋 매핑을 설정한다. SGBM 매칭 설정은 파일이 아니라 Controls 패널에서 정한다(4.5).
`startup`은 값을 직접 담고, `depth_engines`와 `isp_presets`는 기존처럼 엔진/프리셋 파일을 가리킨다.
YAML 변경은 재빌드 없이 UI를 재실행해 적용한다.

`startup.cns.depth_threshold`의 기본값은 0.5이며 범위는 0~1이다. NSDNet 엔진이
disparity와 FP32 confidence 마스크를 출력하면, 왼쪽 1/6 안에서 박스 임계값 0.1로
경계를 찾고 박스 안 및 박스 밖의 cutoff 미만 픽셀에서 disparity를 0으로 만든다.
0으로 설정하면 픽셀별 cutoff만 끈다. 출력이 disparity 하나인 엔진과 SGBM에는 적용되지 않는다.
같은 해상도의 confidence 엔진을 선택하려면 해당 `depth_engines.nsdnet.engines`의
`sizes` 항목에서 `file`을 변경한다.

### 5.1 위치와 규칙

찾는 순서:

1. `--config <file>` 로 준 파일
2. 환경 변수 `CNDCAM_CONFIG` 가 가리키는 파일
3. 실행 파일 옆의 `cndcam_config.yaml`
4. 설치된 뷰어면 `<prefix>/etc/cndcam/cndcam_config.yaml`
5. 빌드할 때 정한 소스 트리의 `apps/config/cndcam_config.yaml` (`build/apps/cndcam-viewer` 는 보통 이걸 읽는다)

1·2는 파일이 없어도 그 경로를 쓴다(읽기 오류로 종료). 3~5는 있는 파일만 찾고, 하나도 없으면 내장 기본값으로 돈다.

- 파일 안의 경로는 cndcam_config.yaml 이 있는 폴더 기준이다(절대 경로도 된다).
- 비어 있는 항목은 none 이다. 프리셋을 적용하지 않고 코드의 내장 기본값으로 돈다.
- 시작 설정을 읽을 수 없거나 startup에 잘못된 키/값이 있으면 UI 생성 전 오류로 종료한다. 엔진/프리셋 오류와, width/height/fps 에 맞는 센서 모드가 없는 것은 CNS 세션이 카메라를 열 때 보고한다(4.3).
- 어느 파일을 읽었는지, 무엇을 적용했는지는 로그에 나온다(`[CNS] Config:`, `SGBM:`, `Engine (cndcam_config.yaml, …)`, `ISP preset:`).
- OpenCV FileStorage YAML 이다(`%YAML:1.0`).
- 모르는 키는 오류다. 이전 버전 설정의 `depth_engines.sgbm`, `depth_engines.nsdnet.preset`, `isp_module_profile` 은 지운다(SGBM 은 4.5 의 패널 행, ISP 는 5.4).

```yaml
%YAML:1.0
cndcam_viewer_config:
  version: 1
  startup:
    session: "cns"
    cns:
      left_camera: 101
      right_camera: 100
      depth_engine: "nsdnet"
      depth_threshold: 0.5
      sensor_mode: "auto"
      width: 1920
      height: 1080
      fps: 30
      auto_apply: 1
  depth_engines:
    nsdnet:
      engines:
        - baseline_mm: 60       # CNS100
          sizes:
            - { width: 2000, height: 1500, file: "../../resource/models/nsdnet_baseline60_960x720_large_base2_fp16_v1.0.engine" }
            - ...
        - baseline_mm: 20       # CNS101
          sizes: [ ... ]
  isp_presets: []               # none
```

### 5.2 NSDNet 엔진

엔진은 baseline 하나에 맞춰 학습되어 있다. 그룹은 열 때 쓴 캘리브레이션의 baseline 에서 가장 가까운 것(±15 mm
안)으로 고르고, 그 안에서 rectify 출력 크기가 정확히 같은 줄의 엔진을 쓴다. 엔진의 입력은 rectify 출력의 대략
절반 크기다.

| rectify 출력 | 엔진 (60 mm, 20 mm 같음) |
|---|---|
| 2000x1500, 1920x1440 | `960x720_large` |
| 1920x1080 | `960x540_large` |
| 1280x960 | `640x480_small` |
| 1280x720, 640x480 | 없음 |

맞는 줄이 없거나 파일이 없으면 카메라는 열지만 2D/3D 는 갱신되지 않고 상태가 `Fail` 이 된다. 다른 크기의
엔진으로 대신하지 않는다. 엔진 목록과 성능은 모델 설명([JetPack 6.2.1](../resource/models_jetpack6.2.1/README_Model.md),
[JetPack 7.2.2](../resource/models_jetpack7.2.2/README_Model.md)). 설정의 `resource/models/` 는 Linux 빌드가 보드의 JetPack 에
맞춰 `resource/models_jetpack6.2.1/` 또는 `resource/models_jetpack7.2.2/` 로 거는 링크다.

### 5.3 ISP 프리셋 매핑

| 키 | 고르는 기준 | 적용 시점 | 쓰는 섹션 |
|---|---|---|---|
| `isp_presets` | 캘리브레이션의 baseline | 카메라를 열 때 (이미지 쌍은 ISP 를 거친 뒤라 쓰지 않는다) | `isp` |

```yaml
  isp_presets:
    - { baseline_mm: 20, file: "my_isp_20mm.yaml" }   # 직접 만든 isp 섹션 파일
```

- ISP 프리셋은 열기 설정(`isp` 섹션의 ISP·AE·AWB 키) 위에 덮는다. 프리셋의 `isp.gain*`, `isp.exposure*` 는 적용하지
  않는다(패널의 슬라이더로 조절한다). 다른 baseline 모듈로 바꾸면 이전 프리셋만 정한 키는 남는다.


### 5.4 SW ISP 모듈 프로파일

CNS 카메라의 센서, 렌즈, 색 캘리브레이션, ISP 튜닝은 항상 SW ISP와 함께 설치된 모듈 프로파일
(`<prefix>/share/nexell_swisp/profiles/cns/module.bin`)에서 온다. SW ISP 0.10부터 설치된 프로파일은 이 파일 하나로
묶여 있고(암호화, 변조 검사), 사람이 읽는 YAML은 usage 프로파일과 `overrides_example.yaml`뿐이다.
cndcam_config.yaml 에는 이를 바꾸는 키가 없다.

패널의 ISP Usage 목록은 아래 두 폴더의 `*.yaml`을 보여 준다. 처음에는 모듈이 정한 usage(CNS는 `view_low_light`)가
선택되어 있고, 카메라도 그것으로 열린다. 다른 usage를 고르고 Apply 하면 카메라를 그 usage로 다시 연다.

- 모듈 프로파일 옆 `../usage/`(`/usr/share/nexell_swisp/profiles/usage/`): SW ISP가 설치한 것. 0.10은
  `view_low_light`(200 lux 이하), `view_high_light`(400 lux 이상) 두 개다. 패키지가 관리하므로 고치지 않는다.
- `/var/lib/nexell_swisp/usage/`: 사용자가 만든 usage. 목록에 `<이름> (user)`로 나온다. 패키지를 업데이트하거나 지워도 남는다.

usage 파일에서는 `isp_config`와 `awb_calibration`만 읽고, `tuning` 섹션은 키마다 경고를 남기고 무시한다.

이 장비에서만 몇 개 값을 바꾸려면 `/var/lib/nexell_swisp/overrides.yaml`에 바꿀 키(`isp_config`, `awb_calibration`)만
적는다. 설치된 `overrides_example.yaml`이 예시다. 모듈 프로파일 위에 마지막으로 덮이고, 라이브러리를 업데이트해도
지워지지 않는다. 열 때 로그에 `overrides: <경로>`로 읽은 파일이 나온다.

설치된 프로파일은 고치지 않는다. 업데이트하면 덮어써진다. 바꾼 뒤에는 CND 세션을 선택했다가 CNS 세션을 다시 선택한다.
---

## 6. 공통 기능

### 6.1 저장 (Capture)

| 버튼 | 탭 | 저장하는 것 | 형식 |
|---|---|---|---|
| Save Frame | Preview (CNS), 2D (CND) | 컬러. CNS 는 보정 전 원본 L / R / L+R | CNS: PNG 또는 RAW(Bayer). CND: PNG |
| Save Frame (2D, CNS) | 2D | 정렬된 기준 영상(L' 또는 R') | PNG |
| Save Depth | 2D | depth | RAW(Z16) 또는 CSV |

- 버튼 옆의 개수 칸으로 연속 N 장을 저장한다.
- 파일은 **작업 디렉터리의 `capture/`** 아래에 저장되고, 폴더가 없으면 만든다. Windows 에서 탐색기로 실행하면
  실행 파일 폴더, 터미널에서 실행하면 그 터미널의 현재 폴더 기준이다.
- 이름 칸이 비어 있으면 시각으로 만든다: `frame_20261022_153012_L.png`, `frame_20261022_153012_L_rect.png`,
  `frame_20261022_153012_2_depth_2000x1500_Z16mm.raw`. 이름을 적으면 그 이름을 쓰고, 절대 경로를 적으면 `capture/`
  대신 그 경로에 저장한다.
- 같은 이름의 파일은 덮어쓰고, 로그에 그렇게 남긴다. RAW 는 형상·패턴·바이트 순서를 로그에 남긴다.
- 저장 중에 세션을 바꾸면 남은 저장은 취소된다.

### 6.2 후처리 (뷰어)

Controls 의 Post-Processing 은 **표시에만** 적용된다. 2D 와 3D 가 따로 설정을 가진다: Decimation, Threshold,
Spatial(edge-preserving), Hole Fill, Temporal. 모든 필터는 depth 를 disparity 로 바꿔(px 단위)
`cndcam_depthfilter` 로 건 뒤 되돌린다. 앱이 받는 `Frame.depth` 와 저장되는 depth 는 바꾸지 않는다. CUDA 빌드에서는
GPU 로 돈다. 파라미터와 기본값은 [imageviewer DESIGN 13.1](../src/cndcam_imageviewer/DESIGN.md#131-후처리-필터)에 있다.

- 소스가 stereo baseline 을 알려 주지 않으면(f·B 를 모르면) 필터는 꺼지고 패널에 그렇게 표시된다.
- 모든 소스(CND, CNS NSDNet·SGBM)에서 2D, 3D 모두 같은 필터가 적용된다. CNS 의 3D 는 여기에 Point Cloud Filters 를 더 쓸 수 있다.
- NSDNet 엔진에서는 Hole Fill 이 회색으로 비활성되고 2D·3D, CPU·CUDA 모든 경로에서 건너뛴다. NSDNet depth 에는 결측 영역이 없다(정지 차트 측정 fill 1.000). CND·SGBM 은 그대로다.
- Temporal Reset 기본값은 모든 카메라에서 2 px 다. 크게 하면 움직이는 물체 뒤에 잔상이 남는다.
- 3D 정보 줄에 점 수(`points=`)가 표시된다.

### 6.3 Log

| 섹션 | 항목 | CND | CNS |
|---|---|---|---|
| `[Sensor]` | FPS, Resolution, Pixel Format, 노출·게인 | FPS 는 이 루프에 도달한 실측 속도 | 같음 |
| `[Temperature]` | 온도(°C) 하나, 항목 이름 없음 | 모듈 보드 온도(`IDeviceTemperature`). 1초마다 읽고, 못 읽으면 `-` | 카메라 보드 온도(`IStereoBoardTemperature`, CS 보드). 1초마다 읽고, ES 보드거나 못 읽으면 `-`. 읽기 실패는 이유마다 한 번 로그 |
| `[Performance]` | Framerate, Total, 단계별 시간 | 단계 없음(칩이 계산) | Capture, ISP, Rectify, Depth |
| `[Memory Usage]` | 버퍼 | Viewer | Source, Rectify, Depth, Viewer |
| `[Processor Usage]` | CPU, GPU | 같음 | 같음 |

메모리는 각 모듈이 직접 할당한 버퍼이며 프로세스 전체가 아니다(TensorRT 엔진 메모리 제외). 결과 30장 뒤에 한 번
계산하고, 다른 카메라를 열면 다시 계산한다.

### 6.4 3D 보기

3D 이미지 위에서 왼쪽 버튼을 드래그하면 회전하고 오른쪽 버튼을 드래그하면 이동한다. 마우스 휠은
포인트 클라우드 중심을 기준으로 `0.1×–10×` 범위에서 확대·축소한다. 회전도 포인트 클라우드 중심을 기준으로 한다.
`Reset`을 누르면 기본 시점과 배율로 돌아간다.

- **Measure**를 켜고 왼쪽 버튼으로 두 점을 선택하면 두 점 사이의 3D 거리를 표시한다. 오른쪽
  버튼을 클릭하거나 **Clear measure**를 누르면 선택을 지운다. 측정 모드에서도 휠 줌을 사용할 수 있다.
- 색상 메뉴의 **Color**는 영상의 색상을 사용하고, **Depth**는 거리에 따라 색상을 입힌다.

NSDNet의 Z16 depth를 Post-Processing (3D)을 거친 뒤 3D로 역투영한다. **Controls → Point Cloud Filters**에서
이상치(outlier) 제거와 복셀 다운샘플링을 조절할 수 있다. 이상치 제거가 먼저 적용된다.

| 설정 | 기본값 | 동작 |
| --- | --- | --- |
| **Neighbors within 6 cm** | `3` | 반경 6 cm 안에 이웃이 설정값보다 적은 점을 제거한다. `0`이면 끈다. |
| **Voxel size (m)** | `0` (꺼짐) | 활성화하면 같은 복셀 안의 점을 위치와 색상의 평균으로 합친다. |

---

## 7. 프리셋 파일

cndcam_config.yaml 이 가리키는 프리셋 파일의 형식이다. 루트는 `cndcam_preset` 이고,
`gmsl_demo_preset`, `stereo_pipeline_preset`, `stereo_params` 도 같은 형식으로 읽는다. 없는 키는 내장 기본값을 유지하고, **모르는 키는 오류**다. bool 은 `0/1`, `on/off`,
`true/false`. 따옴표 없는 값 뒤 주석에 `:` 을 쓰지 않는다(OpenCV YAML 이 값을 빈 문자열로 읽는다).

ISP 프리셋은 기본 제공하지 않는다. ISP 튜닝은 설치된 모듈 프로파일(5.4) 몫이고, 필요하면 `isp` 섹션만 적은 파일을 만들어 `isp_presets` 로 지정한다. 프리셋이 없으면 ISP 는 소스의 기본값(`cndcam::defaultStereoOpenParams(DeviceFamily::CNS)`)이고, 기능은 전부 켜져 있다(FPN 제외). 프리셋에는 `isp` 섹션만 둘 수 있다(다른 섹션은 오류).

### 7.1 `isp` 섹션

기본값은 설치된 SW ISP 프로파일(설치된 프로파일 → usage → `/var/lib/nexell_swisp/overrides.yaml`)에서 온다.
아래 기본은 SW ISP 0.10 공통 설정(`isp_defaults`)의 값이다. usage가 일부를 바꾼다(예: `view_low_light`, `view_high_light`는 luma 반경 4, 샤프닝 natural 1.8).
섹션마다 적은 키만 바꾼다.

| 키 | 기본 | 설명 |
|---|---|---|
| `auto_exposure` | on | 센서 노출 루프. 튜닝: `ae.target`(8비트 sRGB 1..254, 기본 118 = linear 0.18), `ae.max_exposure`(µs, 기본 16667, -1 = 최대, 0 = 기본), `ae.flicker`(0\|50\|60, 기본 60), `ae.ev`(-2..2 stop), `ae.speed`(0.25..2), `ae.roi.{x,y,w,h}`(화면 비율) |
| `auto_white_balance` | on | AWB 루프를 켠 채로 시작할지 |
| `awb` | 모듈 프로파일의 `awb_calibration` | 대신 쓸 색 캘리브레이션 파일(실행 위치 기준, 없으면 모듈 것) 또는 `off`(AWB와 CCM 끔) |
| `ccm.mode` | `on` | 색 보정 행렬. `on` = 현재 밸런스에 맞는 캘리브레이션 행렬, `off` |
| `tone.curve` / `tone.gamma` | `srgb` / 2.2 | 표시 곡선 `gamma`\|`srgb`, 감마 (0, 4] |
| `tone.lift`, `tone.contrast` | 0, 0 | 중간 톤 올리기 0..0.12, S 커브 0..1 |
| `tone.toe_sigmas` | 0.17 | 어두운 부분 toe(현재 gain의 read noise 시그마 단위) 0..1, 0 = 끔 |
| `denoise.enabled`, `denoise.strength`, `denoise.chroma_strength` | on, 1, 1.5 | luma·chroma denoise 함께 켜고 끔, 세기 0..3 |
| `denoise.luma`, `denoise.radius` | `bilateral`, 2 | luma denoise 방식 `bilateral`\|`nlm`, 반경 1..4 픽셀(센서 모드 상한으로 낮출 수 있음: 4000x3000은 1) |
| `denoise.chroma_radius`, `denoise.chroma_coarse` | 3, 2 | chroma 반경 1..4(1/4 해상도 셀), coarse 반경 0..4(16픽셀 셀, 0 = 끔) |
| `shading.strength`, `shading.gain_limit` | 1, 4.6 | 렌즈 셰이딩 보정 비율 0..4, 최대 보정 gain 1..4.6(1 = 끔) |
| `shading.high_gain_limit`, `shading.high_gain_from_x` | 4.6, 4 | 센서 gain `high_gain_from_x`(1..16)부터 상한을 이 값(1..gain_limit)까지 낮춤 |
| `sharpen.profile`, `sharpen.strength`, `sharpen.gain_floor` | `off`, 1, 0.5 | 샤프닝 `off`\|`natural`\|`crisp`, 세기 0..2, x16 gain에서 남기는 세기 비율 0.01..1 |

`ae.target`, `ae.flicker`가 범위 밖이면 프리셋을 읽지 않는다. 나머지는 SW ISP가 범위 안으로 맞추고 로그에 남긴다.
`gain*`, `exposure*`는 ISP 프리셋에서 적용하지 않는다(5.3).

이전 키는 읽되 로그에 알리고 무시한다.

| 이전 키 | 지금 |
|---|---|
| `ae.dark_ref`, `dark_slope`, `highlight_max`, `clip_limit` | 이전 노출 루프와 함께 제거 |
| `shading.enabled`, `shading.limit` | `shading.strength`(0 = 끔) 또는 `gain_limit`(1 = 끔), `shading.gain_limit` |
| `fpn.*` | FPN 보정 제거 |
| `ccm.mode: custom`, `ccm.matrix` | 받지 않음. 색 캘리브레이션 파일(`awb`)로 |

센서 black level(s5k3lu 10비트 64 LSB)은 프로파일의 `sensors/s5k3lu.yaml` 값으로 항상 뺀다.

## 8. 빌드 옵션

| 옵션 | 기본 | 뜻 |
|---|---|---|
| `CNDCAM_VIEWER_WITH_CNS` | Linux ON, Windows OFF | CNS 세션을 빌드한다. rectify, calcdepth, calibstore 가 필요하다 |
| `CNDCAM_DEMO_PROFILE` | OFF | CNS 세션이 30 프레임마다 단계별 `[timing]` 을 출력한다 |
| `CNDCAM_DEMO_PRINT_SETTINGS` | OFF | CNS 세션이 열 때 적용된 모든 설정을 출력한다 |
| `CNDCAM_VIEWER_CND_RECALIBRATION` | OFF | CND 세션의 Calibration 탭을 보인다(칩이 정렬하는 모드). `cndcam_rectify` 가 빌드에 있어야 한다 |

---

## 9. 관련 문서

- [../doc/QUICK_GUIDE.md](../doc/QUICK_GUIDE.md) — 빌드와 실행 전반
- [../doc/CALIBRATION_FORMAT.md](../doc/CALIBRATION_FORMAT.md) — 캘리브레이션 파일 형식
- [../resource/models_jetpack6.2.1/README_Model.md](../resource/models_jetpack6.2.1/README_Model.md),
  [../resource/models_jetpack7.2.2/README_Model.md](../resource/models_jetpack7.2.2/README_Model.md) — NSDNet 모델 (JetPack 6.2.1, 7.2.2)
- [../src/cndcam_depthcam/README.md](../src/cndcam_depthcam/README.md) — `IDepthCamera` / `IStereoRawSource` 와 capability 인터페이스
- [../src/cndcam_calcdepth/DESIGN.md](../src/cndcam_calcdepth/DESIGN.md) — `StereoParams` 와 `StereoPipeline`
- [../src/cndcam_imageviewer/README.md](../src/cndcam_imageviewer/README.md) — 뷰어 라이브러리
