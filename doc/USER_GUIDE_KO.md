# CNDCAM 뷰어 사용자 가이드

[English](USER_GUIDE.md) | 한국어

## 목차

- [1. 개요](#1-개요)
  - [1.1 빌드](#11-빌드)
  - [1.2 실행](#12-실행)
  - [1.3 화면 구성](#13-화면-구성)
  - [1.4 About](#14-about)
- [2. CND 세션](#2-cnd-세션)
  - [2.1 장치 선택](#21-장치-선택)
  - [2.2 Image Mode, 해상도, FPS](#22-image-mode-해상도-fps)
  - [2.3 HW Controls](#23-hw-controls)
  - [2.4 USB 2.0 연결](#24-usb-20-연결)
- [3. CNS 세션](#3-cns-세션)
  - [3.1 카메라 열기](#31-카메라-열기)
  - [3.2 Sensor Mode](#32-sensor-mode)
  - [3.3 Calibration Data Selection](#33-calibration-data-selection)
  - [3.4 Depth Engine](#34-depth-engine)
  - [3.5 HW Controls](#35-hw-controls)
  - [3.6 cndcam_config.yaml과 preset](#36-cndcam_configyaml과-preset)
  - [3.7 Image Pair](#37-image-pair)
  - [3.8 Calibration 탭](#38-calibration-탭)
  - [3.9 Log](#39-log)
  - [3.10 캡처](#310-캡처)
- [4. 공통 기능](#4-공통-기능)
  - [4.1 2D 보기](#41-2d-보기)
  - [4.2 3D 보기](#42-3d-보기)
  - [4.3 후처리와 캡처](#43-후처리와-캡처)
- [부록 A. Preset](#부록-a-preset)
  - [A.1 isp](#a1-isp)

## 1. 개요

`cndcam-viewer`는 CND, CNS 카메라를 열어 컬러, depth, 3D 포인트 클라우드를 보여주는 애플리케이션이다. 해상도, 노출,
depth 엔진 같은 설정을 바꾸며 결과를 확인하고, 영상과 depth를 파일로 저장하고, 캘리브레이션 상태를 점검할 수 있다.

카메라 종류별로 세션이 나뉜다.

| 세션 | 카메라 | depth 계산 | 실행 환경 |
|---|---|---|---|
| CND | CND100, CND110 | 카메라 칩 | Linux PC, Raspberry Pi, Windows, Jetson |
| CNS | CNS100, CNS101, 저장한 이미지 쌍 | 호스트 (SGBM, NSDNet) | Jetson |

2장과 3장은 각 세션에만 있는 기능, 4장은 두 세션에 공통인 보기와 조작.

### 1.1 빌드

[Quick Guide](QUICK_GUIDE_KO.md) 참고.

### 1.2 실행

저장소 최상위(libcndcam) 디렉토리에서 실행한다.

**Linux, Jetson**

```bash
./build/apps/cndcam-viewer
```

**Windows**

```powershell
build\apps\Release\cndcam-viewer.exe
```

| 옵션 | 설명 |
|---|---|
| --help, -h | 도움말 출력 |

시작 세션과 CNS 세션의 시작 설정, 튜닝은 [cndcam_config.yaml](#36-cndcam_configyaml과-preset)에서 설정한다.

### 1.3 화면 구성

`cndcam_config.yaml`의 `startup.session`에 정한 세션으로 시작한다. CNS 세션에서는 `startup.cns`에 지정한
설정으로 카메라가 자동으로 열린다. CND 세션에서는 Devices에서 카메라를 고르고 Apply를 눌러야 열린다. 카메라가 열린 뒤
카메라, 모드, 캘리브레이션, depth engine을 바꾸면 Apply를 눌러야 적용된다. HW Controls와 Post-Processing은 바로 적용된다.

<p align="center">
  <img src="images/user_guide/cnd_start.png" alt="CND 세션 화면" width="900">
</p>

| 영역 | 내용 |
|---|---|
| 1. Session buttons | CNS, CND 세션 선택 |
| 2. Tabs | Preview, 2D, 3D, Sparse, Calibration, Validation<br>보여줄 것이 없는 탭은 비활성 |
| 3. View | 선택한 탭의 영상과 툴바 |
| 4. Controls | 장치와 모드 선택, Apply, Capture, HW Controls, 후처리 |
| 5. Log | 센서, 처리 성능, 메모리, CPU/GPU 사용률 |
| 6. About | 버전, 시스템, 카메라 정보 창([1.4](#14-about)) |

열기에 실패하면 오른쪽 위에 "Fail"이 표시되고 이유는 터미널에 출력된다. Windows 빌드에는 CNS 세션이 없어 CNS 버튼이
비활성이다.

### 1.4 About

오른쪽 위의 About 버튼을 누르면 뷰어와 시스템, 열린 카메라의 정보를 보여준다. 문제를 보고할 때 이 정보를 함께 전달한다.
L4T, CNS 드라이버, Nexell SW ISP는 플랫폼과 빌드에 따라 표시된다.

<p align="center">
  <img src="images/user_guide/about.png" alt="About" width="900">
</p>

| 영역 | 내용 |
|---|---|
| 1. Version | 뷰어 릴리스, 빌드 시각, 커밋, 빌드 형식, 컴파일러 |
| 2. System | 플랫폼, L4T, CNS 드라이버, Nexell SW ISP, CUDA, OpenCV 버전 |
| 3. Device | 열린 카메라<br>CND: 모델, USB 시리얼, 펌웨어<br>CNS: 모델, 좌우 모듈 EEPROM의 시리얼 |
| 4. Copy | 창의 내용을 텍스트로 클립보드에 복사 |

## 2. CND 세션

CND 카메라(CND100, CND110)를 USB로 연결해 쓰는 세션. 카메라 칩이 정렬과 depth 계산을 하고, 뷰어는 카메라가 보낸
컬러와 depth를 보여준다.

### 2.1 장치 선택

Devices에서 카메라를 고르고 Apply를 누른다. 연결되지 않은 카메라는 (not connected)로 표시된다.

카메라가 열리면 창 제목에 카메라 이름과 USB 링크 속도가 표시된다.

### 2.2 Image Mode, 해상도, FPS

Image Mode, Resolution, Frame Rate를 고르고 Apply를 누르면 적용된다.

<p align="center">
  <img src="images/user_guide/cnd_mode_select.png" alt="Image Mode 선택" width="900">
</p>

| Image Mode | 2D Color | 2D Depth | 3D |
|---|---|---|---|
| L'+D | 정렬된 왼쪽 영상 | depth | 있음 |
| L'+R'+D | 정렬된 좌우 영상 | depth | 있음 |
| L+R | 정렬 전 좌우 영상 | 없음 | 없음 |

스테레오 정렬(rectification)은 렌즈 왜곡을 보정하고 좌우 영상의 대응점이 같은 행(epipolar line)에 오도록 영상을 변환하는 과정이다.

모드별 해상도와 FPS는 [README](../readme.md#resolution-and-frame-rate) 참고. CND 세션에서는 Preview 탭이 비활성이다.

<p align="center">
  <img src="images/user_guide/cnd_mode_lrd.png" alt="L'+R'+D" width="900"><br>
  L'+R'+D
</p>

<p align="center">
  <img src="images/user_guide/cnd_mode_lr.png" alt="L+R" width="900"><br>
  L+R
</p>

L+R의 HW Controls는 다른 모드와 같고, Power Line만 없다.

### 2.3 HW Controls

Color > HW Controls > Sensor Options. 장치가 지원하는 항목만 표시된다.

<p align="center">
  <img src="images/user_guide/cnd_hw_controls.png" alt="HW Controls" width="900">
</p>

| 항목 | 설명 |
|---|---|
| Auto Exposure | 자동 노출<br>켜져 있는 동안 카메라가 Exposure, Gain을 조절하고, 슬라이더는 그 값을 보여줌 |
| Exposure(us) | 노출 시간(µs)<br>좌우 센서에 같은 값 |
| Gain | 센서 게인, x1–x64<br>표시값 100이 x1<br>스트림 시작 후 1초 정도 뒤에 표시됨 |
| Auto White Balance | 자동 화이트밸런스<br>끄면 White Balance(K) 조절 |
| Power Line | 조명 깜빡임 제거 주파수<br>Disabled, 50Hz, 60Hz, Auto |

### 2.4 USB 2.0 연결

USB 2.0에 연결하면 창 제목에 USB 2.0 High-Speed (480 Mb/s)가 표시되고, Image Mode는 L'+D만 선택할 수 있다.
컬러는 MJPG로 전송된다.

<p align="center">
  <img src="images/user_guide/cnd_usb20_modes.png" alt="USB 2.0 연결" width="900">
</p>

| Resolution | FPS |
|---|---|
| 1280x960 | 3 |
| 1280x720 | 5 |
| 640x480 | 15 |

## 3. CNS 세션

CNS 카메라(CNS100, CNS101)를 GMSL로 연결해 쓰는 세션. 카메라는 좌우 영상만 보내고, Jetson에서 ISP, 정렬, depth 계산을
한다. 저장한 좌우 영상으로도 depth를 계산할 수 있다.

오른쪽 위의 CNS를 눌러 전환한다. Jetson에 [nv_s5k3lu 드라이버](../resource/driver/tools/BUILD_GUIDE.md)와 Nexell SW ISP 패키지([Quick Guide 4.4](QUICK_GUIDE_KO.md#44-nexell-sw-isp-설치-cns용))가 설치되어 있어야 한다.

### 3.1 카메라 열기

<p align="center">
  <img src="images/user_guide/cns_panel.png" alt="CNS 세션 Controls" width="900">
</p>

| 항목 | 설정 |
|---|---|
| 1. Source | 입력 선택<br>카메라 영상을 쓰려면 Device, 저장한 좌우 영상 파일을 쓰려면 Image Pair ([3.7](#37-image-pair)) |
| 2. Left Camera, Right Camera | 왼쪽, 오른쪽 카메라의 장치<br>장치는 카메라 포트로 정해진다: 왼쪽 `/dev/video101`, 오른쪽 `/dev/video100` ([Quick Guide 2.2](QUICK_GUIDE_KO.md#22-cns-카메라)) |
| 3. ISP Usage | SW ISP usage 프로파일. Apply를 누르면 카메라를 다시 열며 적용<br>목록: 모듈 프로파일 옆 `usage/`의 파일([3.6](#36-cndcam_configyaml과-preset)), 그다음 `/var/lib/nexell_swisp/usage`의 사용자 파일("(user)")<br>처음에는 모듈 프로파일이 지정한 것(`view_low_light`)이 선택됨<br>바꾸면 ISP 설정이 그 프로파일의 값에서 다시 시작 |
| 4. Sensor Mode, Capture FPS | 해상도와 FPS ([3.2](#32-sensor-mode)) |
| 5. Calibration | EEPROM 또는 File ([3.3](#33-calibration-data-selection)) |
| 6. Depth Engine | SGBM 또는 NSDNet ([3.4](#34-depth-engine)) |

CNS 세션을 선택하면 Apply를 누르지 않아도 `cndcam_config.yaml`의 `startup.cns`에 지정한 설정으로 카메라가 열린다
([3.6](#36-cndcam_configyaml과-preset)). `startup.cns.auto_apply`가 0이면 Apply를 눌러야 열린다. 패널에서 바꾼
설정은 Apply를 눌러야 적용된다.

ISP Usage 목록에는 `usage/`와 `/var/lib/nexell_swisp/usage`의 프로파일이 나오고, 처음에는 모듈이 지정한 것(`view_low_light`)이 선택되어 있다.

<p align="center">
  <img src="images/user_guide/cns_isp_usage.png" alt="ISP Usage" width="900">
</p>

Preview는 좌우 영상을 정렬 없이 보여준다. 렌즈 왜곡 보정은 적용된다. Preview 동안에는 정렬과 depth 계산을 하지 않는다.

<p align="center">
  <img src="images/user_guide/cns_preview.png" alt="Preview" width="900">
</p>

### 3.2 Sensor Mode

Sensor Mode 목록은 해상도만 보여준다. 2D, 3D, Calibration 탭에서는 depth를 계산할 수 있는 해상도만 목록에 나온다. Preview 탭에서는 모든 해상도가 나온다.

| 탭 | 해상도 |
|---|---|
| Preview | 4000x3000, 2000x1500, 1920x1440, 1920x1080, 1280x960, 1280x720, 640x480 |
| 2D, 3D, Calibration | 2000x1500, 1920x1440, 1920x1080, 1280x960 |

2D, 3D, Calibration 탭의 목록은 `cndcam_config.yaml`의 NSDNet engine 목록([3.4](#34-depth-engine))으로 정해지고, SGBM에서도 같다.
4000x3000을 제외한 해상도는 2000x1500 영상의 가운데를 잘라낸 영상이다.

### 3.3 Calibration Data Selection

<p align="center">
  <img src="images/user_guide/cns_calibration_file.png" alt="Calibration File" width="900">
</p>

| Calibration | 사용하는 캘리브레이션 |
|---|---|
| EEPROM (기본) | 카메라 모듈의 EEPROM<br>없으면 Apply가 실패한다 |
| File | Calibration File의 YAML<br>Browse로 고른다 |

- 모듈 EEPROM에 캘리브레이션이 없거나 예전 형식이면 Apply가 실패하고 카메라는 열리지 않는다. 이유는 터미널에 "Calibration: ..."으로 출력된다. 모듈에 캘리브레이션을 기록하거나, Calibration을 File로 바꾸고 파일을 고른다.
- 사용한 캘리브레이션은 열 때마다 터미널에 "[CNS] Calibration ..."으로 출력된다.
- 캘리브레이션에 열려는 해상도의 모드가 없으면 Preview만 보이고 2D, 3D는 갱신되지 않는다.

### 3.4 Depth Engine

두 engine 모두 disparity를 계산하고, 뷰어는 이를 depth로 변환해 보여준다.

| Depth Engine | 처리 | engine 파일 |
|---|---|---|
| NSDNet | GPU (TensorRT) | cndcam_config.yaml이 baseline과 해상도로 선택 |
| SGBM | CPU | 없음 |

#### NSDNet

NSDNet은 정렬된 좌우 영상에서 disparity를 추정하는 딥러닝 스테레오 매칭 모델이다. Jetson GPU에서 TensorRT engine으로
실행한다.

**engine 선택**

engine은 baseline별로 따로 학습돼 있고, 입력 크기마다 파일이 따로 있다. `cndcam_config.yaml`에 baseline과 카메라 해상도별로
engine 파일을 등록해 두면, 카메라를 열 때 뷰어가 캘리브레이션의 baseline(CNS100 60 mm, CNS101 20 mm)과 카메라 해상도에
맞는 engine을 골라 사용한다. 맞는 engine이 없으면 카메라는 열리지만 2D, 3D는 갱신되지 않고 "Fail"이 표시된다.

`resource/models/`에 있는 engine과 각 engine을 쓸 수 있는 카메라 해상도는 다음과 같다. `resource/models/`는 Linux 빌드가
보드의 JetPack에 맞춰 `resource/models_jetpack6.2.1/` 또는 `resource/models_jetpack7.2.2/`로 거는 링크다. `baseline20`과 `baseline60`이 같은
구성이고, 파일 이름은 `nsdnet_baseline<B>_<W>x<H>_<variant>_base2_fp16_<version>.engine`.

<table>
  <tr><th>engine</th><th>카메라 해상도</th></tr>
  <tr><td>960x720_large v1.0</td><td rowspan="2">2000x1500, 1920x1440</td></tr>
  <tr><td>960x720_normal v1.0</td></tr>
  <tr><td>960x540_large v1.0</td><td rowspan="2">1920x1080</td></tr>
  <tr><td>960x540_normal v1.0</td></tr>
  <tr><td>640x480_small v1.0</td><td rowspan="2">1280x960</td></tr>
  <tr><td>640x480_nano v1.0</td></tr>
</table>

다른 engine을 쓰려면 `cndcam_config.yaml`의 경로를 바꾼다([3.6](#36-cndcam_configyaml과-preset)). 모델별 정확도, 속도,
선택 기준은 [README_Model](../resource/models_jetpack6.2.1/README_Model.md) 참고.

**필터**

depth engine은 NSDNet 결과에 필터를 적용하지 않는다. 흔들림을 줄이려면 Depth > Post-Processing
([4.3](#43-후처리와-캡처))의 Temporal 등을 쓴다.

#### SGBM

SGBM(Semi-Global Block Matching)은 정렬된 좌우 영상에서 블록 단위로 대응점을 찾아 disparity를 계산하는 알고리즘이다.
CPU에서 OpenCV로 실행한다.

engine 파일이 필요 없다. 매칭 설정은 Controls 패널에서 정한다. Depth Engine이 SGBM이면 그 아래에 다음 항목이
나타나고, Apply를 누르면 적용된다. depth 필터는 Depth > Post-Processing([4.3](#43-후처리와-캡처))에서 설정한다.

<p align="center">
  <img src="images/user_guide/cns_sgbm.png" alt="SGBM" width="900">
</p>

| 항목 | 값(굵게: 기본) | 설명 |
|---|---|---|
| SGBM Mode | **3way**, hh4, sgbm | 매칭 비용을 모으는 방법<br>3way: 빠름<br>hh4: 4방향<br>sgbm: 5방향 |
| SGBM Downscale | **1**, 0.5 | 계산 해상도 배율<br>0.5: 절반 해상도로 계산하고 원래 해상도로 복원 |
| Uniqueness Ratio | 5, **10**, 12, 15 | 최선 매칭이 두 번째보다 이 비율(%)만큼 좋아야 함<br>클수록 모호한 매칭을 버림 |
| Disp12 Max Diff | off, **1**, 2, 4 | 좌우 일관성 허용 오차(px) |
| WLS | **On**, Off | WLS disparity 보정(매칭 1회 추가) |
| WLS Lambda | 4000, **8000**, 9000, 16000 | WLS 평활 강도(WLS On일 때 표시)<br>클수록 매끄럽지만 세부가 뭉개짐 |
| WLS Sigma | 1.0, **1.5**, 1.6, 2.0 | 컬러 경계 민감도(WLS On일 때 표시) |

SGBM은 빌드에 GPU 경로(OpenCV CUDA 빌드와 opencv_contrib의 `cudastereo` 모듈)가 있으면 GPU에서, 없으면 CPU에서
돈다. 따로 고르는 설정은 없다. GPU의 SGBM은 다른 매처(census 비용)다. 3way와 hh4는 4방향, sgbm은 8방향으로 돌고, disparity 탐색은
0–128이며, WLS가 없어 WLS 항목은 숨겨진다. SGBM Downscale 1에서 1920x1440 이상이면 8방향이 GPU 매처의 버퍼에 들어가지 않아
sgbm도 4방향으로 돌고, 로그에 `8-path SGBM cannot match ...`가 나온다.

나머지 매칭 값은 고정이다: disparity 탐색 0–96, block 5, speckle window 100·range 32, pre-filter cap 63, 왼쪽 무효 띠
잘라냄, 신뢰도 임계값 없음.

### 3.5 HW Controls

Color > HW Controls > Sensor Options. 노출과 게인을 좌우 센서별로 조절한다.

<p align="center">
  <img src="images/user_guide/cns_hw_controls.png" alt="HW Controls" width="900">
</p>

| 항목 | 설명 |
|---|---|
| Auto Exposure | 자동 노출<br>끄면 Exposure, Gain 조절 |
| Exposure(us) L, R | 좌우 센서 노출 시간(µs) |
| Gain L, R | 좌우 센서 게인 |
| Auto White Balance | 자동 화이트밸런스 |

### 3.6 cndcam_config.yaml과 preset

뷰어는 다음 중 처음 찾은 파일을 읽는다: `--config <파일>`로 지정한 파일, 환경변수 `CNDCAM_CONFIG`의 파일, 실행 파일이 있는 폴더의 `cndcam_config.yaml`, 그리고 설치된 뷰어면 `<prefix>/etc/cndcam/cndcam_config.yaml`, 빌드 폴더의 뷰어면 `apps/config/cndcam_config.yaml`.
이 파일에서 뷰어의 시작 설정과 NSDNet engine, ISP preset 파일의 경로를 지정한다.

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
      width: 1920
      height: 1080
      fps: 30
      auto_apply: 1
  depth_engines:
    nsdnet:
      engines: ...
```

<table>
  <tr><th>섹션</th><th>키</th><th>범위</th><th>기본값</th><th>설명</th></tr>
  <tr><td>startup</td><td>session</td><td>cns, cnd</td><td>cns</td><td>시작 세션</td></tr>
  <tr><td rowspan="5">startup.cns</td><td>left_camera, right_camera</td><td>-1 이상</td><td>101, 100</td><td>왼쪽, 오른쪽 장치 번호(/dev/videoN의 N)<br>-1은 선택 안 함<br>둘은 서로 다른 장치여야 함</td></tr>
  <tr><td>depth_engine</td><td>nsdnet, sgbm</td><td>nsdnet</td><td>시작 Depth Engine</td></tr>
  <tr><td>width, height, fps</td><td>Sensor Mode, Capture FPS 목록의 값</td><td>1920, 1080, 30</td><td>시작 해상도와 FPS</td></tr>
  <tr><td>sensor_mode</td><td>auto</td><td>auto</td><td>width, height, fps로 정해짐<br>생략 가능</td></tr>
  <tr><td>auto_apply</td><td>0, 1</td><td>1</td><td>1: CNS 세션을 선택하면 연다(left_camera와 right_camera가 모두 지정되어야 함)<br>0: Apply를 누를 때 연다</td></tr>
  <tr><td rowspan="3">depth_engines.nsdnet</td><td>engines[].baseline_mm</td><td>20, 60 (mm)</td><td>60, 20</td><td>engine 그룹의 baseline<br>캘리브레이션의 baseline에서 가장 가까운 그룹(±15 mm 안)을 사용</td></tr>
  <tr><td>engines[].sizes[].width, height</td><td>3.4 engine 표의 해상도</td><td>2000x1500, 1920x1440, 1920x1080, 1280x960</td><td>engine을 사용할 카메라 해상도</td></tr>
  <tr><td>engines[].sizes[].file</td><td>파일 경로</td><td>3.4의 v1.0 large, small engine</td><td>그 해상도에 사용할 engine 파일</td></tr>
  <tr><td rowspan="2">isp_presets[]</td><td>baseline_mm</td><td>20, 60 (mm)</td><td>없음</td><td>항목의 baseline<br>캘리브레이션의 baseline에서 가장 가까운 항목(±15 mm 안)을 사용</td></tr>
  <tr><td>file</td><td>파일 경로</td><td>없음</td><td>적용할 ISP preset 파일</td></tr>
</table>

- 경로는 `cndcam_config.yaml`이 있는 폴더 기준.
- 빈 값(`""`, `[]`)은 지정 안 함. 없는 `startup` 키는 기본값을 사용한다.
- 모르는 키는 오류다. 이전 버전의 `cndcam_config.yaml`에 `depth_engines.sgbm`, `depth_engines.nsdnet` 아래 `preset`, `isp_module_profile`이 있으면 지운다. SGBM은 이제 Controls 패널에서 정하고([3.4](#34-depth-engine)), ISP는 항상 설치된 모듈 프로파일을 쓴다.

**preset 파일**

`isp_presets`에는 ISP preset 파일을 지정한다. ISP preset은 기본 제공하지 않는다(ISP 튜닝은 모듈 프로파일 몫). 필요하면 `isp` 섹션을 적은 파일을 직접 만든다. 이 파일들은 경로를 지정해야 적용된다. 경로가 비어 있으면(`""`, `[]`)
preset을 적용하지 않고 코드의 default 값으로 동작한다.

노출과 게인은 preset으로 정하지 않고 HW Controls로 조절한다. preset 파일의 키는 [부록 A](#부록-a-preset) 참고.

**engine 파일**

`depth_engines.nsdnet.engines`에는 baseline, 카메라 해상도별로 engine 파일을 지정한다. 사용할 수 있는 engine은
[3.4](#34-depth-engine) 참고. 다음은 CNS101의 1920x1080에 960x540_normal engine을 지정한 예다.

```yaml
      engines:
        - baseline_mm: 20       # CNS101
          sizes:
            - { width: 1920, height: 1080, file: "../../resource/models/nsdnet_baseline20_960x540_normal_base2_fp16_v1.0.engine" }
```

**변경 적용**

- `startup`을 고치면 뷰어를 다시 실행해야 적용된다.
- `depth_engines`, `isp_presets`를 고치면 CND 세션을 선택했다가 CNS 세션을 다시 선택해야 적용된다.
- `cndcam_config.yaml`이 가리키는 preset 파일의 내용을 고쳤으면 Apply를 누르면 적용된다.

### 3.7 Image Pair

저장한 좌우 영상을 depth 계산에 넣는다. Source를 Image Pair로 바꾼다.

<p align="center">
  <img src="images/user_guide/cns_image_pair.png" alt="Image Pair" width="900">
</p>

| 항목 | 설정 |
|---|---|
| Left Image, Right Image | 좌우 영상<br>Browse로 고른다(png, jpg, bmp, tif) |
| Calibration File | 그 영상을 찍은 카메라의 캘리브레이션 YAML<br>필수 |
| Input Stage | Before Rectify(기본): Preview에서 PNG로 저장한 영상<br>정렬 후 depth 계산<br>After Rectify: 정렬된 영상<br>바로 depth 계산 |

- 영상 크기는 캘리브레이션의 입력 크기와 같아야 한다. 자동 리사이즈는 없다.
- After Rectify는 입력과 출력 크기가 같은 캘리브레이션 모드만 사용할 수 있다.
- RAW 영상은 넣을 수 없다.

### 3.8 Calibration 탭

Calibration 탭을 누르면 정렬된 좌우 영상과 캘리브레이션 상태를 보여준다.

<p align="center">
  <img src="images/user_guide/cns_calibration.png" alt="Calibration 탭" width="900">
</p>

| 항목 | 내용 |
|---|---|
| 1. Lines | 카메라 틀어짐을 확인하는 가로선<br>좌우 영상의 같은 점이 같은 선 위에 있어야 함<br>8, 16, 32 rows로 간격 선택<br>마우스 위치는 노란 선과 행 번호로 표시 |
| 2. Calibration | 지금 사용 중인 캘리브레이션<br>모듈 시리얼과 캘리브레이션 날짜로 어느 캘리브레이션인지 확인<br>센서에서 읽는 영역, 정렬 후 영상 크기, 초점거리(px), baseline(mm)도 표시 |
| 3. Row error | 좌우 영상에서 같은 점의 높이 차이(px)<br>0에 가까울수록 틀어짐이 적음<br>median(중간값), p95(상위 5% 경계), rms로 표시 |
| 4. QC rows | Row error를 출하 검사 기준(median 0.27, p95 0.75, 가장자리 p95 0.9 px)과 비교한 참고 판정<br>기준 안이면 PASS, 넘으면 FAIL |
| 5. Recalibrate [R] | 보정값을 구해 적용<br>Row error가 줄어들 때만 유지 |

QC rows는 장면의 특징점으로 측정한 참고값이라, 캘리브레이션에 문제가 없어도 장면에 따라 FAIL이 나올 수 있다. FAIL만으로
Recalibrate할 필요는 없다. Recalibrate는 다음과 같을 때 한다.

- depth가 이전보다 눈에 띄게 나빠졌다. 구멍이 늘거나 거리가 맞지 않는다.
- 카메라에 충격이 있었거나 다시 장착한 뒤, Row error의 median이 기준(0.27 px)보다 크게 높다.

Recalibrate는 캘리브레이션을 새로 하는 기능이 아니다. 이 카메라의 캘리브레이션을 기준으로, 그 뒤에 생긴 작은 틀어짐만 보정한다.
캘리브레이션이 없거나 다른 개체의 값이면 먼저 ChArUco 보드로 캘리브레이션을 해야 한다.

Recalibrate를 누르면 장면에서 좌우 대응점을 모아 보정값을 구하고 바로 적용한다. 결과는 1에 표시되고, 저장은 2에서 한다.

<p align="center">
  <img src="images/user_guide/cns_recalibration.png" alt="Recalibrate 결과" width="900">
</p>

**1. Recalibrate 결과**

| 항목 | 내용 |
|---|---|
| row error gate | 보정 후 row error의 판정<br>QC rows와 같은 기준 |
| Result | 보정 전후 row error, 보정한 양(pitch: 위아래 기울기, roll: 회전, vscale: 세로 배율) |
| Correction ON/OFF [T] | 보정을 켜고 끄며 비교 |

- 보정 후 row error가 줄지 않으면 보정을 버리고 "the correction did not help"를 표시한다.
- 대응점이 부족하면 보정값을 구하지 못한다. 무늬가 많은 장면을 비추고 다시 누른다.
- roll, vscale은 영상 가장자리에서 0.1 px 이상 움직일 때만 적용한다. 그보다 작으면 결과에 "roll too small to apply", "vscale too small to apply"가 표시된다.
- row error gate가 FAIL이어도 보정은 적용된 상태이고 저장할 수 있다. 판정은 장면의 특징점으로 하므로 화면 가장자리에
  무늬가 적으면 FAIL이 나오기 쉽다. 가장자리까지 무늬가 있는 장면에서 다시 하면 좋아질 수 있다.

**2. Store**

보정은 바로 정렬과 depth 계산에 적용된다. 저장하지 않으면 스트림을 닫을 때 사라진다.

<table>
  <tr><th>항목</th><th>선택</th><th>내용</th></tr>
  <tr><td rowspan="2">저장 형식</td><td>correction block (format 2)</td><td>원래 값을 두고 보정값을 따로 저장<br>이전 버전 프로그램은 읽지 못함</td></tr>
  <tr><td>fold into R2 (format 1)</td><td>보정값을 원래 값에 합쳐 저장<br>이전 버전 프로그램도 읽음</td></tr>
  <tr><td rowspan="2">저장 위치</td><td>module EEPROM</td><td>카메라 EEPROM에 저장<br>기존 내용은 작업 디렉토리에 백업됨</td></tr>
  <tr><td>calibration file</td><td>스트림을 연 캘리브레이션 YAML의 경로를 입력<br>같은 폴더에 새 파일로 저장</td></tr>
  <tr><td>Save to calibration</td><td>-</td><td>저장<br>Correction이 ON일 때만 가능</td></tr>
</table>

### 3.9 Log

화면 아래 Log에는 [4.1](#41-2d-보기)의 항목에 더해 CNS 세션의 처리 시간과 메모리가 표시된다. Framerate가 Capture FPS보다
낮을 때 어느 단계에서 시간이 걸리는지 확인할 때 사용한다.

| 항목 | 내용 |
|---|---|
| Performance | 한 프레임의 처리 시간(ms)<br>Total과 단계별 ISP, Rectify, Depth<br>Preview 탭에서는 Total, ISP만 표시 |
| Memory Usage | Source, Rectify, Depth, Viewer가 사용하는 메모리(MB)<br>TensorRT가 사용하는 메모리는 포함하지 않음 |

### 3.10 캡처

Save Frame을 누르면 옆의 숫자만큼 연속된 프레임을 이미지 파일로 저장한다. CNS 세션에서는 선택한 탭에 따라 저장하는 이미지가 다르다. depth 저장과 저장 위치는
[4.3](#43-후처리와-캡처) 참고.

| 탭 | Save Frame Eye | 저장하는 이미지 |
|---|---|---|
| Preview | L, R, L+R | 정렬하지 않은 좌우 이미지 |
| 2D | L' 또는 R' | 정렬 기준 영상<br>목록에 하나만 나옴 |

Source가 Device이면 Preview 탭에서 Save Format으로 PNG와 RAW 중 하나를 고른다. RAW는 ISP를 거치기 전의 센서 원본(Bayer) 데이터다. PNG로 저장한
좌우 이미지는 [3.7](#37-image-pair)의 Image Pair 입력으로 사용할 수 있다.

## 4. 공통 기능

화면 구성과 조작은 두 세션이 같다. 이 장의 캡처는 따로 표시하지 않으면 CND 세션과 CND110.

### 4.1 2D 보기

CND 세션은 2D 탭으로 시작한다.

<p align="center">
  <img src="images/user_guide/common_2d.png" alt="2D 보기" width="900">
</p>

| 영역 | 내용 |
|---|---|
| 2D Color | 컬러 영상 |
| 2D Depth | depth 영상<br>마우스를 올리면 그 픽셀의 depth(Z) 표시 |
| Log | 센서 FPS, 해상도, 픽셀 포맷, 처리 성능, 메모리, CPU/GPU 사용률 |

2D 화면 위의 툴바에는 다음 항목이 있다.

| 항목 | 동작 |
|---|---|
| Pause | 영상 정지와 재개 |
| Grid | 2D Color 위에 격자 표시<br>2x2, 3x3, 4x4 |

<p align="center">
  <img src="images/user_guide/common_grid.png" alt="Grid 2x2" width="900"><br>
  Grid 2x2
</p>

#### Sparse 탭

CND 세션의 Sparse 탭은 모듈의 depth를 dense와 sparse 사이에서 전환한다. 기본값인 dense는 조밀한 depth를 낸다. sparse는 모듈의 신뢰도 검사를
통과하지 못한 픽셀을 0으로 비운다.
탭에는 depth 영상 위에 조절 항목이 나온다.

<p align="center">
  <img src="images/user_guide/cnd_sparse.png" alt="Sparse 탭" width="900">
</p>

| 항목 | 동작 |
|---|---|
| 1. 슬라이더 | DEPTH_LRCHECK_DIFF, SGBM_SAD_THD, SGBM_SAD_RATIO, TEXT_LMT, TEXT_PGAIN, TEXT_NGAIN, SPARSE_THD<br>검사를 얼마나 엄격하게 할지. 바로 적용되며 Enable이 켜져 있을 때만 움직인다 |
| 2. Enable | sparse를 켠다. 끄면 dense로 돌아간다 |
| 3. Reset | 저장한 값으로, 저장한 값이 없으면 기본값으로 되돌린다 |
| 4. Save | 슬라이더 값을 `cndcam_config.yaml` 옆의 `cndcam_sparse_mode.yaml`에 저장한다 |
| 5. Factory Reset | 카메라의 기본값으로 되돌리고 `cndcam_sparse_mode.yaml`을 지운다. 다른 값을 남기려면 이후에 Save를 누른다 |

Enable을 켜면 저장한 슬라이더 값을, 저장한 값이 없으면 기본값을 적용한다. 설정은 모드를 바꿔도 유지되고 장치를 닫을 때까지 간다. 다시 열면 dense로 시작한다. depth가 있는 모드에서만
쓸 수 있고, 그 밖에는 지원하지 않는다는 문구가 나온다.

#### Validation 탭

Validation 탭은 화면 가운데 영역(노란 사각형)의 depth 품질을 매 프레임 보여준다. 영역 크기는 툴바의 ROI에서 고른다. 가로와 세로를
각각 20, 40, 60, 80%로 줄인 크기다(기본 20%). 화면을 드래그하면 영역이 옮겨지고 화면 밖으로는 나가지 않는다. Center를 누르면 가운데로
돌아온다. 크기를 바꿔도 위치는 그대로다. 해상도나 모드가 바뀌면 같은 비율, 같은 상대 위치로 다시 잡는다. 영역을 옮기거나 크기를 바꾸면
값을 처음부터 다시 계산한다. 툴바의 GT 칸에 카메라에서 평평한 대상까지의
실제 거리(m)를 넣으면 바로 계산을 시작한다. 대상은 [화이트 노이즈 차트](images/user_guide/white_noise_chart.png)(A4, 300 dpi)를 프린트해 평평한 판에 붙여 만든다. 카메라 정면에서 차트가
가운데 영역을 꽉 채우게 놓고 잰다.

<p align="center">
  <img src="images/user_guide/cns_validation.png" alt="Validation 탭" width="900">
</p>

| 영역 | 내용 |
|---|---|
| 1. 툴바 | GT: 대상까지의 실제 거리(m)<br>ROI: 사각형 크기<br>Center: 사각형을 가운데로 되돌림 |
| 2. 결과 | 아래 표의 값 |
| 3. 측정 영역 | 화면 가운데의 노란 사각형 |

| 항목 | 뜻 |
|---|---|
| ROI | 고른 비율, 영역의 픽셀 크기, 그리고 `center` 또는 중심의 픽셀 좌표 |
| Fill rate | 영역 안에서 depth가 있는 픽셀 비율 |
| Z accuracy (median) | (측정 - GT)의 중앙값 / GT. +면 실제보다 멀게 잰다 |
| Z accuracy (MAE) | \|측정 - GT\|의 평균 / GT. 방향과 상관없이 평균적으로 얼마나 틀리는지(항상 +) |
| Spatial noise | (측정 - GT)의 RMS / GT |
| Temporal noise | 픽셀마다 자기 평균에서 흔들린 정도의 RMS / GT. 10프레임마다 갱신 |
| Module temperature | 카메라 모듈 온도(C), 1초마다 읽음. 센서가 없거나(CNS ES 보드) 읽기에 실패하면 `-`. depth가 없어도 보임 |

오차는 상하위 0.5%를 버리고 계산한다. Fill rate가 95% 미만이면 두 노이즈는 N/A로 나온다. GT가 없으면 Fill rate만 나온다.

### 4.2 3D 보기

3D 탭을 누르면 포인트 클라우드로 바뀐다.

| 항목 | 동작 |
|---|---|
| Pause | 포인트 클라우드 정지와 재개 |
| Reset | 시점 초기화 |
| Diffuse | 조명 음영 |
| Measure | 거리 측정 모드<br>아래 거리 측정 참고 |
| Color / Depth | 포인트 클라우드의 색<br>컬러 영상의 색 또는 거리별 색<br>아래 Color / Depth 참고 |

포인트 클라우드 위에서 마우스로 다음과 같이 조작한다.

| 마우스 | 동작 |
|---|---|
| 왼쪽 드래그 | 회전 |
| 오른쪽 드래그 | 이동 |
| 휠 | 확대·축소 |
| 올리기 | 그 점의 depth(Z) |

#### Color / Depth

<p align="center">
  <img src="images/user_guide/common_3d.png" alt="3D 보기" width="900"><br>
  CND 세션, Color
</p>

<p align="center">
  <img src="images/user_guide/cns_3d.png" alt="CNS 세션 3D 보기" width="900"><br>
  CNS 세션, Depth
</p>

#### 거리 측정

3D 보기에서 Measure를 켜고 두 점을 왼쪽 클릭하면 두 점 사이 거리를 표시한다. 오른쪽 클릭이나 Clear measure로 지운다.
Measure가 켜져 있는 동안 드래그 회전과 이동은 동작하지 않는다. 휠 확대·축소는 그대로.

<p align="center">
  <img src="images/user_guide/common_measure.png" alt="Measure" width="900">
</p>

### 4.3 후처리와 캡처

후처리(Post-Processing)는 화면에 표시하는 color와 depth에 적용하는 필터다. 해상도를 줄이거나, 범위 밖 depth를 지우거나,
depth를 매끄럽게 하거나, 구멍을 메우거나, 시간에 따라 안정시킨다. 화면 표시에만 적용된다.
캡처(Capture)는 프레임을 파일로 저장한다.

<p align="center">
  <img src="images/user_guide/common_depth_filters.png" alt="Controls 패널을 펼친 상태" width="900">
</p>

**Color > Post-Processing**

컬러 영상에 적용하는 후처리.

| 항목 | 효과 | 설정 |
|---|---|---|
| Decimation | 해상도 축소 | Magnitude<br>2, 3, 4: 가로, 세로를 1/N로 축소 |

**Depth > Post-Processing**

depth에 적용하는 후처리.

depth 필터는 disparity에서 동작한다. 카메라의 초점거리와 baseline으로 depth를 disparity로 바꿔 px 단위로 필터를 걸고
다시 depth로 되돌린다. baseline을 알려 주지 않는 카메라에서는 depth 필터가 꺼지고, 패널에 그렇게 표시된다.

| 항목 | 효과 | 설정 |
|---|---|---|
| Decimation | 해상도 축소 | Magnitude<br>2, 3, 4: 가로, 세로를 1/N로 축소 |
| Threshold | 범위 밖 depth 제거 | Min(m), Max(m)<br>0–20: 이 범위 밖 depth를 무효로 함 |
| Spatial | 면은 매끄럽게, 깊이 경계는 유지 | Iterations<br>1–5<br>Sigma (px)<br>이보다 훨씬 큰 차이는 경계로 봄<br>Lambda<br>0.05–0.25: 한 번에 움직이는 크기 |
| Hole Fill | 짧은 구멍을 행 방향, 이어서 열 방향으로 채움 | Max side diff (px)<br>양쪽 차이가 이 값 이하면 매끄럽게 잇고, 넘으면 먼 쪽 값으로 채움<br>Max width<br>채울 최대 길이(기본 16), 0: 제한 없음(가로 줄무늬가 생길 수 있음)<br>NSDNet 엔진에서는 구멍이 없어 회색으로 비활성됨 |
| Temporal | 프레임 간 흔들림 감소 | Alpha<br>0.05–1: 현재 프레임의 가중치, 낮을수록 안정적이지만 움직임이 늦게 반영됨<br>Reset (px)<br>이 값 이상 바뀌면 움직임으로 보고 섞지 않음(기본 2, 크게 하면 움직이는 물체 뒤에 잔상이 남음)<br>Hold holes (frames)<br>무효가 된 픽셀이 마지막 값을 유지하는 프레임 수 |

- 후처리 설정은 2D와 3D가 따로 가진다. 항목 이름이 보기에 따라 Post-Processing (2D), Post-Processing (3D)로 바뀐다.
- 필터는 모든 카메라와 depth engine(CND, NSDNet, SGBM)에 똑같이 적용된다. CNS의 3D에서는 Point Cloud Filters도 함께 쓸 수 있다.
- 3D 화면 아래 줄에는 점 수가 표시된다.

**Capture**

컬러 이미지와 depth를 파일로 저장한다. 버튼을 누른 뒤 들어오는 프레임을 저장하므로, Pause 중에도 멈춘 화면이 아니라 새 프레임이
저장된다. 파일은 뷰어를 실행한 디렉토리 아래 `capture/` 폴더에 생긴다. 저장소
최상위에서 실행했다면 `libcndcam/capture/`다.

| 항목 | 설명 |
|---|---|
| Save Frame | 컬러 이미지를 파일로 저장<br>이름이 비면 frame_&lt;time&gt;_&lt;eye&gt;<br>CNS 세션은 [3.10](#310-캡처) 참고 |
| Depth Format | RAW: 헤더 없는 uint16 little-endian<br>CSV: Z 값의 표<br>단위는 함께 저장되는 .meta.txt 참고<br>0은 무효 |
| Save Depth | depth를 파일로 저장<br>이름이 비면 frame_&lt;time&gt;_depth_&lt;W&gt;x&lt;H&gt; |
| 숫자, -, + | 한 번 누를 때 저장할 연속 프레임 수 |

- 이름에 절대 경로를 적으면 `capture/` 대신 그 경로에 저장한다. 같은 이름의 파일은 덮어쓴다.
- 저장되는 depth에는 뷰어의 Post-Processing이 반영되지 않는다. CND 세션은 카메라가 보낸 depth를 저장한다.

## 부록 A. Preset

preset 파일은 ISP 설정 값을 적은 YAML 파일이다. 경로는 `cndcam_config.yaml`([3.6](#36-cndcam_configyaml과-preset))의
`isp_presets`에 baseline별로 지정한다. 경로를 지정하지 않으면 코드의 default 값으로 동작한다.

```yaml
# cndcam_config.yaml
cndcam_viewer_config:
  isp_presets:
    - { baseline_mm: 20, file: "my_isp_20.yaml" }
    - { baseline_mm: 60, file: "my_isp_60.yaml" }
```

preset 파일은 최상위 `cndcam_preset` 아래에 섹션을 두고, 바꿀 키만 적는다. 적지 않은 키는 default 값을 사용하고, 모르는 키가
있으면 오류가 난다. on, off 값에는 1, 0도 사용할 수 있다.

다음은 preset 파일 예제다.

```yaml
# my_isp_20.yaml
%YAML:1.0
---
cndcam_preset:
   isp:
      auto_white_balance: off
      ae:
         flicker: 50
```

아래는 `isp` 섹션에 적을 수 있는 키다.

### A.1 isp

ISP 설정. 기본 제공 파일은 없다. ISP 튜닝은 SW ISP와 함께 설치된 모듈 프로파일(`/var/lib/nexell_swisp/overrides.yaml`이 있으면 그 위에 덮인다) 몫이고, 바꾸고 싶은 키만 `isp` 섹션에 적은 파일을 만들어 `isp_presets`로 지정한다.

| 키 | 설정 값 | 설명 |
|---|---|---|
| auto_exposure | on, off | 자동 노출 |
| auto_white_balance | on, off | 자동 화이트밸런스 |
| awb | 파일 경로, off | 모듈 프로파일 대신 쓸 색 캘리브레이션 파일(화이트밸런스와 색 보정)<br>뷰어를 실행한 폴더 기준 경로. 파일이 없으면 모듈 프로파일의 것을 사용<br>off: 자동 화이트밸런스와 색 보정 행렬 사용 안 함 |

gain, exposure 키는 적용하지 않는다. HW Controls로 조절한다. ae.target, ae.flicker가 범위를 벗어나면 오류이고 카메라는
preset 없이 열린다. 나머지 키는 범위를 벗어나면 SW ISP가 범위 안으로 맞추고 로그에 알린다. default 값은 SW ISP 0.10
공통 설정(`isp_defaults`)의 값이다. 모듈, usage 프로파일과 `overrides.yaml`에서 바꿀 수 있다(설치된 `view_low_light`/`view_high_light` usage는
luma 반경 4, 샤프닝 natural 1.8).

**isp.ae** (자동 노출)

| 키 | 설정 값 | 설명 |
|---|---|---|
| target | 1–254 | 목표 밝기<br>8비트 sRGB 값<br>클수록 밝아짐<br>default 118 (linear 0.18, 중간 회색) |
| max_exposure | 정수 | 자동 노출이 사용하는 최대 노출 시간(µs)<br>부족한 밝기는 게인으로 채움<br>길수록 움직임 번짐이 생기기 쉬움<br>-1: 프레임 레이트가 허용하는 최대, 0: default(16667) |
| flicker | 0, 50, 60 | 조명 깜빡임 주파수에 맞춰 노출 시간을 정함<br>0: off, 50: 50 Hz, 60: 60 Hz(default) |
| ev | -2–2 | 노출 보정(stop)<br>+ 밝게, - 어둡게<br>default 0 |
| speed | 0.25–2 | 수렴 속도. 튜닝된 보폭의 배수<br>빠를수록 큰 변화에서 더 많이 넘침<br>default 1 |
| roi.x, roi.y | 0–1 | 측광 영역의 왼쪽 위 위치. 화면 크기에 대한 비율<br>default 0 |
| roi.w, roi.h | 0.1–1 | 측광 영역의 너비와 높이. 화면 크기에 대한 비율<br>default 1 (화면 전체) |

**isp.denoise** (노이즈 제거)

| 키 | 설정 값 | 설명 |
|---|---|---|
| enabled | on, off | 휘도, 색 노이즈 제거를 함께 켜고 끔 |
| strength | 0–3 | 휘도 노이즈 제거 강도<br>클수록 강하게 제거하지만 디테일이 줄어듦<br>default 1 |
| chroma_strength | 0–3 | 색 노이즈 제거 강도<br>클수록 강하게 제거하지만 색 경계가 번질 수 있음<br>default 1.5 |
| luma | bilateral, nlm | 휘도 노이즈 제거 방식<br>bilateral: 경계를 지키는 가중 평균(default)<br>nlm: non-local means, 더 느림 |
| radius | 1–4 | 휘도 창 반경(픽셀)<br>센서 모드에 따라 상한이 더 낮을 수 있음(4000x3000: 1). SW ISP가 낮추고 로그에 알림<br>default 2 |
| chroma_radius | 1–4 | 색 창 반경(1/4 해상도 셀)<br>default 3 |
| chroma_coarse | 0–4 | 색 coarse 단계 반경(16픽셀 셀)<br>0: off<br>default 2 |

**isp.shading** (렌즈 셰이딩 보정)

| 키 | 설정 값 | 설명 |
|---|---|---|
| strength | 0–4 | 모듈 렌즈 곡선을 적용하는 비율<br>0: off, 1: 측정한 곡선(default), 1 초과: 과보정 |
| gain_limit | 1–4.6 | 최대 보정 gain<br>1: off<br>default 4.6 |
| high_gain_limit | 1–gain_limit | 센서 gain이 높을 때의 상한. 어두운 모서리가 read noise를 덜 끌어올리게 함<br>default 4.6(낮추지 않음) |
| high_gain_from_x | 1–16 | 상한을 낮추기 시작하는 센서 gain(배)<br>default 4 |

**isp.tone** (톤 커브)

| 키 | 설정 값 | 설명 |
|---|---|---|
| curve | srgb, gamma | 톤 커브<br>srgb: sRGB 표준 커브(default)<br>gamma: gamma 값으로 정하는 커브 |
| gamma | 0 초과 4 이하 | gamma 커브의 값<br>이 키만 적으면 gamma 커브를 사용<br>default 2.2 |
| lift | 0–0.12 | 중간 톤을 올림<br>클수록 밝아짐<br>0: off(default) |
| contrast | 0–1 | 중간 톤 대비<br>클수록 대비가 강해짐<br>0: off(default) |
| toe_sigmas | 0–1 | 어두운 부분 toe. 현재 gain의 read noise 시그마 단위로 가장 어두운 값을 눌러 검은 부분에 노이즈가 보이지 않게 함<br>0: off<br>default 0.17 |

**isp.sharpen** (샤프닝)

| 키 | 설정 값 | 설명 |
|---|---|---|
| profile | off, natural, crisp | 샤프닝 프로파일<br>off: 사용 안 함(default) |
| strength | 0–2 | 프로파일 강도의 배수<br>default 1 |
| gain_floor | 0.01–1 | x16 센서 gain에서 남기는 강도 비율(x2부터 줄어듦)<br>1: 줄이지 않음<br>default 0.5 |

**isp.ccm** (색 보정 행렬)

| 키 | 설정 값 | 설명 |
|---|---|---|
| mode | off, on | 색 보정 행렬<br>off: 사용 안 함<br>on: 현재 화이트밸런스에 맞는 색 캘리브레이션의 행렬(default) |

**더 이상 적용하지 않는 키**

이전 preset도 읽히지만 아래 키는 로그에 알리고 무시한다.

| 키 | 지금 위치 |
|---|---|
| ae.dark_ref, ae.dark_slope, ae.highlight_max, ae.clip_limit | 이전 노출 루프와 함께 제거 |
| shading.enabled, shading.limit | `shading.strength`(0: off) 또는 `shading.gain_limit`(1: off), `shading.gain_limit` |
| fpn.* | 고정 패턴 노이즈 보정은 제거됨 |
| ccm.mode custom, ccm.matrix | 직접 정한 행렬은 받지 않음. 색 캘리브레이션 파일(`awb`)을 사용 |
