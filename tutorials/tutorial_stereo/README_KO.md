# StereoDepth 튜토리얼

[English](README.md) | 한국어

**cndcam SDK**와 **NSDNet TensorRT**를 사용하는 Jetson 스테레오 Depth 예제이다. 실시간 GMSL 스테레오 카메라 또는 저장된 좌우 영상을 입력받아 disparity나 실제 거리 Depth를 생성한다. 입력 모드에 따라 GPU ISP 처리와 스테레오 정렬을 수행한다.

튜토리얼은 같은 동작을 하는 두 가지 형태로 제공한다. C++ 프로그램(`main.cpp`)과 Python 스크립트(`tutorial_stereo.py`, [Python 버전](#python-버전) 참고)이다.

## API 호출 및 설정 순서

1. 설정 파일(카메라 입력은 `config_from_cam.json`, 이미지 입력은 `config_from_image.json`)의 `width`, `height`, `sensor_mode`, `calibration`을 설정한다. YAML 경로가 비어 있으면 GMSL 모듈의 보정 EEPROM에서 보정을 읽는다. `selectStereoRectifyParams()`로 해상도와 모드에 맞는 보정을 선택한 뒤 `cndcam_rectify`의 `cndcam::Rectifier`를 `RectifyDevice::Auto`로 생성한다. `after_rectify`에서도 `Rectifier` 초기화와 정류 영상의 내부 파라미터 및 baseline을 얻기 위해 보정 데이터가 필요하다.
2. `engine`에 현재 Jetson/TensorRT 환경에 맞는 NSDNet engine을 지정한다. `cndcam_calcdepth`의 `cndcam::createCalcDepth("nsdnet")`로 depth backend를 생성한다. `leftRectifiedIntrinsics()`, `rightRectifiedIntrinsics()`, `baseline()`으로 `StereoParams`를 설정하고 `depth->open(params)`를 호출한다. 카메라와 RAW 파일 경로는 `depth->supportsCudaInput()`도 확인한다.
3. 실시간 입력은 `createStereoRawSource("cns_gmsl")`로 소스를 생성한다. `IStereoHostFrames::setHostFrames(false)`를 호출하고 `defaultOpenParamsFor(module_profile)`에서 시작해(`module_profile`이 비어 있으면 SW ISP와 함께 설치된 모듈) 해상도, `fps`, `capture_sensor_mode`, 좌우 장치 번호를 채운 뒤 `camera->openDevice(capture)`를 호출한다. 실패 시 반환된 `cndcam::Status`에서 원인을 확인할 수 있다. 파일 입력은 `left_image`, `right_image`를 모두 설정하고 `force_to_insert`로 삽입 지점을 선택한다.
4. 실시간 입력은 매 반복에서 `camera->grabFrame(pair)`로 `StereoFrame`을 받는다. 실시간 입력과 `before_isp`에서는 GPU ISP가 출력한 BGR8 `CudaImageBuffer` 쌍을 `rectifier.rectifyCuda()`에 전달하고, `leftRectCuda()`와 `rightRectCuda()`를 `depth->calcCuda()`에 전달한다. `before_rectify`에서는 호스트 BGR 영상에 `rectifier.rectify()`를 적용하고 호스트 결과인 `leftRect()`와 `rightRect()`를 `depth->calc()`에 전달한다. `after_rectify`에서는 입력 BGR 쌍을 `depth->calc()`에 바로 전달한다. 종료할 때 열린 카메라와 depth backend를 닫는다.

## Grab한 프레임 데이터 형식

실시간 모드의 `grabFrame(cndcam::StereoFrame&)`은 좌우 영상 쌍과 캡처 메타데이터를 반환한다. 이 예제는 `setHostFrames(false)`를 호출하므로 `pair.cuda_left`, `pair.cuda_right`를 처리한다. 두 버퍼는 모두 `BGR8`(B, G, R 각 8비트)이어야 하며 설정한 `width × height`와 일치해야 한다. GPU 버퍼의 `data`는 CUDA 장치 포인터이므로 CPU에서 직접 역참조할 수 없다. `stride`는 행당 바이트 수이다. 이 설정에서는 호스트 버퍼 `pair.left`, `pair.right`가 비어 있을 수 있다.

`StereoFrame`에는 `timestamp_ns`, `seq`, `intrinsics`(좌우 카메라 파라미터와 baseline), `capture`(좌우 timestamp와 sequence, `pair_delta_ns` 등)가 있다. 개별 캡처 메타데이터를 사용하기 전에 `capture.valid`를 확인한다. `ImageBuffer`와 `CudaImageBuffer`는 소유권이 없는 뷰이며 프레임의 `holder`가 영상 메모리의 수명을 유지한다. 필요하면 프레임이 살아 있는 동안 데이터를 복사한다.

카메라는 `StereoFrame`을 반환하고 depth backend는 별도의 `cndcam::Frame result`를 채운다. `depth->calc()`는 호스트 `Z16`을 `result.depth`에 반환한다. `depth->calcCuda()`는 장치 `Z16`을 `result.cuda_depth`에 반환하며 `result.depth`는 비어 있다. 원시 Depth 값에 `result.intrinsics.depth_scale`을 곱하면 미터 단위 거리가 된다(NSDNet은 단위당 `0.001` m). 원시값 `0`은 유효하지 않은 Depth이다.

예제는 `output_mode: "disparity"`일 때만 호스트의 `result.disparity`를 요청한다. 형식은 `DISPARITY_F32`이고 값의 단위는 모델 출력 픽셀이며, 유효 출력 영역만 남긴다. `output_width`와 `output_height`는 반환할 색상 및 Depth 영상 크기를 정한다. Disparity는 유효 영역을 자른 뒤 모델 출력 해상도를 유지한다.

예제는 캡처, 정류, 추론을 각각 호출한다. 화면 표시에는 정류된 GPU 색상 영상을 받는 `StereoPipeline::copyColorToHost()`와 호스트 또는 장치 Depth를 받는 `StereoPipeline::copyDepthToHost()` 정적 함수를 사용한다. 좌우 화면은 추론에 전달된 영상을 표시하므로 반환용 색상 및 Depth의 크기 변경은 여기에 적용되지 않는다.

## 기능

- 실시간 GMSL 캡처와 저장된 BGR 또는 Bayer16 스테레오 영상 쌍 입력.
- 카메라와 RAW 파일 입력에 대해 CUDA ISP, 정렬, NSDNet 추론을 수행하여 중간 CPU BGR 다운로드를 피함.
- RAW 파일 재생 시 전체 ISP 처리(shading, CCM, denoising) 선택 가능.
- Disparity 표시, 밀리미터 Depth 표시, 또는 화면 없이 시간 측정.
- TensorRT engine 입력 크기와 별도로 Depth 출력 해상도 설정 가능.

## 처리 파이프라인

| 입력 모드 | 파이프라인 |
| --- | --- |
| 실시간 카메라 | GMSL 캡처 → GPU ISP → GPU 정렬 → GPU tensor 준비 → TensorRT |
| `before_isp` | Bayer16 파일 → GPU ISP → GPU 정렬 → GPU tensor 준비 → TensorRT |
| `before_rectify` | BGR 영상 파일 → 정렬(GPU 우선, CPU 대체) → CPU tensor 준비 → TensorRT |
| `after_rectify` | 이미 정렬된 BGR 영상 파일 → CPU tensor 준비 → TensorRT |

파일 입력을 사용하려면 `left_image`와 `right_image`를 **모두** 지정한다. 두 경로가 없거나 비어 있으면 카메라를 열고, 하나만 지정하면 오류가 발생한다. 파일은 시작할 때 한 번 읽고 매 반복에서 재사용한다. 카메라와 `before_isp` 모드는 CUDA 정렬과 CUDA NSDNet 입력이 필요한다. 카메라 캡처는 가능하면 DMA-BUF zero-copy RAW 접근을 사용하며, 그렇지 않으면 RAW 업로드로 대체한다.

실시간 입력은 `cndcam-viewer`의 CNS 세션(`apps/session/cns_session.cpp`)과 동일한 SDK `cns_gmsl` 소스, Nexell SW ISP(`nexell::swisp::IspSession`, 노출·화이트밸런스 루프가 센서를 구동), 소스 기본값을 사용한다. 이 튜토리얼은 cndcam-viewer의 `cndcam_config.yaml`이나 거기서 지정한 preset을 적용하지 않는다. 출력이나 성능을 비교할 때 실제 ISP 설정과 AWB 튜닝 파일을 확인한다. RAW 파일 재생도 같은 SW ISP를 공개 API(`IspSession::openRaw()`)로 실행하지만 3A 루프는 돌지 않는다. 움직일 센서가 없고, 기록된 픽셀은 다시 노출할 수 없다.

### RAW 파일 ISP 옵션

`force_to_insert: "before_isp"`일 때 `cndcam_isp_en`으로 두 처리 경로 중 하나를 선택한다.

| | `0` — DirectIsp(기본값) | `1` — CndCamIsp |
| --- | --- | --- |
| 목적 | 최소 RAW→BGR 처리 | SDK의 전체 카메라 ISP 작업 재생 |
| ISP | 좌우 한 쌍에 `IspSession` 하나 | 좌우 한 쌍에 `IspSession` 하나 |
| 처리 | Demosaic, 카메라 프로파일의 black level, tone curve | ISP와 선택적 shading, CCM, denoising |
| AE/AWB | 없음(센서 없음) | 없음(센서 없음). CCM은 기록된 밸런스 기준 |
| 표시 | `output_mode: ""`로 비활성 | `output_mode: ""`로 비활성 |

CndCamIsp는 RAW 파일 재생에 SW ISP의 CUDA ISP를 공개 API로만 사용한다. black level, gain, white level은 설정 파일이 아니라 카메라 프로파일(`module_profile`)에서 온다. 예전 `raw_black_level`, `raw_white_level`, `raw_gamma`, `raw_gain_*` 키는 메시지를 남기고 무시한다. DirectIsp와 CndCamIsp 모두 좌우 영상을 순차 처리한다. 녹화에는 3A 루프가 돌지 않으며, CCM은 기록된 화이트밸런스에 맞는 캘리브레이션 값이다. `cndcam_isp_en`은 `before_isp` RAW 파일 입력에만 적용된다.

RAW 입력은 헤더가 없는 little-endian Bayer16 파일이어야 하며 각 파일 크기는 정확히 `width × height × 2`바이트이다. Packed RAW10/RAW12는 지원하지 않는다. 올바른 Bayer 패턴(`raw_bayer_pattern`)과 기록 당시 메타데이터(`cndcam_isp`)를 설정한다. black/white level은 모듈 프로파일에서 온다. CndCamIsp는 모듈 프로파일(`module_profile`, 비어 있으면 설치된 것)을 읽는다. 색 캘리브레이션은 모듈 프로파일이 지정한 것을 쓰고, `white_balance_calibration`을 주면 그것으로 바꾼다.

## 요구 사항 및 빌드

호환되는 JetPack/TensorRT 환경과 NSDNet `.engine`이 있는 NVIDIA Jetson에서 실행한다. 저장소의 engine은 `resource/models_jetpack6.2.1/`과 `resource/models_jetpack7.2.2/`에 있고, 모델 설명은 각 폴더의 [README_Model.md](../../resource/models_jetpack6.2.1/README_Model.md)에 있다. SDK의 Linux 빌드가 보드의 JetPack에 맞는 폴더로 `resource/models/` 링크를 만들고, 설정 파일은 이 링크를 쓴다. 설치된 cndcam SDK에는 `cns_gmsl`, `nsdnet` backend가 포함되어야 한다. CUDA 카메라/RAW 파이프라인에는 다음 빌드 옵션이 필요한다.

- `CNDCAM_WITH_JETSON_CAPTURE=ON`
- `CNDCAM_WITH_CUDA=ON`
- `CNDCAM_WITH_NSDNET=ON`

영상을 표시하려면 OpenCV HighGUI와 사용 가능한 디스플레이 세션이 필요한다. 설치된 SDK 헤더와 라이브러리는 같은 빌드에서 가져와야 한다.

저장소 루트에서 실행한다.

```bash
cd tutorials/tutorial_stereo
./build.sh
./build/tutorial_stereo config_from_cam.json
```

`build.sh`는 선택한 SDK를 먼저 빌드하여 `<CNDCAM_ROOT>/install`에 설치한 뒤 해당 SDK로 튜토리얼을 빌드한다. 기존 SDK 빌드 옵션(CUDA, NSDNet, 카메라 백엔드)은 유지한다. 시스템의 구버전 헤더가 섞이지 않도록 캐시된 SDK 패키지 경로를 초기화하며 `sudo`는 필요 없다. SDK 백엔드 옵션은 실행 전에 `<CNDCAM_ROOT>/build`에 설정한다.


필요하면 `./build.sh -DCNDCAM_ROOT=/path/to/libcndcam`으로 SDK 위치를 전달하고, CMake가 CUDA를 찾지 못하면 `-DCUDAToolkit_ROOT=/usr/local/cuda`를 추가한다. **Esc**, **q**, **Ctrl+C**로 종료한다.

---

## Python 버전

`tutorial_stereo.py`(와 `cndcam_isp.py`)는 `main.cpp`를 `cndcam` Python 모듈(pybind11)로 옮긴 것이다. 모듈의 호출은 [Python API 레퍼런스](../../doc/PYTHON_API_REFERENCE.md)에 있다.

- 설정 파일: 같은 파일
- 단계: `main.cpp`와 같고, 같은 `Step 1`~`Step 6` 주석으로 표시(카메라 또는 영상 준비, ISP, 정렬, 추론, Depth 결과, 화면 표시)
- 시간 로그: 같은 형식

### 요구 사항

- [요구 사항 및 빌드](#요구-사항-및-빌드)의 모든 항목: Jetson, NSDNet engine, `CNDCAM_WITH_JETSON_CAPTURE`, `CNDCAM_WITH_CUDA`, `CNDCAM_WITH_NSDNET`으로 빌드한 SDK.
- 스크립트를 실행하려면 `numpy`와 Python용 OpenCV(`cv2`)가 필요하다(`pip install numpy opencv-python`, 또는 시스템 패키지 `python3-numpy`, `python3-opencv`).
- 모듈 자체의 요구 사항(Python 개발 파일, pybind11)은 [python/README.md](../../python/README.md#요구-사항)에 있다.

### 모듈 빌드

모듈은 SDK와 함께 빌드되므로([요구 사항 및 빌드](#요구-사항-및-빌드) 참고) `./build.sh`가 이미 만들었다. 모듈 파일의 위치와 모듈 검색 경로에 넣는 방법은 [python/README.md](../../python/README.md#빌드)에 있다.

### 실행

이 디렉터리에서 실행한다.

```bash
python3 tutorial_stereo.py config_from_cam.json     # 실시간 CNS 카메라
python3 tutorial_stereo.py config_from_image.json   # 저장된 영상 쌍
```

스크립트는 `<CNDCAM_ROOT>/build*/python`의 모듈을 쓴다. 빌드 폴더가 다른 곳이면 [python/README.md](../../python/README.md#불러오기)대로 검색 경로에 넣는다.

**Esc**, **q**, **Ctrl+C**로 종료한다. 설정(아래 `주요 설정`)은 두 버전이 같다.


### 문제 해결 (Python)

- 모듈 문제(`ModuleNotFoundError`): [python/README.md](../../python/README.md#문제-해결)를 본다.
- `force_to_insert "before_isp" needs the Nexell SW ISP, which this build of the module does not have`: 모듈이 SW ISP 라이브러리 없이 빌드되었다. Jetson에서 SDK를 빌드한다.
- `Camera/before_isp requires a CUDA rectifier (CNDCAM_WITH_CUDA=ON)` 또는 `... NSDNet CUDA input support`: C++ 프로그램과 같은 SDK 빌드 요구 사항이다. [요구 사항 및 빌드](#요구-사항-및-빌드)를 본다.
## 주요 설정

`config_from_cam.json` 또는 `config_from_image.json`을 편집한다. 상대 파일 경로는 설정 파일의 위치를 기준으로 해석한다.

| 설정 | 설명 |
| --- | --- |
| `engine` | **필수** TensorRT engine 경로 |
| `calibration` | 스테레오 보정 YAML. 비어 있으면 영상 쌍 입력에서도 GMSL 모듈의 보정 EEPROM을 사용하므로 모듈 연결이 필요 |
| `left_device`, `right_device` | GMSL 비디오 장치 번호(기본값 `101`, `100`) |
| `width`, `height` | 입력 캡처/정렬 크기(기본값 `1920 × 1080`) |
| `fps` | 카메라 프레임 속도. 카메라 입력에서만 사용(기본값 `30`) |
| `sensor_mode`, `capture_sensor_mode` | 보정 모드와 카메라 캡처 모드. 실제 센서 설정과 일치해야 함 |
| `left_image`, `right_image` | 선택적 스테레오 파일 쌍 |
| `force_to_insert` | `before_isp`, `before_rectify`, `after_rectify` 중 하나 |
| `cndcam_isp_en` | `before_isp`에서만 사용. `0`(DirectIsp) 또는 `1`(CndCamIsp) |
| `raw_bayer_pattern` | `before_isp`에서만 사용. Bayer16 파일의 Bayer 순서: `RGGB`, `GRBG`, `GBRG`(기본값), `BGGR` |
| `module_profile` | SW ISP 모듈 프로파일. 비어 있으면(기본) SW ISP와 함께 설치된 것(`<prefix>/share/nexell_swisp/profiles/cns/module.bin`). 배포된 SW ISP(0.10)는 다른 모듈을 받지 않아서 경로를 적으면 열기에 실패한다. 이 장비에서만 몇 개 값을 바꾸려면 `/var/lib/nexell_swisp/overrides.yaml`(`isp_config`, `awb_calibration`)에 적는다 |
| `white_balance_calibration` | 선택. 모듈 프로파일이 지정한 색상/AWB 튜닝 YAML 대신 쓸 파일 |
| `output_mode` | `disparity`(기본값), `depth`, `depth_color`, 또는 `""`(화면 없음) |
| `output_width`, `output_height` | 반환할 색상 및 Depth 영상 크기. 둘 다 `0`(기본값)이면 설정한 입력 크기를 사용 |
| `info_duration` | `0`: 세 쌍을 예열한 뒤 네 번째 쌍을 기록. 양수: 해당 프레임 간격으로 기록 |

확장 ISP로 RAW 스테레오 쌍을 재생하려면 `engine`, `calibration`, 일치하는 영상 크기가 들어 있는 기존 설정에 다음 항목을 추가한다.

```json
{
  "force_to_insert": "before_isp",
  "left_image": "images/left.raw",
  "right_image": "images/right.raw",
  "raw_bayer_pattern": "GBRG",
  "cndcam_isp_en": 1,
  "module_profile": "",
  "cndcam_isp": {
    "exposure_us": 16667,
    "sensor_gain": 100,
    "white_balance": {
      "left": { "red": 256, "blue": 256 },
      "right": { "red": 256, "blue": 256 }
    },
    "shading_corner_field": 0.881
  },
  "output_mode": ""
}
```

위 메타데이터 값은 예시이다. 실제 캡처 시 기록된 값을 사용한다. 센서 gain은 드라이버 단위(`100 = 1×`)이고 빨강/파랑 화이트밸런스 레지스터는 `256 = 1×`이다. 이 JSON 블록은 **설정 일부**이며 설정 파일 전체를 대체할 수 없다.

예시의 `shading_corner_field: 0.881`은 원본 S5K3LU mode-3(1920 × 1080) RAW 프레임을 가정한다. 보정 선택에 `sensor_mode: -1`을 사용할 때 shading을 적용할 수 있게 한다. 보정 파일에 mode-3 항목이 있다면 `sensor_mode: 3`으로 설정하고 `shading_corner_field`를 생략하면 해당 형상을 자동 선택한다. 다른 센서 읽기 형상은 알맞은 값을 지정하거나 `cndcam_isp.shading: 0`으로 shading을 비활성화한다. 영상 크기가 같다고 해서 센서 읽기 형상도 같은 것은 아니다.

## 출력과 성능

- `disparity`: 색상화된 disparity. 가까운 물체일수록 일반적으로 disparity가 크다.
- `depth`: 16비트 밀리미터 Depth를 `0–5000 mm` 범위의 회색조로 표시한다.
- `depth_color`: cndcam-viewer CNS 표시 방식과 같은 JET 색상화 Depth. 유효하지 않은 Depth(`0`)는 검은색이다. 고정 표시 범위는 baseline이 `40 mm` 미만이면 `70–940 mm`, 그 외에는 `190–2830 mm`이다. 어떤 입력 설정에서든 `"output_mode": "depth_color"`로 활성화할 수 있으며 실제 거리 Depth는 바뀌지 않는다.
- `output_mode: ""`: 벤치마크를 위해 표시와 표시 관련 readback을 비활성화한다.
- `output_width`, `output_height`: TensorRT engine 입력 크기는 유지하면서 반환할 Depth/영상 크기를 설정한다. 두 값은 모두 0이거나 모두 양수여야 한다.

시간 로그는 입력/캡처, ISP, 정렬, NSDNet 추론, 선택적 표시 작업을 구분한다. **Compute total에는 시작 시 파일 로딩, 시각화, GUI 작업이 포함되지 않는다.** Disparity 모드에서 `calcCuda()` 내부의 GPU→호스트 disparity 복사는 계산 시간에 포함된다. 파일 재생 수치는 반복 입력 프레임의 처리 지연 시간이며 실시간 카메라 FPS나 센서 제어 비용이 아니다. 실시간 카메라 측정에는 비동기 캡처와 ISP 작업이 겹칠 수 있으므로 SDK 내부 시간을 `grabFrame()` 지연 시간에 단순 합산하지 않는다.

## 참고 사항

- 실시간 카메라와 RAW 파일 파이프라인에서는 CUDA 버퍼를 ISP에서 정렬과 NSDNet으로 직접 전달한다. 표시를 요청한 경우에만 readback한다.
- 카메라 DMA-BUF import는 로컬 데스크톱과 SSH 세션에서 다를 수 있으며, 대체 RAW 업로드가 성능에 영향을 줄 수 있다.
- 보정 데이터와 좌우 카메라 순서는 선택한 센서 모드와 일치해야 한다.
- depth 백엔드는 출력에 필터를 걸지 않는다. depth를 다듬거나 구멍을 채우려면 disparity로 바꿔 `cndcam_depthfilter` 함수(`cndcam/disparity_filter.hpp`, device 버퍼는 `disparity_filter_cuda.hpp`)를 호출한다. API_REFERENCE 6장 참고.
- SDK 인터페이스나 공유 메타데이터 구조가 바뀌면 SDK를 다시 빌드·설치하고 튜토리얼도 다시 빌드한다.
