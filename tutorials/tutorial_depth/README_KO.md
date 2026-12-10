# USB Depth 카메라 튜토리얼

[English](README.md) | 한국어

cndcam SDK로 USB Depth 카메라를 열고 색상·Depth 프레임을 OpenCV로 표시한다. Depth는 카메라에서 계산하므로 이 튜토리얼은 스테레오 매칭이나 NSDNet 추론을 수행하지 않는다.

튜토리얼은 같은 동작을 하는 두 가지 형태로 제공한다. C++ 프로그램(`main.cpp`)과 Python 스크립트(`tutorial_depth.py`, [Python 버전](#python-버전) 참고)이다.

## 요구 사항

- USB 카메라가 연결되고 비디오 장치에 접근할 수 있는 Linux(PC 또는 Jetson) 또는 Windows(x64, Visual Studio 2022).
- 선택한 USB Depth 카메라 backend가 포함된 cndcam SDK 빌드.
- HighGUI를 지원하는 OpenCV와 사용 가능한 디스플레이 세션.

튜토리얼은 SDK의 설치된 헤더와 라이브러리를 사용한다. SDK 체크아웃이 기본 위치(`libcndcam`)에 없다면 `CNDCAM_ROOT`를 지정한다.

## 처리 기술과 API 호출 순서

이 예제는 `cndcam_depthcam`으로 USB 카메라의 RGB-D 영상을 받고 OpenCV HighGUI로 표시한다. 카메라 내부에서 Depth를 계산한다. 예제는 `cndcam_calcdepth`와 `cndcam_rectify` 호출 없이 카메라 출력을 표시한다.

1. `createDepthCamera(backend)`로 backend를 생성한다. 실행 파일에 인자를 주지 않으면 `cnd_usb`를 사용한다.
2. `OpenParams`를 만들고 필요하면 `serial`을 지정한 뒤 `camera->openDevice(params)`를 호출한다. 반환값은 `cndcam::Status`이며, 실패하면 `status.code()`와 `status.message()`가 원인(예: `DeviceNotFound`, `PermissionDenied`)을 알려 준다. `width`, `height`, `fps`를 따로 지정하지 않으므로 backend의 기본 캡처 모드가 유지된다.
3. 선택적 기능인 `ICaptureModeControl`로 현재 모드 이름을 조회한다. 예제는 모드를 변경하지 않는다.
4. 루프에서 `camera->grabFrame(frame)`을 호출하고(`bool grab()` 형태도 동작하며, 그때 원인은 `lastStatus()`에 있다) `frame.color`, `frame.depth`를 표시한다. 종료할 때 `camera->close()`를 호출한다.

실행 인자 `tutorial_depth [backend] [serial]`로 설정한다. 카메라가 여러 대 연결되었다면 serial을 지정한다. 카메라 연결, SDK backend, OpenCV 표시 환경을 확인한 뒤 아래 명령으로 빌드하고 실행한다.

## Grab한 프레임 데이터 형식

`grabFrame(cndcam::Frame&)`은 색상·Depth 영상과 메타데이터를 채운다. 이 예제는 다음 형식을 요구하며, 다르면 오류를 출력한다.

| 필드 | 형식 | 의미 |
| --- | --- | --- |
| `frame.color` | `BGR8`, 픽셀당 3바이트, `CV_8UC3` | B, G, R 순서의 색상 영상 |
| `frame.depth` | `Z16`, 픽셀당 2바이트, `CV_16UC1` | 부호 없는 원시 Depth 값. `0`은 유효하지 않은 Depth |
| `frame.intrinsics.depth_scale` | `double`, 원시 단위당 미터 | 원시 Depth 값을 미터 단위로 환산하는 프레임 메타데이터 |
| `frame.timestamp_ns`, `frame.seq` | `uint64_t` | 캡처 시각과 프레임 순번 메타데이터 |

각 `ImageBuffer`에는 `data`, `width`, `height`, `stride`(행당 **바이트**), `format`이 있다. `data`는 소유권이 없는 뷰이므로 데이터를 유지하려면 프레임이 살아 있는 동안 복사한다. OpenCV 뷰를 만들 때 `stride`를 `cv::Mat`의 step으로 전달하며, 행이 `width × 픽셀당 바이트`만큼 빈틈없이 배치되었다고 가정하지 않는다. 다른 `Frame` 필드는 backend와 모드에 따라 비어 있을 수 있다.

## 빌드 및 실행

이 디렉터리에서 실행한다.

```bash
./build.sh
./run.sh
```

`build.sh`는 선택한 SDK를 먼저 빌드하여 `<CNDCAM_ROOT>/install`에 설치한 뒤 해당 SDK로 튜토리얼을 빌드한다. 기존 SDK 빌드 옵션(CUDA, NSDNet, 카메라 백엔드)은 유지한다. 시스템의 구버전 헤더가 섞이지 않도록 캐시된 SDK 패키지 경로를 초기화하며 `sudo`는 필요 없다. SDK 백엔드 옵션은 실행 전에 `<CNDCAM_ROOT>/build`에 설정한다.


`./run.sh`는 `./build/tutorial_depth cnd110`을 실행한다. 실행 파일을 인자 없이 직접 실행하면 기본 backend인 `cnd_usb`를 사용한다.

```bash
./build/tutorial_depth
```

`createDepthCamera`가 받아들이는 backend 이름과, 선택적으로 카메라 serial을 전달한다.

```bash
./build/tutorial_depth cnd_usb CAMERA_SERIAL
```

**q** 또는 **Esc**로 종료한다. **Ctrl+C**도 캡처 루프를 중지한다.

### Windows

`build.sh`와 `run.sh`는 Linux용이다. Windows에서는 먼저 SDK를 빌드하고 설치한 뒤([Quick Guide 5.3~5.6](../../doc/QUICK_GUIDE_KO.md#5-windows)),
이 디렉터리에서 Developer PowerShell for VS 2022로 다음을 실행한다. 튜토리얼은 기본 설치 경로인 `<CNDCAM_ROOT>\install`에서
SDK를 찾는다. 다른 경로에 설치했다면 `-DCMAKE_PREFIX_PATH=<설치 경로>`를 추가한다.

```powershell
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
build\Release\tutorial_depth.exe cnd110
```

## 표시 내용

- **Color**: 캡처된 BGR8 색상 프레임.
- **Depth**: Z16 Depth를 고정된 0.2–2.9 m 범위에서 JET 컬러맵으로 표시한다. 환산에 쓰는 원시 단위당 미터 값은 `camera->intrinsics().depth_scale`에서 읽고, 그 값이 0 이하이면 `0.001`을 사용한다. 유효하지 않은 Depth(`0`)는 검은색으로 표시한다. cndcam-viewer의 CND 세션은 대신 제품의 baseline으로 표시 범위를 정한다(`apps/CNDCAM_VIEWER.md` 참고).

튜토리얼은 카메라를 열 때 선택된 캡처 모드를 유지한다. 현재 모드와 첫 색상 프레임의 크기를 출력하므로 cndcam-viewer의 CND 세션과 캡처 해상도를 비교할 수 있다.

## Python 버전

`tutorial_depth.py`는 `main.cpp`를 `cndcam` Python 모듈(pybind11)로 옮긴 것이다. 모듈의 호출은 [Python API 레퍼런스](../../doc/PYTHON_API_REFERENCE.md)에 있다.

- 실행 인자: 같은 인자
- 창: 같은 두 개
- 단계: 같은 순서

### 요구 사항

- 스크립트를 실행하려면 `numpy`와 Python용 OpenCV(`cv2`)가 필요하다(`pip install numpy opencv-python`, 또는 시스템 패키지 `python3-opencv`, `python3-numpy`).
- 모듈 자체의 요구 사항(Python 개발 파일, pybind11)은 [python/README.md](../../python/README.md#요구-사항)에 있다.

### 모듈 빌드

모듈은 SDK와 함께 빌드되므로 위의 `./build.sh`가 이미 만들었다. 모듈 파일의 위치와 모듈 검색 경로에 넣는 방법은 [python/README.md](../../python/README.md#빌드)에 있다.

### 실행

```bash
python3 tutorial_depth.py                      # backend cnd_usb, 인자 없는 C++ 프로그램과 같다
python3 tutorial_depth.py cnd110               # backend 이름
python3 tutorial_depth.py cnd_usb CAMERA_SERIAL
```

스크립트는 `<CNDCAM_ROOT>/build*/python`의 모듈을 쓴다. 빌드 폴더가 다른 곳이면 [python/README.md](../../python/README.md#불러오기)대로 검색 경로에 넣는다.

**q** 또는 **Esc**로 종료한다. **Ctrl+C**도 캡처 루프를 중지한다.


## 문제 해결

- backend를 사용할 수 없다면 해당 backend를 활성화하여 SDK를 다시 빌드·설치하고, `CNDCAM_ROOT`가 일치하는 SDK 체크아웃을 가리키는지 확인한다.
- 카메라가 열리지 않으면 USB 연결, 비디오 장치 권한, 다른 프로세스의 카메라 사용 여부를 확인한다.
- OpenCV가 화면을 열 수 없다면 데스크톱 세션에서 실행하거나 GUI 전달을 설정한다.
- 모듈 문제(`ModuleNotFoundError`): [python/README.md](../../python/README.md#문제-해결)를 본다.
