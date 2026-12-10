# cndcam (Python)

cndcam SDK를 Python에서 쓰는 모듈이다. 호출은 SDK와 같은 이름(`snake_case`)과 순서이고, 영상은 numpy 배열로 받으며, 실패는 `cndcam.Error` 예외로 올라온다. SDK와 함께 빌드된다.

## 지원 장치

| 계열 | 모델 | 연결 | 플랫폼 | 모듈의 클래스 |
| --- | --- | --- | --- | --- |
| CND | `cnd100`, `cnd110` | USB | Windows, Linux, Jetson | `DepthCamera`, `Context`, `Pipeline` |
| CNS | `cns100`, `cns101` | GMSL | Jetson | `StereoCamera`, `StereoPipeline` |

## 요구 사항

- Python 3과 개발 파일(`Python.h`, 라이브러리): 모듈 컴파일에 필요
  - Linux: `sudo apt install python3-dev`
  - Windows: python.org 설치본에 포함
  - 없으면 이 모듈만 건너뛰고 SDK는 빌드된다(`Python module not built`)
- pybind11: 설치된 것을 쓰고, 없으면 빌드가 GitHub에서 내려받는다(v2.13.6, 인터넷과 git 필요)
- numpy: 실행에 필요(영상을 numpy 배열로 주고받는다)
- SDK 빌드 환경: 플랫폼별 준비는 [QUICK_GUIDE](../doc/QUICK_GUIDE.md) 참고

## 빌드

SDK를 평소처럼 빌드하면 모듈도 같이 만들어진다(`CNDCAM_BUILD_PYTHON` 기본 ON).

```bash
# Linux PC
cmake -S src/standalone -B build
cmake --build build -j

# Jetson
cmake -S src/standalone -B build -C cmake/jetson.cmake
cmake --build build -j"$(nproc)"
```

```bat
:: Windows
cmake -S src\standalone -B build -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
```

모듈만 빌드하려면 `--target cndcam_python`, 만들지 않으려면 `-DCNDCAM_BUILD_PYTHON=OFF`를 준다.

| 플랫폼 | 모듈 파일 | 위치 |
| --- | --- | --- |
| Linux, Jetson | `cndcam.cpython-310-aarch64-linux-gnu.so` (이름은 Python 버전과 CPU에 따라 다름) | `<build>/python` |
| Windows | `cndcam.cp312-win_amd64.pyd` | `<build>\cndcam_depthcam\Release` (SDK DLL 옆) |

모듈은 빌드한 Python 버전에 묶이므로, 다른 Python에서 쓰려면 그 Python으로 다시 빌드한다.

## 불러오기

모듈이 있는 폴더를 모듈 검색 경로에 넣는다.

```bash
export PYTHONPATH=<build>/python:$PYTHONPATH        # Linux, Jetson
```

```bat
:: Windows (cmd)
set PYTHONPATH=<build>\cndcam_depthcam\Release
```

스크립트 안에서는 `import cndcam` 앞에 `sys.path.insert(0, "<build>/python")`을 둔다.

## 빠른 시작

**CND 카메라 (USB)**

```python
import cndcam

with cndcam.create_depth_camera("cnd100") as camera:
    camera.open_device(cndcam.OpenParams())
    for _ in range(30):
        frame = camera.grab_frame()
        color, depth = frame.color, frame.depth      # numpy: BGR8 (h, w, 3), Z16 (h, w)
        meters = depth * camera.intrinsics().depth_scale     # Z16 값에 depth_scale을 곱한다
    print("color", color.shape, "depth", depth.shape, "max %.2f m" % meters.max())
```

**저장된 좌우 영상에서 depth (카메라 없이, SGBM. Linux, Jetson)**

```python
import cv2
import cndcam

calibration = cndcam.load_stereo_calibration_yaml("calib.yaml")
query = cndcam.CalibrationModeQuery()
query.out_w, query.out_h, query.sensor_mode = 1920, 1080, 3
rectify_params = cndcam.select_stereo_rectify_params(calibration, query)

rectifier = cndcam.Rectifier(rectify_params)
depth_params = cndcam.StereoParams()
depth_params.width, depth_params.height = 1920, 1080
depth_params.left_intrinsics = rectifier.left_rectified_intrinsics()
depth_params.right_intrinsics = rectifier.right_rectified_intrinsics()
depth_params.baseline_m = rectifier.baseline()

engine = cndcam.create_calc_depth("sgbm")
engine.open_engine(depth_params)

rectifier.rectify(cv2.imread("left.png"), cv2.imread("right.png"))
frame = engine.calc_frame(rectifier.left_rect(), rectifier.right_rect())
depth_mm = frame.depth                               # uint16 (h, w), 0은 유효하지 않은 depth
```

`cv2`는 영상을 읽는 데만 쓰며, 모듈은 numpy 배열이면 무엇이든 받는다.

**CNS 카메라 (Jetson)**

모듈 EEPROM의 보정을 읽고(`GmslEepromStore`), `Rectifier`와 NSDNet 설정(`StereoParams`)을 만들어 `StereoPipeline` 하나로 캡처, 정렬, depth 계산을 한다.

- 코드: [tutorial_stereo.py](../tutorials/tutorial_stereo/tutorial_stereo.py), 설명: [tutorial_stereo README](../tutorials/tutorial_stereo/README_KO.md)
- NSDNet 엔진 파일: 저장소의 `resource/models*`(설명은 `README_Model.md`). 설치된 SDK와 같은 버전이어야 한다

## 이름과 호출 규칙

| 대상 | Python | 예 |
| --- | --- | --- |
| 함수, 메서드 | C++ 이름의 `snake_case` | `openDevice` → `open_device`, `grabFrame` → `grab_frame` |
| getter | 호출 그대로 | `camera.intrinsics()`, `rectifier.ready()` |
| 구조체의 public 필드 | 속성 | `frame.color`, `params.width` |
| 열거형 값 | C++ 이름 그대로 | `StatusCode.DeviceNotFound`, `PixelFormat.BGR8` |
| Python 키워드와 겹치는 이름 | 뒤에 `_` | `DistortionModel.None_` |

클래스와 함수의 목록은 [PYTHON_API_REFERENCE](../doc/PYTHON_API_REFERENCE.md), 각 호출의 동작은 [API_REFERENCE](../doc/API_REFERENCE.md)에 있다.

## 카메라 설정

설정(capability: 노출, 화이트밸런스, 캡처 모드 등)은 카메라가 지원할 때만 있다. `camera.as_<이름>()`으로 꺼내고, 카메라가 지원하지 않으면 `None`이다.

```python
exposure = camera.as_exposure_control()
if exposure is not None:
    exposure.set_auto_exposure(False)
    exposure.set_exposure(100)
    print(exposure.get_exposure())
```

- 값은 반환값으로 받는다. 호출이 실패하면 `cndcam.Error`가 올라온다.
- 카메라 객체를 지워도 꺼낸 capability는 유효하다.
- capability와 호출의 목록은 [PYTHON_API_REFERENCE](../doc/PYTHON_API_REFERENCE.md#37-capabilities)에 있다.

## 카메라 목록과 파이프라인

연결된 카메라 목록, 핫플러그 알림, 자동 재연결은 파이프라인 API(`Context`, `Pipeline`)가 제공하며 CND 카메라용이다.

```python
ctx = cndcam.Context()
for info in ctx.query_devices():
    print(info.name, info.serial_number)

config = cndcam.Config()
config.enable_stream(cndcam.StreamType.Color, 1280, 720, cndcam.StreamFormat.BGR8, 30)
config.enable_stream(cndcam.StreamType.Depth, 1280, 720, cndcam.StreamFormat.Z16, 30)
with cndcam.Pipeline(ctx) as pipe:
    pipe.start(config)
    frames = pipe.wait_for_frames()
    color = frames.get_color_frame().data()
```

- 기다리는 호출(`grab_frame`, `wait_for_frames` 등)은 다른 Python 스레드를 막지 않는다([호출 목록](../doc/PYTHON_API_REFERENCE.md#15-threads)).
- 콜백(`Sensor.start`, `Pipeline.set_reconnect_callback` 등)은 SDK 스레드에서 호출되며, 콜백의 예외는 출력만 되고 스트림은 계속된다.
- 파이프라인 API의 호출 목록은 [PYTHON_API_REFERENCE](../doc/PYTHON_API_REFERENCE.md#38-pipeline-api)에 있다.

## 오류

호출이 실패하면 `cndcam.Error`(`RuntimeError`의 하위 클래스)가 올라온다.

```python
try:
    camera.open_device(cndcam.OpenParams())
except cndcam.Error as error:
    if error.status == cndcam.StatusCode.DeviceNotFound:
        ...
```

| 속성 | 설명 |
| --- | --- |
| `status` | `StatusCode` |
| `message` | 실패 이유 |
| `system_code` | OS 오류 번호. 없으면 `0` |

호출별 오류 코드는 [PYTHON_API_REFERENCE](../doc/PYTHON_API_REFERENCE.md#13-errors)에 있다.

## 영상과 GPU 버퍼

- 호스트 영상: numpy 배열(복사본). 없는 영상은 `None`
- GPU 영상: `CudaImage`. Python에서는 읽을 수 없다
  - 다음 호출(`Rectifier.rectify_cuda`, `CalcDepth.calc_cuda_frame`)에 넘기거나 `StereoPipeline.copy_color_to_host`, `copy_depth_to_host`로 호스트에 내려받는다
- `calc_cuda_frame()`은 GPU 작업이 진행 중인 채로 돌아온다. 시간을 재거나 카메라가 버퍼를 다시 쓰기 전에 `cndcam.cuda_synchronize()`를 호출한다

영상 형식별 dtype과 shape, 유효 기간, 입력 영상의 조건은 [PYTHON_API_REFERENCE](../doc/PYTHON_API_REFERENCE.md#14-images-and-gpu-buffers)에 있다.

## 문제 해결

- `ModuleNotFoundError: No module named 'cndcam'`
  - 빌드되지 않음: 빌드 출력의 `Python module not built`를 확인한다(`python3-dev` 설치 후 다시 빌드)
  - 검색 경로에 없음: `PYTHONPATH`가 위 표의 폴더를 가리키는지 확인한다
  - 실행 중인 Python 버전이 모듈과 다름(파일 이름의 `cpython-310`): 그 Python으로 다시 빌드한다
- Windows에서 `import cndcam`의 DLL 오류: `.pyd`를 `cndcam_depthcam\Release`에서 옮기지 말고, 그 폴더를 `PYTHONPATH`에 추가한다

## 관련 문서

- [DESIGN.md](DESIGN.md)
- [PYTHON_API_REFERENCE](../doc/PYTHON_API_REFERENCE.md)
- [C++ API 레퍼런스](../doc/API_REFERENCE.md)
