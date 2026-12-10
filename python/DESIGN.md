# cndcam (Python)

`python/`은 cndcam SDK의 C++ API를 pybind11로 Python에 옮긴 모듈 `cndcam`이다. 사용법은 [README.md](README.md), 호출 목록은 [PYTHON_API_REFERENCE](../doc/PYTHON_API_REFERENCE.md)에 있다. 이 문서는 모듈의 구성과 파일을 다룬다.

## 1. 범위

- 호출: SDK의 C++ 호출과 같은 이름(`snake_case`), 같은 순서
- Python 방식으로 바꾼 것: 영상은 numpy 배열, 실패는 예외
- 알고리즘: 없음. 캡처, 정렬, depth 계산은 SDK의 C++ 라이브러리가 실행하고, 모듈은 호출을 넘기고 결과를 Python 타입으로 바꾼다
- 빌드: SDK 빌드에 들어 있는 타깃(`cndcam_python`)

| SDK 라이브러리 | 바인딩 소스 | 내용 |
| --- | --- | --- |
| `cndcam_depthcam` | `cndcam_depthcam.cpp`, `cndcam_capabilities.cpp`, `cndcam_pipeline.cpp` | 카메라 열기와 캡처, 카메라 설정(capability), 파이프라인 API(`Context`, `Pipeline`) |
| `cndcam_rectify` | `cndcam_rectify.cpp` | 보정 파일, 정렬 |
| `cndcam_calcdepth` | `cndcam_calcdepth.cpp` | depth 계산(SGBM, NSDNet), `StereoPipeline` |
| `cndcam_calibstore` | `cndcam_calibstore.cpp` | 모듈 보정 읽기 |
| `cndcam_core` | `cndcam_core.cpp` | 다른 호출이 주고받는 타입(`Frame`, `Intrinsics` 등). 호출할 함수는 없다 |
| Nexell SW ISP | `nexell_swisp.cpp` | ISP 설정, RAW 재생 `IspSession`. SW ISP 라이브러리가 있는 빌드(Jetson)만 |

`cndcam_depthfilter`, `cndcam_imageviewer`, C API는 감싸지 않았다.

## 2. 구성

```mermaid
flowchart TB
    U["Python 사용자 코드"]
    M["cndcam 모듈 (pybind11)<br/>python/src/*.cpp"]
    subgraph SDK["SDK C++ 라이브러리"]
        D["cndcam_depthcam"]
        R["cndcam_rectify"]
        C["cndcam_calcdepth"]
        S["cndcam_calibstore"]
        X["nexell::swisp (Jetson)"]
    end
    H[("하드웨어, GPU<br/>CND (USB), CNS (GMSL), CUDA, TensorRT")]
    U --> M
    M --> SDK
    SDK --> H
```

모듈은 Python 인자를 SDK 타입으로 바꿔 SDK를 호출하고, 결과나 오류를 Python으로 바꾼다.

## 3. 파일 구성

```
python/
├── CMakeLists.txt   # 모듈 빌드
├── README.md        # 사용법
├── DESIGN.md        # 이 문서
└── src/
    ├── cndcam_module.cpp       # 모듈 진입점
    ├── cndcam_common.*         # 오류, numpy 변환, GPU 버퍼 공용 코드
    ├── cndcam_core.cpp         # 공통 타입
    ├── cndcam_depthcam.cpp     # DepthCamera, StereoCamera
    ├── cndcam_capabilities.cpp # capability 클래스와 as_*()
    ├── cndcam_pipeline.cpp     # Context, Device, Sensor, Pipeline, FrameSet
    ├── cndcam_calibstore.cpp
    ├── cndcam_rectify.cpp
    ├── cndcam_calcdepth.cpp    # CalcDepth, StereoPipeline
    └── nexell_swisp.cpp        # cndcam.swisp
```
