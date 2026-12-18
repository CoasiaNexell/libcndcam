# cndcam_rectify

`cndcam_rectify`는 `libcndcam` 안에서 런타임 왜곡 보정과 스테레오 정렬(rectification)를 담당하는 라이브러리다.

이 라이브러리가 맡는 일은 다음과 같다.

- 캘리브레이션 파일([CALIBRATION_FORMAT](../../doc/CALIBRATION_FORMAT.md))을 읽고 쓰고 검증하며, 그중 한 모드를
  런타임 정렬 파라미터(`StereoRectifyParams`)로 펼친다.
- 입력 영상을 왜곡 보정하거나, 좌/우 스테레오 영상을 정렬된 쌍으로 변환한다(CPU, CUDA).
- 캘리브레이션 뒤 틀어진 오른쪽 카메라의 정렬을 보통 장면에서 재고 보정값(`RectifyCorrection`)으로 바로잡는다
  (재캘리브레이션).

반대로 다음 일들은 하지 않는다.

- 체커보드/ChArUco 검출
- 캘리브레이션용 이미지 수집
- 내부/외부 파라미터 추정(스테레오 캘리브레이션 solver)
- depth 계산
- 카메라 장치 제어

즉, `cndcam_rectify`는 “캘리브레이션 결과를 런타임에 적용하는 계층”이다.

## 1. SDK 안에서의 위치

`cndcam_rectify`는 스테레오 캡처와 소프트웨어 depth 계산 사이에 위치한다.

```mermaid
flowchart LR
    SRC["cndcam_depthcam<br/>IStereoRawSource"] --> RAW["StereoFrame<br/>(left/right raw images)"]
    RAW --> RECT["cndcam_rectify<br/>Rectifier"]
    RECT --> RECTIMG["rectified left/right images<br/>+ rectified intrinsics<br/>+ baseline"]
    RECTIMG --> CALC["cndcam_calcdepth<br/>ICalcDepth / StereoPipeline"]
    CALC --> OUT["Frame<br/>(color/depth)"]
```

요약하면:

- `cndcam_depthcam`은 좌/우 영상을 가져온다.
- `cndcam_rectify`는 그 영상을 정렬한다.
- `cndcam_calcdepth`는 정렬된 영상을 이용해 depth를 계산한다.

그래서 `cndcam_calcdepth` 쪽 알고리즘은 “입력이 이미 rectified 상태다”라는 전제를 둘 수 있다.

## 2. 기능 요약

| 공개 헤더 | 내용 |
|---|---|
| [rectify.hpp](include/cndcam/rectify.hpp) | `Undistorter`(단일 카메라 왜곡 제거), `Rectifier`(좌/우 왜곡 제거 + epipolar 정렬, CPU/CUDA), `RectifyDevice` |
| [rectify_params.hpp](include/cndcam/rectify_params.hpp) | 캘리브레이션 파일: `loadStereoCalibrationYaml`, `parseStereoCalibrationYaml`, `saveStereoCalibrationYaml`, `emitStereoCalibrationYaml`, `validateStereoCalibration`. 모드 선택: `CalibrationModeQuery`, `findCalibrationMode`, `expandCalibrationMode`, `selectStereoRectifyParams`, `findCalibrationModeOf`, `describeCalibrationModes` |
| [rectify_correction.hpp](include/cndcam/rectify_correction.hpp) | 정렬 보정: `applyRectifyCorrection`, `composeRectifyCorrections`, `storeRectifyCorrection`/`clearRectifyCorrection`(파일에 저장), 측정기 `Recalibrator` |
| [recalibration_session.hpp](include/cndcam/recalibration_session.hpp) | `RecalibrationSession`: 재고, 보정을 적용하고, 다시 재서 나아졌을 때만 남기는 절차. 행 오차 판정 `judgeRowError` |
| [live_rectification.hpp](include/cndcam/live_rectification.hpp) | `LiveRectification`: 실행 중인 정렬(`StereoPipeline`)를 같은 프로세스의 도구(뷰어의 Calibration 보기)가 찾아 쓰는 연결점 |

캘리브레이션 모델 자체(`StereoCalibration`, `StereoRectifyParams`, `CameraIntrinsics`)는 eSP876 플래시 경로도 쓰므로
`cndcam_core` 의 `stereo_calibration.hpp` 에 있다.

## 3. 핵심 데이터 구조

### 3.1 CameraIntrinsics

`CameraIntrinsics`는 왜곡 보정과 정렬에 필요한 런타임 카메라 모델이다.

포함 필드:

- `width`, `height`
- `fx`, `fy`
- `cx`, `cy`
- `dist[8]`
- `num_dist`

의미:

- `fx`, `fy`, `cx`, `cy`는 핀홀 카메라 모델의 기본 내부 파라미터다.
- `dist`는 왜곡 계수 배열이다.
- `num_dist`는 실제 사용 계수 개수다.

현재 구현상 특징:

- 최대 8개 왜곡 계수를 저장할 수 있다.
- YAML에서 더 적은 수가 들어오면 나머지는 0으로 채운다.
- 공개 구조체는 단순한 plain data 형태로 유지된다.

### 3.2 StereoRectifyParams

`StereoRectifyParams`는 스테레오 정렬에 필요한 사전 계산 결과를 모아 둔 구조체다.

포함 필드:

- `left`, `right`
- `baseline_m`
- `R1`, `R2`
- `P1`, `P2`
- `Q`

이 구조는 보통 스테레오 캘리브레이션 후 얻는 “런타임 적용용 정렬 결과 묶음”이라고 보면 된다.

```mermaid
flowchart TB
    CALIB["외부 캘리브레이션 도구"] --> YAML["캘리브레이션 파일 또는 모듈 EEPROM"]
    YAML --> LOAD["loadStereoCalibrationYaml() / parseStereoCalibrationYaml()"]
    LOAD --> CAL["StereoCalibration (solve 하나 + 모드 목록)"]
    CAL --> SEL["selectStereoRectifyParams(query)"]
    SEL --> PARAMS["StereoRectifyParams (모드 하나)"]
    PARAMS --> RECT["Rectifier"]
```

런타임에서 `Rectifier`는 주로 다음을 사용한다.

- `R1`, `R2`: 좌/우 정렬 회전
- `P1`, `P2`: 정렬 후 투영 모델
- `baseline_m`: 보조 baseline 값

## 4. 공개 API 설명

### 4.1 캘리브레이션 파일과 모드 선택

선언(`rectify_params.hpp`):

```cpp
bool loadStereoCalibrationYaml(const std::string& path, StereoCalibration& out, std::string* why = nullptr);
bool parseStereoCalibrationYaml(const std::string& text, StereoCalibration& out, std::string* why = nullptr);
bool saveStereoCalibrationYaml(const std::string& path, const StereoCalibration& cal, std::string* why = nullptr);
std::string emitStereoCalibrationYaml(const StereoCalibration& cal, std::string* why = nullptr);
bool validateStereoCalibration(const StereoCalibration& cal, std::string* why = nullptr);

bool selectStereoRectifyParams(const StereoCalibration& cal, const CalibrationModeQuery& query,
                               StereoRectifyParams& out, std::string* why = nullptr);
```

역할:

- 파일 하나가 모듈 하나의 캘리브레이션 전부다: 해상도와 무관한 solve 하나와, 출력 모드마다 다른 것만 담은
  모드 목록. 형식은 [CALIBRATION_FORMAT](../../doc/CALIBRATION_FORMAT.md)이 정한다.
- `load`/`parse` 는 파일 또는 메모리의 문서(EEPROM 에서 읽은 텍스트)를 읽는다. 이 스키마가 아니거나 형식 문서
  6장의 규칙을 어기면 `false` 이고, `why` 에 이유를 적는다. `out` 은 건드리지 않는다.
- `save`/`emit` 은 같은 스키마로 쓴다. 다시 읽히지 않을 캘리브레이션은 쓰지 않는다.
- `selectStereoRectifyParams` 는 `findCalibrationMode` + `expandCalibrationMode` 다. `CalibrationModeQuery`
  (sensor mode, 읽는 창, 출력 크기. 0/-1 은 아무 값)에 맞는 모드가 정확히 하나일 때만 성공하고, 그 모드를
  `StereoRectifyParams` 로 펼친다. 가장 가까운 모드를 고르지 않는다 — 다른 해상도의 캘리브레이션은 영상은
  그럴듯하고 depth 는 틀리기 때문이다. 실패하면 `why` 에 파일이 가진 모드 목록이 들어간다.
- 정렬 결과의 baseline 은 `StereoRectifyParams::baseline_m` 이 비어 있어도 `Rectifier` 가 `P2(0,3) / fx` 에서
  복원한다(5장).

### 4.2 `Undistorter`

요약 선언:

```cpp
class Undistorter {
public:
    explicit Undistorter(const CameraIntrinsics& intrinsics);
    bool ready() const;
    bool undistort(const ImageBuffer& input);
    ImageBuffer output() const;
};
```

역할:

- 단일 카메라 영상에 대해 렌즈 왜곡을 제거한다.
- 생성 시점에 remap 테이블을 미리 계산해 둔다.

동작 흐름:

```mermaid
flowchart LR
    INTR["CameraIntrinsics"] --> MAP["initUndistortRectifyMap"]
    IMG["input ImageBuffer"] --> WRAP["wrapMat()"]
    WRAP --> REMAP["cv::remap"]
    MAP --> REMAP
    REMAP --> OUT["internal cv::Mat output"]
    OUT --> BUF["output() -> ImageBuffer"]
```

제약:

- 생성 시 사용한 `width`/`height`와 입력 이미지 크기가 정확히 일치해야 한다.
- `ready()`가 `true`여야 한다.
- 지원 포맷은 현재 다음뿐이다.
  - `BGR8`
  - `RGB8`
  - `GRAY8`

즉, `wrapMat()`가 이해하지 못하는 포맷은 실패한다.

출력 수명:

- `output()`은 내부 `cv::Mat`을 가리키는 `ImageBuffer` 뷰를 반환한다.
- 따라서 결과는 `Undistorter` 객체와 내부 출력이 살아 있는 동안만 유효하다.

### 4.3 `Rectifier`

요약 선언:

```cpp
class Rectifier {
public:
    explicit Rectifier(const StereoRectifyParams& params);
    bool ready() const;
    bool rectify(const ImageBuffer& left, const ImageBuffer& right);
    ImageBuffer leftRect() const;
    ImageBuffer rightRect() const;
    CameraIntrinsics leftRectifiedIntrinsics() const;
    CameraIntrinsics rightRectifiedIntrinsics() const;
    double baseline() const;
    // 맵과 출력 슬롯, host 와 device 모두. 출력 슬롯은 첫 프레임에 잡히므로 그 뒤에 호출한다.
    std::vector<MemoryItem> memoryUsage() const;
};
```

역할:

- 좌/우 원본 영상을 입력받아 정렬된 좌/우 영상으로 변환한다.
- 정렬 후 intrinsics와 baseline도 함께 제공한다.

동작 흐름:

```mermaid
flowchart TB
    PARAMS["StereoRectifyParams"] --> M1["left map 생성"]
    PARAMS --> M2["right map 생성"]
    LEFT["left ImageBuffer"] --> WL["wrapMat(left)"]
    RIGHT["right ImageBuffer"] --> WR["wrapMat(right)"]
    WL --> RL["cv::remap(left)"]
    WR --> RR["cv::remap(right)"]
    M1 --> RL
    M2 --> RR
    RL --> OL["leftRect()"]
    RR --> OR["rightRect()"]
    PARAMS --> P["P1 / P2"]
    P --> INTR["rectified intrinsics 계산"]
    P --> BASE["baseline 계산"]
```

생성자에서 하는 일:

- 좌/우 입력 크기가 같은지 검증
- `R1`, `R2`, `P1`, `P2`를 기반으로 정렬 맵 생성
- `P1`, `P2`에서 정렬 후 intrinsics 추출
- `P2`에서 baseline 복원

`rectify()` 호출 시 하는 일:

- 좌/우 입력이 비어 있지 않은지 확인
- 입력 해상도가 캘리브레이션 크기와 같은지 확인
- 좌/우 각각 `cv::remap` 수행
- 결과를 내부 버퍼에 저장

제약:

- 지원 포맷은 현재 `BGR8`, `RGB8`, `GRAY8`
- 좌/우 입력 모두 동일한 캘리브레이션 해상도여야 함
- 입력 중 하나라도 비어 있으면 실패

## 5. baseline과 rectified intrinsics

스테레오 depth 계산에서 가장 중요한 값 중 하나가 baseline이다.

`Rectifier::baseline()`은 우선적으로 `P2`에서 baseline을 계산한다.

구현식은 사실상 다음과 같다.

```text
baseline = abs(P2(0,3) / fx)
```

`fx != 0`일 때는 이 값을 우선 사용하고, 그렇지 않으면 `params.baseline_m`로 fallback한다.

이게 중요한 이유는 downstream이 보통 다음 식으로 거리 Z를 계산하기 때문이다.

```text
Z = fx * baseline / disparity
```

즉, `cndcam_rectify`는 단순히 영상을 “똑바로 펴는” 것만이 아니라, metric depth 계산에 필요한 기하 파라미터도 전달하는 역할을 한다.

## 6. 버퍼 모델과 메모리 성격

공개 API는 `cv::Mat` 대신 `cndcam::ImageBuffer`를 사용한다.

이 선택의 의미는 다음과 같다.

- 공개 계층은 OpenCV 타입에 직접 묶이지 않는다.
- 구현 내부에서는 OpenCV를 자유롭게 사용한다.
- 다른 라이브러리와 동일한 plain-buffer 인터페이스를 유지한다.

메모리 흐름은 대략 이렇다.

```mermaid
flowchart LR
    IN["ImageBuffer 입력"] --> CVIN["임시 cv::Mat view"]
    CVIN --> PROC["cv::remap"]
    PROC --> CVOUT["내부 cv::Mat 출력 버퍼"]
    CVOUT --> OUT["ImageBuffer 반환"]
```

여기서 중요한 점:

- 입력은 외부 버퍼를 뷰로 감싼다.
- 출력은 `cndcam_rectify` 내부 `cv::Mat`에 새로 생성된다.
- 반환되는 `ImageBuffer`는 그 내부 출력 메모리를 가리키는 뷰다.

즉, 엄밀한 의미에서 출력은 producer의 원본 버퍼를 재사용하는 zero-copy는 아니다. 정렬 결과를 위한 별도 출력 버퍼가 내부에 유지된다.

## 7. 사용 예시

### 7.1 YAML 로드 후 Rectifier 사용

```cpp
#include "cndcam/rectify.hpp"
#include "cndcam/rectify_params.hpp"

cndcam::StereoCalibration calibration;
std::string why;
if (!cndcam::loadStereoCalibrationYaml("calib.yaml", calibration, &why)) {
    return false;                        // why: 이유
}

cndcam::CalibrationModeQuery query;      // 이 스트림의 모드
query.out_w = 1920; query.out_h = 1080; query.sensor_mode = 3;
cndcam::StereoRectifyParams params;
if (!cndcam::selectStereoRectifyParams(calibration, query, params, &why)) {
    return false;                        // why: 파일이 가진 모드 목록
}

cndcam::Rectifier rectifier(params);
if (!rectifier.ready()) {
    return false;
}

if (!rectifier.rectify(left_input, right_input)) {
    return false;
}

auto left_rect  = rectifier.leftRect();
auto right_rect = rectifier.rightRect();
auto baseline_m = rectifier.baseline();
```

### 7.2 StereoPipeline 안에서의 사용

`cndcam_calcdepth::StereoPipeline`은 내부적으로 `Rectifier`를 다음 순서로 사용한다.

```mermaid
sequenceDiagram
    participant d_SRC as IStereoRawSource
    participant d_PIPE as StereoPipeline
    participant d_RECT as Rectifier
    participant d_CALC as ICalcDepth

    d_SRC->>d_PIPE: StereoFrame(left, right)
    d_PIPE->>d_RECT: rectify(left, right)
    d_RECT-->>d_PIPE: leftRect(), rightRect(), baseline()
    d_PIPE->>d_CALC: calc(leftRect, rightRect, Frame)
    d_CALC-->>d_PIPE: depth Frame
```

그래서 `cndcam_rectify`는 “캡처된 stereo raw 입력”을 “depth 계산 가능한 rectified 입력”으로 바꾸는 중간 다리 역할을 한다.

## 8. Jetson + CUDA rectification

- `CNDCAM_WITH_CUDA=OFF`는 기존 CPU `cv::remap`만 빌드한다.
- ON은 OpenCV `cudawarping`과 별도 CUDA backend 파일을 포함한다.
- rectification map은 초기화 시 CPU 와 같은 고정소수점 맵을 float 로 변환해 GPU에 한 번 upload하고 프레임마다 재사용한다(8.1).
- `rectifyCuda()` 결과는 `CudaImageBuffer`로 CUDA 입력을 받는 depth backend(NSDNet)에 직접 전달할 수 있다.
- CUDA 장치/연산을 사용할 수 없거나 host 출력이 필요한 경우 CPU 경로를 유지한다.

## 8.1 기준 출력 (플랫폼 간 동일성)

정렬 영상은 이 카메라가 도는 모든 플랫폼(x86, Jetson, 라즈베리파이 등 AP)에서 같아야 한다.
그래서 "OpenCV 의 어떤 함수를 부르는가" 가 아니라 **출력이 무엇이어야 하는가** 를 정해 둔다.

- **맵은 하나다.** 모든 경로가 `CV_16SC2` 고정소수점 맵(정수 좌표 + 1/32 px 소수부)을 쓴다.
  플랫폼마다 다른 float 오차는 1/32 px 보다 훨씬 작아서, 양자화하면 같은 맵으로 떨어진다.
- **기준 출력은 그 맵에 CPU `cv::remap`(`INTER_LINEAR`, 바깥은 0)을 적용한 것이다.**
  맵 이후는 정수 연산(15-bit bilinear 가중치)이라 x86 과 ARM 에서 바이트까지 같다.
- **device 경로는 같은 맵을 변환해 쓴다.** `cv::cuda::remap` 은 float 맵만 받으므로
  `cv::convertMaps` 로 바꾼다. 변환은 정확하다(좌표가 정수 + k/32). 그래서 샘플 위치는 CPU 와
  같고, 남는 차이는 bilinear 가중치를 float 로 계산하는 것뿐이다. 허용오차는 채널당 1 레벨.
  GPU 용 float 맵을 따로 만들면 샘플 좌표가 달라지므로 쓰지 않는다.
- **기준 경로를 고를 수 있다.** `Rectifier(params, RectifyDevice::Cpu)` 는 device 가 있는 빌드에서도
  기준 경로로만 정렬한다. 플랫폼과 무관하게 바이트까지 같아야 하는 결과 -- 캘리브레이션 QC 판정
  같은 것 -- 에 쓴다. 기본(`Auto`)은 device 가 있으면 device 를 쓴다.
- **`test_rectify_conformance` 가 이것을 지킨다.** 정수 연산으로 만든 입력과 고정된 파라미터
  (pinhole, fisheye)로 기준 출력을 계산해 골든 해시와 비교하고, `Rectifier` 출력을 기준과
  비교한다(CPU 빌드는 바이트 일치, device 빌드는 1 레벨 이내). 새 플랫폼이나 OpenCV 버전은
  이 테스트를 통과해야 한다. `CNDCAM_TEST_DUMP_DIR=<dir>` 로 영상을 꺼내 볼 수 있다.

다른 가속기(VPI, 하드웨어 LDC 블록 등)를 붙일 때도 같은 규칙이다: 이 맵을 입력으로 받고,
기준 대비 허용오차를 이 테스트로 보인다.

## 9. 빌드와 의존성

빌드 타깃:

- CMake target: `rectify`
- exported alias: `cndcam::rectify`

의존성:

- `cndcam::core`(PUBLIC)
- OpenCV `core`, `imgproc`, `calib3d`(PRIVATE). `CNDCAM_WITH_CUDA=ON` 이면 `cudawarping` 도
- Threads

구현에서 직접 사용하는 OpenCV 기능:

- `cv::FileStorage`(캘리브레이션 파일 읽기·쓰기)
- `cv::initUndistortRectifyMap`, `cv::remap`(CUDA 빌드는 `cv::cuda::remap`)
- 재캘리브레이션 측정: `cv::goodFeaturesToTrack`, `cv::cornerSubPix`, `cv::matchTemplate`

## 10. 파일 구성

```text
cndcam_rectify/
├─ include/cndcam/
│  ├─ rectify.hpp                 # Undistorter, Rectifier, RectifyDevice
│  ├─ rectify_params.hpp          # 캘리브레이션 파일 읽기·쓰기·검증, 모드 선택
│  ├─ rectify_correction.hpp      # RectifyCorrection 적용·합성·저장, Recalibrator
│  ├─ recalibration_session.hpp   # RecalibrationSession, 행 오차 판정
│  └─ live_rectification.hpp      # LiveRectification (실행 중인 정렬의 연결점)
├─ src/
│  ├─ rectify.cpp
│  ├─ rectify_params.cpp
│  ├─ rectify_correction.cpp
│  ├─ recalibration_session.cpp
│  ├─ live_rectification.cpp
│  └─ rectify_cuda_backend.{hpp,cpp}
├─ cmake/
│  └─ cndcam_rectifyConfig.cmake.in
├─ CMakeLists.txt
├─ DESIGN.md
└─ README.md
```

## 11. 현재 구현의 한계

현재 구현 기준으로 알아둘 점:

- 입력 포맷 지원이 제한적이다.
  - `BGR8`, `RGB8`, `GRAY8`만 지원
- 입력 해상도는 캘리브레이션 모드의 창과 정확히 같아야 한다.
- 재캘리브레이션은 오른쪽 카메라의 pitch, roll, 수직 배율만 잰다. 수직축 회전(yaw)은 행 방향 이동이라 depth 변화와
  구분되지 않아, 알려진 거리의 타깃 없이는 잴 수 없다.
- 출력은 객체 내부 버퍼를 재사용하므로, 다음 처리 호출 전에 소비하는 편이 안전하다.


## 12. 한 줄 요약

`cndcam_rectify`는 외부에서 계산된 스테레오 캘리브레이션을 읽고 써서 런타임에 적용해, raw stereo 영상을 depth 계산 가능한 rectified 입력으로 바꾸고, 틀어진 정렬을 보정하는 SDK의 정렬 계층이다.
