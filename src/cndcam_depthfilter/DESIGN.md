# cndcam_depthfilter 설계·구현 문서

> CNDCAM SDK 의 **depth 후처리 필터 라이브러리**. 응용(뷰어, 사용자 코드)이
> 직접 호출하는 함수 모음이다. 필터는 모두 **disparity(px) 도메인**에서 동작하고,
> depth(Z16)는 `toDisparity()` / `toDepth()` 로 오간다. 호스트(OpenCV `cv::Mat`) 구현이
> 기준이고, 같은 함수의 CUDA 버전(`cv::cuda::GpuMat`)이 함께 있다.
>
> 관련: 공통 타입 [DESIGN.md](../cndcam_core/DESIGN.md),
> 표시 소비자 [DESIGN.md](../cndcam_imageviewer/DESIGN.md),
> depth 계산 [DESIGN.md](../cndcam_calcdepth/DESIGN.md).

---

## 목차

1. [역할과 원칙](#1-역할과-원칙)
2. [왜 disparity 도메인인가](#2-왜-disparity-도메인인가)
3. [공개 API](#3-공개-api)
4. [필터별 동작](#4-필터별-동작)
5. [상태가 있는 필터: TemporalFilter](#5-상태가-있는-필터-temporalfilter)
6. [권장 순서와 조합](#6-권장-순서와-조합)
7. [CUDA 버전](#7-cuda-버전)
8. [소비자](#8-소비자)
9. [테스트](#9-테스트)
10. [빌드와 패키징](#10-빌드와-패키징)

---

## 1. 역할과 원칙

- **라이브러리는 원본만 내보낸다.** CND 칩은 `Frame::depth`(Z16 mm)를, 호스트 스테레오(SGBM, NSDNet)는
  `Frame::depth` 와 `Frame::disparity`(float px)를 내보낸다. 어느 생산자도 후처리 필터를 걸지 않는다.
  두 경우 모두 `Frame::disparity_baseline_m` 를 채우므로 `intrinsics.fx` 와 함께 f·B 를 알 수 있다.
- **필터는 이 모듈의 함수로만 제공한다.** 뷰어와 사용자 앱이 같은 함수를 직접 호출한다.
  어떤 필터를 어떤 순서·파라미터로 쓸지는 호출자가 정한다. 라이브러리에는 필터 설정 파일 포맷이 없다.
- **입력·출력 계약:** disparity 는 `CV_32FC1` px, 0 이 무효다. 입력에서 0 이하·NaN 은 무효로 보고
  출력에서 0 으로 만든다. 모든 함수는 `cndcam::Status` 를 돌려주고, 잘못된 타입·범위는 `InvalidParam` 이다.
- **알고리즘 출처:** 같은 칩 계열 벤더 호스트 SDK 의 필터 동작을 장치 없이 블랙박스로 관측해, 같은 결과를
  내도록 새로 작성했다. 벤더 구현의 정수 반올림·처리 순서에서 오는 부작용(올림 bias, 방향 비대칭, 테두리
  제거)은 따르지 않았다. 벤더 라이브러리를 링크하거나 그 코드를 옮기지 않는다.

## 2. 왜 disparity 도메인인가

```
  노이즈
    ▲                                   σZ = Z²/(f·B) · σd   (depth 에서는 거리 제곱으로 커짐)
    │                               ╱
    │  고정 δ(mm) ─ ─ ─ ─ ─ ─ ╳ ─ ─ ─   ← 이 거리 너머에서는 δ 가 노이즈보다 작아 필터가 무력
    │                    ╱
    │ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─   σd (disparity 에서는 거리와 무관하게 거의 일정)
    └──────────────────────────────────▶ 거리 Z
```

- 스테레오 매칭 오차는 disparity 에서 거의 일정하다. 임계값 하나(px)가 모든 거리에 맞는다.
- 평면은 영상 좌표에서 disparity 가 u, v 의 1차식이다. disparity 에서 평균해도 평면이 평면으로 남는다.
- baseline 이 짧은 장치(20 mm 급)일수록 mm 고정 임계의 문제가 커진다.

## 3. 공개 API

헤더 `cndcam/disparity_filter.hpp`, namespace `cndcam::depthfilter`.

| 구분 | 함수 / 타입 |
|---|---|
| 변환 | `DispScale{fb_px_mm}`, `DispScale::fromCalibration(fx_px, baseline_m)`, `toDisparity(z16, depth_scale, scale, d)`, `toDepth(d, scale, depth_scale, z16)` |
| 상태 없는 필터 | `edgePreserving(d, EdgePreservingParams)`, `holeFill(d, HoleFillParams)`, `threshold(d, scale, min_m, max_m)`, `decimate(d, factor, out)`, `subsample(d, factor, small)`, `applySubsampled(d, small, factor, ApplySubsampledParams)` |
| 상태 있는 필터 | `class TemporalFilter { process(d); reset(); setParams(); params(); }` (pimpl) |

파라미터는 기본값을 가진 구조체다. 모든 길이는 disparity px 단위다.

## 4. 필터별 동작

| 필터 | 동작 | 기본값 | 비고 |
|---|---|---|---|
| `edgePreserving` | 4-이웃 비등방 확산: 한 단계에 d += λ·Σ exp(−Δ²/σ²)·Δ. 모든 픽셀이 이전 단계 값을 읽는다(Jacobi) | 1 회, σ 3.84 px, λ 0.1 | 작은 차이는 평균되고 큰 차이(경계)는 거의 움직이지 않는다. λ ≤ 0.25 |
| `holeFill` | 행 방향, 이어서 남은 구멍을 열 방향으로 채운다. 양 끝에 유효 픽셀이 있고 `max_width` 이하인 구간만. 양 끝 차이가 `max_diff_px` 이하면 선형 보간, 넘으면 작은 disparity(먼 쪽) | 1.0 px, 16 px | 선의 시작·끝에 닿은 구멍은 채우지 않는다. 행마다 따로 정하므로 긴 구간을 허용하면(`max_width` 0) 행마다 채움 여부가 달라 가로 줄무늬가 생길 수 있다 |
| `threshold` | Z 가 [min_m, max_m] 밖인 픽셀을 무효로. 0 은 그 방향 제한 없음 | — | f·B 로 disparity 범위로 바꿔 비교 |
| `decimate` | 블록마다 한 픽셀 선택: (x·f + f/2, y·f + f/2). 출력 크기는 W/f, H/f 를 각각 4의 배수로 내림 | — | 노이즈는 줄지 않는다(표시용 축소) |
| `subsample` / `applySubsampled` | 블록 median 으로 축소 → (호출자가 작은 맵에 필터) → 유효 꼭짓점만 쓰는 bilinear 로 원해상도에 반영. \|d − up\| < `threshold_px` 인 픽셀만 바꾸고, 먼 픽셀은 자기 값을 유지 | 8 px, 구멍 채우지 않음 | 필터 비용을 약 1/f² 로 줄이는 용도 |

## 5. 상태가 있는 필터: TemporalFilter

- 픽셀마다 직전 출력 하나를 기억한다. 유효 입력이 직전 출력과 `reset_threshold_px` 이내면
  `alpha·new + (1−alpha)·prev`, 아니면 새 값으로 다시 시작한다(움직임·경계 이동).
- 무효 입력은 직전 출력을 `hole_persist_frames` 프레임까지 유지하고, 그 뒤에는 히스토리를 지운다.
- 크기가 다른 프레임이 오면 자동으로 처음부터 시작한다. `reset()` 은 히스토리를 지운다.
- **스트림마다 객체 하나**를 둔다. 같은 객체를 두 스트림(또는 2D·3D 두 뷰)에 쓰면 히스토리가 섞인다.
- 기본값 α 0.4, reset 2 px, 구멍 1 프레임. reset 은 카메라와 무관한 한 값이다. 정지 노이즈보다 충분히 크고, 움직이는 물체와 배경의 시차 차보다 작아야 잔상이 남지 않는다.

## 6. 권장 순서와 조합

뷰어 기본 체인(`cndcam_imageviewer/src/disparity_chain.hpp`)의 순서:

```
toDisparity → decimate → threshold → edgePreserving → holeFill
            → TemporalFilter → toDepth
```

- 무효화하는 필터(threshold)를 채우는 필터(holeFill)보다 앞에 두면 채움이 잘못된 값으로
  번지지 않는다.
- 정확도 우선(측정): holeFill 끔. 완전성 우선(표시): holeFill 켬.
- 비용을 줄이려면 `subsample` → (edge/hole) → `applySubsampled` 로 감싼다.

## 7. CUDA 버전

- 헤더 `cndcam/disparity_filter_cuda.hpp`, namespace `cndcam::depthfilter::cuda`. 이름·파라미터·결과가
  호스트와 같고 `cv::cuda::Stream` 인자를 받는다. `cuda::TemporalFilter` 는 히스토리를 장치 메모리에 둔다.
- 정수 결과(마스크, 구멍 구간, 블록 선택, depth 단위)는 호스트와 정확히 같고, float 값은 수 ulp 이내다
  (합산 순서 차이). `--fmad=false` 로 FMA 축약을 끄고, 변환은 호스트처럼 double 로 계산한다.
- 임시 버퍼는 라이브러리 전용 stream-ordered 메모리 풀에서 받는다(응용의 기본 풀 설정은 건드리지 않는다).
- `CNDCAM_WITH_CUDA=OFF` 로 빌드해도 함수는 있고 `NotSupported` 를 돌려준다. `cuda::available()` 로 구분한다.

## 8. 소비자

| 소비자 | 사용 |
|---|---|
| `cndcam_imageviewer` | Depth > Post-Processing 패널. 2D·3D 각각 설정과 TemporalFilter 를 가진다. 호스트 경로는 `applyDispChainHost()`, CUDA-GL 경로는 `filterCudaDepth()` 가 같은 순서로 호출한다. |
| 사용자 코드 | README 의 예와 같이 직접 호출 |

`cndcam_calcdepth` 와 `cndcam_depthcam` 은 이 모듈을 쓰지 않는다(엔진은 필터를 걸지 않는다).

## 9. 테스트

- `tests/test_disparity_filter.cpp`: 변환 왕복(100 mm–20 m 전 값), 각 필터의 경계 조건·모드·파라미터 오류.
- `tests/test_disparity_filter_cuda.cpp`(CUDA 빌드): 같은 입력으로 호스트·장치 결과 비교. 장치가 없으면 skip(77).

## 10. 빌드와 패키징

- 타깃 `cndcam::depthfilter`(공유 라이브러리 `cndcam_depthfilter`). 공개 의존: `cndcam::core`(Status, header-only),
  OpenCV `core`/`imgproc`(헤더가 `cv::Mat` 을 노출). CUDA 빌드는 `CUDA::cudart` 를 PRIVATE 로 링크한다.
- 패키지 config 는 `find_dependency(OpenCV)` 와 `find_dependency(cndcam_core)` 를 부른다.
