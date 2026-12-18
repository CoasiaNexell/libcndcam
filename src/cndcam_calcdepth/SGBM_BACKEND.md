# SGBM 스테레오 백엔드 — 구현 설계

대상 코드: `cndcam_calcdepth/src/backends/sgbm_stereo_backend.{hpp,cpp}`
역할: **정렬된 좌/우 스테레오 이미지 → SW 시차(disparity) → 메트릭 거리(depth)** 를 계산하는 `ICalcDepth` 구현체.
성격: **정렬된 좌우 영상에서 시차와 depth를 계산하는 백엔드. CPU에서 돌고, CUDA 빌드에서는 GPU에서 돈다(§12). NSDNet과 함께 선택 가능.**

> 이 문서는 SGBM 백엔드 **자체의 구현**을 설명한다. 라이브러리 전체 구조와 파이프라인 경계는 [DESIGN.md](DESIGN.md)를 참고한다.

---

## 1. 위치와 인터페이스

`ICalcDepth`(공통 스테레오→뎁스 인터페이스)를 구현한다. `IDepthCamera`(HW가 depth를 직접 내보내는 카메라)와 대비되는, **SW로 depth를 계산**하는 경로.

```
ICalcDepth (icalc_depth.hpp)
  ├─ open(StereoParams)        : 파라미터로 SGBM/WLS 구성
  ├─ calc(left,right,out)      : 좌/우 ImageBuffer → Frame(color+depth)
  ├─ intrinsics()              : 좌(정렬) 카메라 내부파라미터
  ├─ setFilterParams(StereoParams) : 런타임 필터 재구성(재오픈 없이). 기본 no-op, SGBM 이 오버라이드 (§10)
  └─ close() / isOpen()
```

생성은 팩토리로: `createCalcDepth("sgbm")` → `SgbmStereoBackend`. (`factory.cpp`)

```mermaid
flowchart TB
    subgraph NODE["호출 애플리케이션"]
        WK["워커 스레드<br/>calc() 호출 → 발행"]
    end
    subgraph LCD["cndcam_calcdepth"]
        ICD["ICalcDepth<br/>(open / calc / intrinsics)"]
        SGBM["SgbmStereoBackend"]
        EXT["NSDNet<br/>(TensorRT)"]
        ICD -.->|구현| SGBM
        ICD -.->|구현| EXT
    end
    WK -->|"createCalcDepth('sgbm')"| ICD
    LR["좌/우 정렬 이미지<br/>ImageBuffer"] --> SGBM
    SGBM --> FR["Frame<br/>color BGR8 + depth Z16<br/>+ intrinsics"]
```

## 2. 입출력 계약

**입력** — `calc(left, right, ...)`: 정렬된 좌/우 `ImageBuffer`.
- 지원 포맷: `BGR8` / `RGB8` / `GRAY8` (내부에서 그레이로 변환해 매칭).
- **전제: 좌/우는 이미 rectified**(왜곡 제거 + 에피폴라 수평 정렬). 런타임 정렬은 상류 `cndcam_rectify`가 담당한다. 이 전제가 깨지면(수직 미정렬) 매칭이 전면 실패한다.

**출력** — `Frame out`:
- `color` : 좌 이미지(BGR8). 좌 입력이 비면 검은 프레임.
- `depth` : `Z16`(CV_16UC1), 1 unit = 1mm(`depth_scale=0.001`). 무효 픽셀 = 0.
- `confidence` : `GRAY8`(CV_8UC1), 0=무효/최저 · 255=최대. depth 와 픽셀 정렬(동일 업스케일·크롭). WLS 사용 시 `getConfidenceMap()`, 아니면 유효 시차 마스크.
- `intrinsics` : 좌(정렬) 카메라 기준, `distortion_model=None`(정렬 입력이므로 왜곡 0).
- `timestamp_ns`(steady_clock), `seq`(증가 카운터).

## 3. 클래스 구조 (`sgbm_stereo_backend.hpp`)

```cpp
bool       is_open_;
int        width_, height_;      // open 시 기본 해상도(실제는 입력 크기 사용)
double     baseline_m_;          // 정렬 baseline [m]
double     downscale_;           // 연산 다운스케일 (0,1]
Intrinsics intr_;                // 좌(정렬) 내부파라미터
cv::Ptr<cv::StereoSGBM> sgbm_;   // 좌 기준 매처
int        nd_, min_disp_;       // 크롭 폭 계산용
bool       crop_;                // 좌측 시차 무효 띠 크롭
// disparity 단계 후처리(옵션, 매처 결합)
enum class DispFilter { None, WLS };
DispFilter                                disp_filter_;
double                                    conf_threshold_; // WLS confidence 마스킹 [0,1]
cv::Ptr<cv::StereoMatcher>                right_matcher_;  // WLS 우 매처(open 에서 항상 생성)
cv::Ptr<cv::ximgproc::DisparityWLSFilter> wls_;
std::mutex filter_mtx_;          // calc() ↔ setFilterParams() 필터 제어값 경합 가드
uint64_t   seq_;
```

## 4. `open()` — 구성

1. `baseline_m_`, `downscale_`((0,1]로 클램프) 저장.
2. **`intr_ = left_intrinsics`**. `fx==0`이면 경고 후 추정값(`fx≈width*0.8`) 사용 → **메트릭 depth 부정확**. 정확한 값은 정렬 fx(캘리브 P1[0][0])를 넘겨야 함.
3. `depth_scale=0.001`, `distortion_model=None` 고정.
4. **SGBM 생성**: `num_disparities`는 16의 배수로 보정, `block_size`는 홀수 보정. `P1=8·bs²`, `P2=32·bs²`(1채널 그레이 표준). 모드 `MODE_SGBM_3WAY`(속도/품질 균형). 나머지(`disp12MaxDiff`, `preFilterCap`, `uniquenessRatio`, `speckle*`)는 파라미터로 주입.
5. **disparity 필터 선택**: `disp_filter`("none"|"wls"). WLS 매처(`createDisparityWLSFilter`+`createRightMatcher`)는 **항상 미리 생성**(런타임에 `disp_filter:=wls` 전환 가능하도록, §10) — 실제 사용은 `disp_filter_` 가 게이트하므로 미사용 시 비용 없음. `conf_threshold>0`(WLS)면 신뢰도 마스킹.
6. `crop` 저장(좌측 무효 띠 크롭). 백엔드는 후처리 필터(median/temporal 등)를 갖지 않는다. 필터는 호출자가
   [cndcam_depthfilter](../cndcam_depthfilter/DESIGN.md)로 `Frame::depth`/`Frame::disparity` 에 건다.

## 5. `calc()` — 파이프라인 (단계별)

```mermaid
flowchart TB
    IN["left / right<br/>(ImageBuffer)"] --> GRAY["toGray()<br/>→ gl, gr (CV_8UC1)<br/>크기 불일치/빈입력이면 실패"]
    GRAY --> DS{"downscale &lt; 1 ?"}
    DS -->|yes| RES["resize INTER_AREA → cl, cr<br/>sx = cl.cols / gl.cols"]
    DS -->|no| PASS["cl,cr = gl,gr (sx = 1)"]
    RES --> CMP["sgbm_.compute(cl,cr)<br/>→ disp16 (CV_16S, 1/16 고정소수점)"]
    PASS --> CMP
    CMP --> WQ{"disp_filter?"}
    WQ -->|wls| WLS["right_matcher_.compute → dispR<br/>wls_.filter(disp16, cl, dispR)<br/>(+conf_threshold 마스킹)"]
    WQ -->|none| SKIP["disp_use = disp16"]
    WLS --> ZC
    SKIP --> ZC["시차→거리<br/>Z = (fx·sx)·baseline / d<br/>d = disp/16 · d&gt;0 · 0&lt;Z&lt;65535mm<br/>+ disparity(출력 px) = d / sx"]
    ZC --> UP["resize INTER_NEAREST<br/>→ 원본 해상도 depth · disparity<br/>(Z는 해상도 불변 → 값 복제)"]
    UP --> CROP{"crop?"}
    CROP -->|on| CRP["좌측 무효 띠 crop<br/>폭 ⌈(min_disp+nd)/sx⌉<br/>intr_.cx 보정"]
    CROP -->|off| WRAP
    CRP --> WRAP["wrapFrame(color BGR8, depth Z16,<br/>confidence, disparity F32)<br/>+ intrinsics / baseline / timestamp / seq"]
```

단계 요약: `toGray → (downscale) → SGBM compute → (wls) → 시차→거리·disparity → 원해상도 복원 → (crop) → Frame 조립`.
- **disparity 필터**(옵션): wls=우 매처 1회 추가. `Frame.depth` 는 WLS(와 confidence 마스크)를 거친 결과다.
- **출력**: `Frame.depth`(Z16 mm), `Frame.disparity`(DISPARITY_F32, depth 와 같은 격자·출력 px 단위, 0=무효),
  `Frame.disparity_baseline_m`. 따라서 `Z = intrinsics.fx · disparity_baseline_m / disparity` 가 성립한다.
- **crop**(옵션): 좌측 `num_disparities` 만큼의 시차 무효 띠를 잘라 `intr_.cx` 를 보정(폭은 다운스케일 반영).

## 6. 시차 → 거리 수식과 다운스케일 불변성

기본식: `Z = fx · baseline / d` (fx[px], baseline[m], d[px] → Z[m]). 코드는 mm로: `fxb_mm = (fx·sx)·baseline·1000`, `Z = fxb_mm / d`.

**다운스케일해도 메트릭 depth가 보존되는 이유**: 배율 `s`로 축소하면 유효 초점거리 `fx·s`, 시차 `d·s`가 함께 줄어
```
Z = (fx·s)·baseline / (d·s) = fx·baseline / d   (불변)
```
그래서 코드는 축소 이미지에서 나온 시차 `d`에 대해 `fx·sx`(sx=실제 배율)를 곱해 정확한 Z를 구한다. depth는 최종적으로 원본 해상도로 최근접 확대(값은 물리량이라 복제해도 무방).

## 7. 파라미터 레퍼런스 (`StereoParams`)

| 파라미터 | 기본 | 영향 |
|---|---|---|
| `baseline_m` | 0.06 | 거리 스케일. 정렬 baseline 실측값 필수 |
| `left_intrinsics.fx` | 0(추정) | 거리 스케일. 정렬 fx(P1[0][0]) 필수 |
| `min_disparity` | 0 | 탐색 시작 시차(원거리 상한) |
| `num_disparities` | 128 | 탐색 폭(16배수). **Z_min = fx_eff·B/num_disp**. 클수록 근거리↑·비용↑·좌측 무효띠↑ |
| `block_size` | 5(홀수) | 매칭 창. 클수록 매끈·둔감, 작을수록 디테일·노이즈 |
| `downscale` | 1.0 | (0,1] 연산 축소. 메트릭 보존, 비용 ∝ s² |
| `uniqueness_ratio` | 10 | 최적/차선 마진%. ↑=애매매칭 제거(노이즈↓,홀↑) |
| `speckle_window_size` | 100 | speckle 영역(0=off) |
| `speckle_range` | 32 | speckle 허용 변동 |
| `disp12_max_diff` | 1 | 좌우 일관성 허용(−1=off) |
| `pre_filter_cap` | 63 | x-sobel 프리필터 클램프 |
| `crop` | false | 좌측 시차 무효 띠 크롭 + `cx` 보정. 폭 = ⌈(min_disp+num_disp)/downscale⌉ |
| `disp_filter` | "none" | disparity 필터의 정식 선택자: `none`/`wls`. ⚙런타임 |
| `wls_lambda` | 8000 | WLS 평활 강도(↑ 부드럽게). ⚙런타임 |
| `wls_sigma` | 1.5 | WLS 경계(색) 민감도. ⚙런타임 |
| `conf_threshold` | 0 | WLS confidence 마스킹 [0,1] (>0=신뢰도 낮은 픽셀 무효 → 정확도↑/완성도↓). ⚙런타임 |

> ⚙런타임 = `setFilterParams()` 로 재오픈 없이 변경 가능(§10). 나머지(fx/baseline/num_disparities/downscale 등)는 매처 재생성이 필요해 재오픈 대상.

> **왜 WLS 는 여기(백엔드)에 있고 cndcam_depthfilter 가 아닌가**: WLS 는 **시차 도메인 + 매처 결합**(우 매처·스테레오 쌍·좌 가이드 필요)이라 SGBM 전용이다. 매처와 무관한 후처리(temporal, hole fill 등)는 [cndcam_depthfilter](../cndcam_depthfilter/DESIGN.md)의 함수로, 호출자가 출력에 직접 건다.

## 8. 전제 · 제약

- **정렬 입력 필수**: 좌/우 수직 정렬(<1px)이 안 되면 매칭이 전면 실패한다.
- **좌 기준 → 좌측 무효 밴드**: 좌영상 왼쪽 `≈num_disparities`px는 우영상 대응이 없어 무효(검정). 정렬 테두리와 함께 남는다.
- **저질감 면 홀**: 텍스처 없는 벽·단색면은 매칭점이 없어 홀. 패시브 스테레오의 물리적 한계(WLS로 완화하나 완전 제거 불가).
- **비동기 스테레오 주의**: 좌/우 셔터가 안 맞으면(웹캠 등) 움직이는 물체에서 오매칭.
- **백엔드 선택**: SGBM(CPU, CUDA 빌드는 GPU)과 NSDNet은 같은 `ICalcDepth` 인터페이스와 파이프라인을 사용한다. `external`은 NSDNet의 별칭이다.

## 9. 성능 특성

- SGBM 비용 ≈ `픽셀수 × num_disparities`. → `downscale`(픽셀 s² 절감)와 `num_disparities` 최소화가 두 주요 레버.
- **WLS on = 우 매처 1회 추가**(≈ SGBM 1회 더). downscale로 상쇄 권장.
- 상태 유지형(`sgbm_`/`wls_` 재사용) — `calc()` 호출마다 재생성하지 않음. `wls_`/`right_matcher_` 는 open 에서 항상 생성(런타임 wls 전환 대비). 프레임 전달과 스레드 구성은 호출 애플리케이션이 담당하고, 백엔드는 런타임 필터 변경(§10)만 위해 `filter_mtx_` 로 최소 동기화한다.

## 10. 런타임 필터 재구성 (`setFilterParams`)

**재오픈 없이** disparity 단계 파라미터를 라이브로 바꾼다. 호출 애플리케이션이 값이 바뀐 `StereoParams` 로 `setFilterParams()` 를 호출한다.

- 대상: `disp_filter`, `conf_threshold`, `wls_lambda`/`wls_sigma`. 매처 재생성이 필요한 값(fx/baseline/num_disparities/block_size/downscale)은 **비대상** — 재실행 필요.
- 구현: `filter_mtx_` 로 보호하며 스칼라 제어값만 갱신. `wls_`/`right_matcher_` 는 open 에서 이미 생성돼 있어 `disp_filter:=wls` 전환이 즉시 가능.
- `calc()` 는 프레임 시작 시 `filter_mtx_` 로 제어값을 **스냅샷**해 그 프레임 내 일관성을 보장(워커 스레드 ↔ 파라미터 콜백 스레드 경합 방지).
- 반영 확인: 갱신 시 `[SgbmStereoBackend] setFilterParams dispFilter=…` 로그를 사용한다.

## 11. 관련 문서
- [DESIGN.md](DESIGN.md) — cndcam_calcdepth 라이브러리 전체(인터페이스/팩토리/백엔드 구성)
- [../cndcam_core/DESIGN.md](../cndcam_core/DESIGN.md) — 공통 타입(ImageBuffer/Frame/Intrinsics/PixelFormat)

## 12. CUDA 경로 (빌드 구성에 따라 결정)

계산 위치는 빌드가 정한다. 런타임 선택 옵션은 없다.

- `CNDCAM_WITH_CUDA=ON` 이고 OpenCV 에 `cudastereo`(opencv_contrib) 가 있으면 `CNDCAM_SGBM_CUDA` 로 빌드되고, SGBM 은 항상 GPU 에서 매칭한다. 실행 시 CUDA 장치가 없을 때만 CPU 로 돈다(경고 1회).
- 그 외 빌드(Windows, CUDA 없는 x86 포함)는 CPU 뿐이고 동작은 이전과 같다.
- `sgbmCudaAvailable()` 은 어느 쪽인지 알려 주는 정보용이다. `Frame::depth_compute`(`Cpu`/`Cuda`) 와 open 로그(`[SgbmStereoBackend] device=…`) 에도 남는다.

입출력:

| 입력 | 출력 |
|---|---|
| host 쌍 (`calc()`, `StereoPipeline` 에 host 프레임) | GPU 로 올려 계산하고 host `depth`·`color`·`confidence`·`disparity` 로 돌려준다. CPU 경로와 같은 모양이라 host 를 읽는 호출(python, tutorial, ros2 의 host 경로) 은 그대로 동작한다 |
| device 쌍 (`calcCuda`/`calcCudaWithLease`, 소스가 device 프레임을 주는 `StereoPipeline`) | `Frame::cuda_depth`·`cuda_color`·`cuda_disparity` (host `depth`·`color` 는 비어 있음, 필요하면 `StereoPipeline::copyDepthToHost`) |

`ICalcDepth::deviceOutputForHostInput()` 이 false 라서 `StereoPipeline` 은 host 쌍을 device 로 옮기지 않고 host 로 정렬해 `calc()` 를 부른다.

매처는 `cv::cuda::StereoSGM`(census 9×7) 로, CPU 의 `StereoSGBM` 과 다르다.

| `StereoParams` | CUDA 경로 |
|---|---|
| `num_disparities` | 64·128·256 으로 올림(96 → 128). crop 폭도 이를 따른다 |
| `sgbm_mode` | `hh`·`sgbm`·`default` → 8방향(MODE_HH), 그 외 → 4방향(MODE_HH4). 8방향은 매칭 크기(downscale 후) × disparity × 8 이 INT_MAX 를 넘으면 cv::cuda::StereoSGM 버퍼가 넘쳐 매 프레임 실패하므로, 그 크기에서는 MODE_HH4 로 다시 만들고 크기마다 경고 1회(`sgbm_cuda_limits.hpp`). 크기가 바뀌면 다시 판정 |
| `sgbm_cuda_p1`, `sgbm_cuda_p2` | P1/P2 (기본 10/120). CPU 의 8·32×block² 와 별개 |
| `uniqueness_ratio`, `disp12_max_diff`, `min_disparity`, `downscale`, `crop` | 그대로 |
| `block_size`, `pre_filter_cap`, `speckle_*` | 적용 안 됨 |
| `disp_filter`(WLS), `conf_threshold` | 적용 안 됨. 대신 cndcam_depthfilter(CUDA) 를 쓴다 |

- confidence 는 유효 마스크(255/0)다.
