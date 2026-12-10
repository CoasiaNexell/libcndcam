# 카메라 프로파일과 검증 기준

> 카메라마다 물리적 동작 범위가 다르다. 이 문서는 `cndcam_core` 가 모델별로 들고 있는
> **`ProductProfile` 수치**와, 그것이 뎁스 검증 기준(`ValidationCriteria`)으로 어떻게
> 연결되는지를 정리한다.
>
> 관련: [depth_metrics 설명](DESIGN.md#7-핵심-알고리즘--depth_metrics).

---

## 배경 — 왜 프로파일인가

`ValidationCriteria` 기본값(`cndcam_core/depth_metrics.hpp`)은 다음과 같다:

| 기준 | 기본값 | 성격 |
|---|---|---|
| `min_valid_ratio` | 0.30 | 유효 픽셀 최소 비율 |
| `plausible_min_m` | 0.10 | p01 하한 (sane 최소) |
| `plausible_max_m` | 16.0 | p99 상한 (여러 카메라 안전 상한) |
| `expected_distance_m` | 0.0 | (선택) 알려진 타깃 거리 검증 |

이 값은 **"뎁스가 깨졌나(broken)"를 보는 관대한 정상성(plausibility) 검사**용이다. 특정 카메라의
**모델별 소프트웨어 기준**으로 좁혀 검증하려면 아래 프로파일 수치를 쓴다.

`defaultValidationCriteria(model)`(`types.hpp`)이 그 연결을 담당한다 — 모델의
`ProductProfile::min_depth_m` / `max_depth_m` 를 각각 `plausible_min_m` / `plausible_max_m` 로
옮겨 담는다. 검증 도구는 이 함수로 모델 기본 기준을 얻고, 필요하면 개별 항목만 덮어쓴다.

> **정상성 ≠ 품질**: 이 검사는 "출력이 물리적으로 말이 되나"를 본다. "최적 구간 내 정확도"는
> 별개 개념으로, `expected_distance_m`(알려진 평면 타깃)으로만 부분 검증한다.

---

## 프로파일 표

이 표는 `types.hpp::getProductProfile()`의 **소프트웨어 기본값**이다. 카메라의 보증 성능이나
하드웨어 지원 모드 전체를 나타내지 않는다. 실제 모드는 장치/드라이버 열거 결과를 확인한다.

| 모델 | backend | 기본 해상도/FPS | baseline (m) | 검증 하한 (m) | 검증 상한 (m) |
|---|---|---|---|---|---|
| CND100 | `Dcam` (`cnd_usb`) | 1280×720 / 30 | 0.06021 | 0.3 | 10.0 |
| CND110 | `Dcam` (`cnd_usb`) | 1280×720 / 30 | 0.0199075 | 0.1 | 1.0 |
| CNS100 | `GmslStereo` (`cns_gmsl`) | 1920×1080 / 30 | 0.06 | 0.3 | 10.0 |
| CNS101 | `GmslStereo` (`cns_gmsl`) | 1920×1080 / 30 | 0.02 | 0.1 | 3.0 |

CND와 CNS 모두 `DeviceModel`과 `ProductProfile`에 등록되어 있다. CNS의 기본 장치 번호는
왼쪽 101, 오른쪽 100이다. CNS 뎁스는 `StereoPipeline` 경로에서 생성한다.

`defaultValidationCriteria(model)`은 위 하한/상한을 각각 `plausible_min_m`과
`plausible_max_m`에 복사한다. 실제 측정 환경에 맞춰 호출자가 조정할 수 있으며, 통과만으로
정확도나 제품 성능을 보증하지 않는다.
