# Nexell SW ISP 사용자 가이드 0.10.0

libnexell_swisp 0.10.0 · 2026-12-03

CNS 카메라(Jetson)의 화질 설정을 바꾸는 방법

**목차**

- [1. 개요](#1-개요)
- [2. 설치](#2-설치)
- [3. 프로파일](#3-프로파일)
- [4. ISP 설정 값 (isp_config)](#4-isp-설정-값-isp_config)
- [5. 이 장비에서만 바꾸기: overrides.yaml](#5-이-장비에서만-바꾸기-overridesyaml)
- [6. 용도별 설정: usage 프로파일](#6-용도별-설정-usage-프로파일)
- [7. 직접 만든 모듈 프로파일 (내부 빌드 전용)](#7-직접-만든-모듈-프로파일-내부-빌드-전용)
- [8. 앱에서 설정하기 (libcndcam)](#8-앱에서-설정하기-libcndcam)
- [9. cndcam-viewer에서 설정하기](#9-cndcam-viewer에서-설정하기)
- [10. 이전 뷰어 ISP preset에서 옮기기](#10-이전-뷰어-isp-preset에서-옮기기)
- [11. 문제 해결](#11-문제-해결)
- [부록 A. tuning (제품 고정값)](#부록-a-tuning-제품-고정값)

## 1. 개요

Nexell SW ISP는 CNS 카메라의 센서 RAW 영상을 Jetson GPU에서 컬러 영상으로 만드는 라이브러리다. libcndcam으로 CNS 카메라를 열면 SW ISP가 함께 동작하고, cndcam-viewer의 CNS 세션도 같은 SW ISP를 쓴다.

이 문서는 SW ISP를 **설치하고 화질 설정을 바꾸는 방법**을 다룬다. 함수별 설명은 [Nexell SW ISP API Reference 0.10.0](Nexell_SW_ISP_API_Reference_0.10.0_ko.md)를 본다.

| 기능 | 하는 일 | 바꿀 수 있는 것 |
|---|---|---|
| 자동 노출 (AE) | 밝기에 맞춰 노출 시간과 gain을 조절 | 목표 밝기, 노출 보정, flicker 주파수, 최대 노출·gain, metering 영역, 수렴 속도 |
| 자동 화이트밸런스 (AWB) | 조명 색온도를 추정해 회색을 회색으로 맞춤 | 켜기/끄기 (색 캘리브레이션이 있을 때만 동작) |
| 색 보정 (CCM) | 센서 색을 sRGB로 변환 | 켜기/끄기 |
| 톤 (Tone) | 밝기 곡선, contrast, 어두운 부분 lift | sRGB / gamma 곡선, contrast, lift, 어두운 쪽 toe |
| 노이즈 제거 (NR) | 밝기(luma) 노이즈와 색(chroma) 노이즈 제거 | 각각 켜기/끄기, 강도, 필터 반경, 밝기 NR 방식 |
| 샤프닝 (Sharpen) | 윤곽 강조 (보기용) | off / natural / crisp, 강도, 높은 gain에서 줄이는 정도 |
| 렌즈 shading 보정 | 렌즈 가장자리가 어두워지는 것을 보정 | 강도, 최대 보정 gain(높은 gain에서의 상한 포함) |

> 자동 초점(AF)은 지원하지 않는다. CNS 카메라는 고정 초점 모듈이다.

## 2. 설치

### 2.1 설치

Jetson(JetPack 6.2)에서 libcndcam을 빌드하기 **전에** 설치한다. 패키지는 libcndcam 레포에 들어 있다.

```bash
sudo apt install ./prebuilt/nexell_swisp/libnexell-swisp_0.10.0_arm64.deb
```

| 경로 | 내용 |
|---|---|
| `/usr/lib/libnexell_swisp.so.0.10.0` | 라이브러리 (SONAME `libnexell_swisp.so.0.10`) |
| `/usr/include/nexell/swisp/` | 헤더 |
| `/usr/lib/cmake/nexell_swisp/` | CMake 설정 (`find_package(nexell_swisp 0.10)`) |
| `/usr/share/nexell_swisp/profiles/` | 기본 프로파일 ([3장](#3-프로파일)). 패키지를 업데이트하면 새 파일로 바뀐다. |
| `/var/lib/nexell_swisp/` | 장비별 설정(`overrides.yaml`)을 두는 곳. 처음에는 비어 있고, 업데이트나 삭제를 해도 그대로 남는다. |
| `/var/lib/nexell_swisp/usage/` | 사용자가 만든 usage 프로파일(`<이름>.yaml`)을 두는 곳 ([6.1절](#61-직접-만든-usage-프로파일)). 처음에는 비어 있고, 업데이트나 삭제를 해도 그대로 남는다. |

> SW ISP 없이 libcndcam을 빌드하면 configure가 경고만 내고 **CNS 카메라 지원 없이** 빌드된다. CNS 카메라를 쓰려면 SW ISP를 먼저 설치한다.

### 2.2 버전 확인

- 패키지: `dpkg -s libnexell-swisp | grep Version`
- cndcam-viewer: About 창에 SW ISP 버전이 나온다.
- 앱: `nexell::swisp::libraryVersion()` (`nexell/swisp/version.hpp`)

libcndcam은 빌드할 때의 SW ISP minor 버전(0.10.x)과 함께 동작한다. **0.10.0은 0.9.x와 바이너리 호환이 아니다**(`IspConfig`가 바뀜). 0.9.x용으로 빌드한 libcndcam은 0.10.0을 설치한 뒤 `find_package(nexell_swisp 0.10)`으로 다시 빌드해야 한다. 패키지 이름이 같아서 0.10.0을 설치하면 0.9.x는 교체된다.

### 2.3 업데이트와 삭제

- 업데이트: 새 deb를 `sudo apt install`로 설치한다. `/usr/share/nexell_swisp/profiles/`(설치된 usage 파일 포함)는 새 파일로 바뀐다. `/var/lib/nexell_swisp/overrides.yaml`과 `/var/lib/nexell_swisp/usage/`의 사용자 파일은 그대로 남는다.
- 삭제: `sudo apt remove libnexell-swisp`. 이때도 `/var/lib/nexell_swisp/`의 파일(`usage/` 포함)은 남는다.
- `sudo apt purge libnexell-swisp`도 파일은 지우지 않는다. `/var/lib/nexell_swisp/usage/`와 `/var/lib/nexell_swisp/`는 비어 있을 때만 지운다.

## 3. 프로파일

SW ISP는 화질 설정을 프로파일에서 읽는다. 설치된 프로파일은 다음과 같다.

```
/usr/share/nexell_swisp/profiles/
├── overrides_example.yaml   overrides.yaml 예시
├── cns/
│   └── module.bin           설치된 프로파일 묶음: 공통 기본값, CNS 카메라 모듈(렌즈, 사용할 usage
│                            프로파일), 색 캘리브레이션, 센서 특성, tuning. 암호화·무결성 검사
└── usage/
    ├── view_low_light.yaml  사람이 보는 영상용, 200 lux 이하 (기본)
    └── view_high_light.yaml  사람이 보는 영상용, 400 lux 이상
```

`cns/module.bin`은 읽거나 고칠 수 없다. 한 바이트라도 바뀌면 카메라가 열리지 않고 로그에 `profile bundle: .../module.bin: integrity check failed (the file was changed or damaged); reinstall libnexell-swisp`가 나온다. 이때는 패키지를 다시 설치한다. 사용자가 바꾸는 값은 usage 프로파일([6장](#6-용도별-설정-usage-프로파일))과 `overrides.yaml`([5장](#5-이-장비에서만-바꾸기-overridesyaml))의 `isp_config`, 그리고 앱의 `IspConfig`다.

### 3.1 설정이 정해지는 순서

카메라를 열 때 아래 순서로 설정을 쌓는다. 각 단계는 **바꿀 키만** 적고, 같은 키가 있으면 나중 단계가 이긴다. 어느 단계에도 없는 키는 라이브러리 내장 기본값을 쓴다.

```mermaid
flowchart LR
    A["① 공통 기본값<br/>(module.bin)"] --> B["② CNS 모듈<br/>(module.bin)"]
    B --> C["③ usage 프로파일<br/>view_low_light / view_high_light"]
    C --> D["④ overrides.yaml<br/>이 장비에서만"]
    D --> E["⑤ 앱의 IspConfig<br/>열 때 / 스트리밍 중"]
    classDef user fill:#fff8e6,stroke:#d4a72c
    class D,E user
```

①~③은 설치된 파일(고치지 않음), ④⑤는 사용자가 바꾸는 곳이다. 같은 키는 오른쪽이 이긴다.

| 단계 | 파일 | 누가 바꾸나 |
|---|---|---|
| ① 공통 기본값 | `profiles/cns/module.bin` 안 | 바꿀 수 없음 (패키지가 관리) |
| ② 모듈 프로파일 | `profiles/cns/module.bin` 안의 CNS 모듈 | 바꿀 수 없음. 직접 만든 모듈은 내부 빌드 전용([7장](#7-직접-만든-모듈-프로파일-내부-빌드-전용)) |
| ③ usage 프로파일 | 모듈이 정한 것(CNS: `usage/view_low_light.yaml`), 또는 앱/뷰어가 고른 것: 설치된 `usage/`의 파일이나 사용자가 만든 `/var/lib/nexell_swisp/usage/<이름>.yaml` ([6장](#6-용도별-설정-usage-프로파일)) | 앱/뷰어에서 고름. 사용자 파일은 사용자가 만듦 |
| ④ 장비별 설정 | `/var/lib/nexell_swisp/overrides.yaml` (있을 때만, [5장](#5-이-장비에서만-바꾸기-overridesyaml)) | 장비 관리자 |
| ⑤ 앱 설정 | 앱이 넘기는 `IspConfig` ([8장](#8-앱에서-설정하기-libcndcam)) | 앱 개발자 |

> 설치된 프로파일(`/usr/share/nexell_swisp/profiles/`)은 고치지 않는다. 패키지를 업데이트하면 덮어써진다. 바꿀 값은 `overrides.yaml`이나 직접 만든 usage 프로파일(`/var/lib/nexell_swisp/usage/`)의 `isp_config`에 적는다.

### 3.2 두 종류의 설정: isp_config와 tuning

| 섹션 | 무엇 | 바꿀 수 있는 곳 | 적용 시점 |
|---|---|---|---|
| `isp_config` | 앱이 바꿀 수 있는 설정 (AE 목표 밝기, NR 강도·필터 반경, 샤프닝, shading 강도·상한, toe 등). 앱의 `IspConfig`와 같은 항목. [4장](#4-isp-설정-값-isp_config) | ①~⑤ 모두 | 열 때. 스트리밍 중에도 앱이 바꿀 수 있음(다음 프레임부터) |
| `tuning` | 제품에 맞춰 정해 둔 내부 상수. `module.bin` 안에 있고 **바꿀 수 없다**. [부록 A](#부록-a-tuning-제품-고정값) | 없음 (①②만) | — |

> 사용자 파일(usage 프로파일, `overrides.yaml`)에 `tuning` 섹션이 있으면 읽지 않고, 카메라를 열 때 파일과 키마다 경고를 남긴다(예: `overrides.yaml: tuning.ae.key.max_stops: ignored -- tuning is fixed in this build`).
>
> 0.10.0에서 NR 필터 반경·방식, shading 강도·상한, sharpen gain floor, toe의 10개 항목이 `tuning`에서 `isp_config`로 옮겨졌다. 0.9.x용 파일에 이 키들이 아직 `tuning`에 있으면, 카메라를 열 때 경고를 내고 그 파일의 `isp_config` 값으로 읽는다. 같은 파일의 `isp_config`에 같은 키가 있으면 `isp_config`가 이긴다. 다른 `isp_config`처럼, 앱이 `defaultOpenParams()`에서 시작해야 반영된다([8.1](#81-열-때)).

## 4. ISP 설정 값 (isp_config)

프로파일의 `isp_config:` 섹션과 앱의 `IspConfig`는 같은 항목이다. 아래 기본값은 `isp_defaults.yaml`의 값이다.

| 키 | 기본값 | 범위 | 설명 |
|---|---|---|---|
| `ae.enabled` | on | on / off | 자동 노출 |
| `ae.flicker_hz` | 60 | 0, 50, 60 | 조명 전원 주파수. 형광등 깜빡임이 보이지 않도록 노출 시간을 맞춤. 0은 끔 |
| `ae.exposure_max_us` | 16667 | µs | 최대 노출 시간. 짧으면 움직임 번짐이 줄고, 길면 어두운 곳 노이즈가 줄어듦 |
| `ae.exposure_min_us` | 0 | µs | 최소 노출 시간. 0은 장치의 최소값 |
| `ae.gain_max` | 16 | [1, 16] | 최대 gain |
| `ae.target` | 0.18 | (0, 0.9] | 목표 평균 밝기 (linear, 0.18 = 중간 회색) |
| `ae.ev_stops` | 0 | [-2, 2] | 노출 보정 (stop) |
| `ae.metering` | center | average, center | 밝기 측정 방식. center는 화면 중앙에 가중치 |
| `ae.roi` | `{x:0, y:0, w:1, h:1}` | 화면 비율 | 밝기를 측정할 영역 |
| `ae.speed` | 1 | [0.25, 2] | 수렴 속도 |
| `awb.enabled` | on | on / off | 자동 화이트밸런스. 모듈의 색 캘리브레이션이 있어야 동작 |
| `ccm.mode` | sensor | off, sensor | 색 보정. sensor는 캘리브레이션된 행렬 사용 |
| `tone.curve` | srgb | srgb, gamma | 밝기 곡선 |
| `tone.gamma` | 2.2 | | gamma 곡선일 때만 |
| `tone.contrast` | 0 | [0, 1] | 중간 톤 contrast |
| `tone.lift` | 0 | [0, 0.12] | 어두운 부분을 밝게 |
| `tone.toe_sigmas` | 0.17 | [0, 1] | 어두운 쪽 toe: black 근처 노이즈 점을 검게 누르는 정도(read noise sigma 단위). 0은 끔 |
| `shading.strength` | 1 | [0, 4] | 렌즈 shading 보정 강도. 0은 보정 안 함, 1은 측정한 렌즈 곡선 |
| `shading.gain_limit` | 4.6 | [1, 4.6] | 최대 보정 gain. 1이면 보정이 꺼짐 |
| `shading.high_gain_limit` | 4.6 | [1, gain_limit] | 센서 gain이 최대일 때의 보정 상한. 어두울 때 모서리 노이즈를 덜 키운다. gain_limit과 같으면 낮추지 않음 |
| `shading.high_gain_from_x` | 4 | [1, 16] | 보정 상한을 낮추기 시작하는 센서 gain(배율) |
| `chroma_nr.enabled` / `.strength` | on / 1.5 | [0, 3] | 색 노이즈 제거 |
| `chroma_nr.radius` | 3 | [1, 4] | 색 NR 필터 반경 |
| `chroma_nr.coarse_radius` | 2 | [0, 4] | 거친 단계의 색 NR 반경. 0은 끔 |
| `luma_nr.enabled` / `.strength` | on / 1 | [0, 3] | 밝기 노이즈 제거 |
| `luma_nr.method` | bilateral | bilateral, nlm | 밝기 NR 방식. nlm이 더 느림 |
| `luma_nr.radius` | 2 | [1, 4] | 밝기 NR 필터 반경. 설치된 usage 프로파일 2종은 4. 센서 모드에 따라 상한이 있음(아래) |
| `sharpen.profile` | off | off, natural, crisp | 샤프닝. depth 계산에 쓰는 영상에서는 끈다 (halo가 잘못된 매칭을 만듦) |
| `sharpen.strength` | 1 | [0, 2] | profile 강도에 곱하는 값 |
| `sharpen.gain_floor` | 0.5 | [0.01, 1] | 센서 gain x16에서 남는 샤프닝 강도의 비율(x2부터 줄어듦). 1이면 줄이지 않음 |
| `want_raw` | off | on / off | 컬러 영상과 함께 RAW도 받기 |

범위를 벗어난 값은 범위 안으로 맞춰서 적용한다. 앱에서 바꾼 경우에는 무엇을 어떻게 맞췄는지 결과(`IspApplyResult::adjusted`)로 알려 준다.

**센서 모드별 필터 반경 상한**: 큰 해상도 모드는 한 프레임 시간 안에 처리할 수 있는 필터 반경이 작다. 설치된 프로파일이 모드별 상한을 정한다(CNS: mode 0, 4000x3000에서 `luma_nr.radius` 최대 1). 이보다 큰 값은 열 때와 스트리밍 중에 상한으로 낮춰 적용하고 `adjusted`로 알린다(예: `luma_nr.radius: 4 is above what sensor mode 0 affords (1); set to 1`). 그래서 세션의 현재 설정(`ispConfig()`)은 실제로 적용된 값이다. 프로파일 기본값(`defaultOpenParams()`)은 모드와 상관없는 값(4)이다.

## 5. 이 장비에서만 바꾸기: overrides.yaml

한 장비의 카메라 설정 몇 개만 바꿀 때 쓴다. 설치된 프로파일 위에 덮이고, SW ISP를 업데이트해도 남는다.

### 5.1 만들기

```bash
sudo cp /usr/share/nexell_swisp/profiles/overrides_example.yaml /var/lib/nexell_swisp/overrides.yaml
sudo nano /var/lib/nexell_swisp/overrides.yaml
```

바꿀 키만 남기고 나머지는 지운다. 두 섹션을 쓸 수 있고 모두 생략할 수 있다.

| 섹션 | 내용 |
|---|---|
| `isp_config` | [4장](#4-isp-설정-값-isp_config)의 키. 앱이 설정한 값(⑤)이 이 위에 다시 덮인다. |
| `awb_calibration` | 이 장비 모듈의 색 캘리브레이션 파일 (이 파일 기준 상대 경로) |

`tuning` 섹션은 읽지 않는다(키마다 경고). 단, 0.10.0에서 `isp_config`로 옮긴 10개 키는 `tuning` 아래에 있어도 경고와 함께 `isp_config`로 읽는다(0.9.x 파일 호환).

예: 50 Hz 조명 환경, 조금 밝게, 보기용 샤프닝, 밝기 NR 반경 확대

```yaml
%YAML:1.0
---
version: 1
isp_config:
   ae:
      flicker_hz: 50
      target: 0.20
   sharpen: { profile: natural }
   luma_nr: { radius: 3 }
```

### 5.2 적용 확인

- 카메라를 **다시 열어야** 적용된다. 스트리밍 중에는 바뀌지 않는다.
- 카메라를 열 때 로그에 `overrides: <경로> v1 #<hash>`가 나오면 이 파일을 읽은 것이다.
- 센서나 렌즈 값, tuning은 이 파일에 넣을 수 없다.

## 6. 용도별 설정: usage 프로파일

같은 카메라라도 용도와 밝기에 따라 좋은 설정이 다르다. usage 프로파일은 용도에 맞는 설정을 모듈 프로파일 위에 덮는다.

설치되는 usage 프로파일은 사람이 보는 영상(미리보기, 녹화, 원격 조작)용 2종이다. L6 모듈로 측정한 IQV sweep 결과에서 골랐다.

| 파일 | 조명 | 기준 | 설정 |
|---|---|---|---|
| `usage/view_low_light.yaml` | 200 lux 이하. **CNS 모듈의 기본** | 노이즈 → 해상도 → 색 순 | luma NR strength 1.35, radius 4, 샤프닝 natural 1.8 |
| `usage/view_high_light.yaml` | 400 lux 이상 | 해상도 → 노이즈 → 색 순 | luma NR radius 4, 샤프닝 natural 1.8 |

- 밝은 곳에서는 `view_high_light.yaml`을 앱/뷰어에서 고른다. 고르지 않으면 모듈이 정한 `view_low_light.yaml`을 쓴다.
- 측정 근거(scene, variant id, 점수)는 각 파일의 머리 주석에 있다.
- 0.9.2의 `usage/view.yaml`·`usage/depth.yaml`(둘 다 빈 파일)은 0.9.3에서 빠졌다. depth 계산(stereo matching) 입력용 값이 필요하면 직접 만든 usage 파일을 고른다. 권장 방향: 샤프닝 off, luma NR 약하게(질감 유지), contrast 0.
- 설치된 파일은 고치지 않는다. 다른 값이 필요하면 직접 만든 usage 파일을 앱/뷰어에서 고른다([6.1절](#61-직접-만든-usage-프로파일)).

- 앱: `StereoOpenParams::usage_profile`(SW ISP API로 직접 열면 `ProfileParams::usage_profile`)에 파일 경로 ([8장](#8-앱에서-설정하기-libcndcam)). 비우면 모듈이 정한 것을 쓴다.
- cndcam-viewer: CNS 패널의 **ISP Usage** ([9장](#9-cndcam-viewer에서-설정하기))
- 바꾸면 카메라를 다시 열어야 한다. 없는 파일을 고르면 경고를 내고 usage 없이 연다.

### 6.1 직접 만든 usage 프로파일

| 위치 | 누가 관리 | 업데이트·삭제 때 |
|---|---|---|
| `/usr/share/nexell_swisp/profiles/usage/` | 패키지 (고치지 않음) | 새 파일로 바뀜 |
| `/var/lib/nexell_swisp/usage/<이름>.yaml` | 사용자 | 그대로 남음 (`purge`도 파일은 지우지 않음) |

1. 설치된 usage 파일을 사용자 폴더에 복사하고 고친다. 폴더는 패키지 설치 때 만들어진다.

   ```bash
   sudo cp /usr/share/nexell_swisp/profiles/usage/view_high_light.yaml \
           /var/lib/nexell_swisp/usage/my_view.yaml
   sudo nano /var/lib/nexell_swisp/usage/my_view.yaml
   ```

2. 앱은 그 경로를 `StereoOpenParams::usage_profile`(libcndcam), 또는 `ProfileParams::usage_profile`(SW ISP API)에 넘긴다. 라이브러리가 이 폴더를 스스로 찾지는 않으므로 경로를 꼭 넘겨야 한다.
3. cndcam-viewer는 **ISP Usage** 목록에 두 폴더(설치된 `usage/`, `/var/lib/nexell_swisp/usage/`)의 파일을 함께 보여 준다. 사용자 폴더가 목록에 나오는지는 쓰는 libcndcam 버전에 따른다.

- 파일 안의 키는 설치된 파일과 같다(`version`, `isp_config:`). 바꿀 키만 두면 된다. `tuning:`은 읽지 않는다(키마다 경고). 설치된 usage 파일에도 `tuning:`은 없다(밝기 NR 반경 4도 `isp_config`에 있음).
- 카메라를 열 때 로그에 `usage profile: <경로> v1 #<hash>`가 나오면 그 파일을 읽은 것이다.

## 7. 직접 만든 모듈 프로파일 (내부 빌드 전용)

배포되는 SW ISP는 설치된 CNS 모듈(`cns/module.bin`)만 쓴다. 다른 모듈 프로파일을 지정하면(앱의 `StereoOpenParams::module_profile` 또는 `ProfileParams::module_profile`, cndcam-viewer의 `isp_module_profile`) 카메라가 열리지 않고 `NotSupported`("a module profile of your own is supported by internal builds only")가 나온다. 비워 두면 설치된 모듈을 쓴다.

렌즈가 다른 모듈 등 다른 카메라 모듈이 필요하면 Nexell에 문의한다. 직접 만든 모듈 프로파일은 YAML 프로파일로 빌드한 내부 빌드에서만 쓸 수 있다.

## 8. 앱에서 설정하기 (libcndcam)

### 8.1 열 때

소스가 주는 기본 파라미터(`defaultOpenParams()` / `defaultOpenParamsFor()`)에서 시작해 바꿀 값만 고친다. 이 기본 파라미터의 `isp`에는 ①~④ 프로파일의 `isp_config`가 이미 들어 있다.

```cpp
#include <cndcam/factory.hpp>

auto source = cndcam::createStereoRawSource(cndcam::DeviceModel::CNS100);

// 설치된 CNS 모듈 + 밝은 곳(400 lux 이상)용 usage 프로파일
cndcam::StereoOpenParams p = source->defaultOpenParamsFor(
    "",                                                  // module: 설치된 것
    "/usr/share/nexell_swisp/profiles/usage/view_high_light.yaml");

// 이 앱에서만 바꿀 값
p.isp.ae.flicker_hz = 50;

cndcam::Status s = source->openDevice(p);
```

> `StereoOpenParams{}`를 새로 만들어 넘기면 `isp`가 라이브러리 내장 기본값이라서 프로파일과 overrides.yaml의 `isp_config` 값을 덮어쓴다(`tuning`은 그대로 적용). 프로파일 설정을 살리려면 항상 `defaultOpenParams()`나 `defaultOpenParamsFor()`에서 시작한다.

### 8.2 스트리밍 중에

`isp_config` 항목은 카메라를 다시 열지 않고 바꿀 수 있다.

```cpp
#include <cndcam/stereo_capabilities.hpp>

if (auto* isp = source->as<cndcam::IStereoIspControl>()) {
    cndcam::IspConfig c = isp->ispConfig();   // 지금 설정
    c.ae.ev_stops = 0.5f;
    cndcam::IspApplyResult r = isp->setIspConfig(c);
    for (const auto& a : r.adjusted)          // 범위 밖이라 조정된 값
        std::printf("%s: %s\n", a.field.c_str(), a.reason.c_str());
}
```

- `r.config_id`가 프레임의 `StereoCaptureMeta::isp_config_id`에 붙는다. 새 설정이 어느 프레임부터 적용됐는지 이 값으로 확인한다. 열 때의 설정은 0이다.
- `tuning`, 모듈, usage 프로파일은 스트리밍 중에 바뀌지 않는다. 다시 열어야 한다.

### 8.3 설정을 파일로 저장/불러오기

`cndcam/isp_config_io.hpp`의 `writeIspConfig()` / `readIspConfig()`로 `IspConfig`를 YAML로 저장하고 불러올 수 있다.

## 9. cndcam-viewer에서 설정하기

| 설정 | 위치 | 적용 |
|---|---|---|
| 모듈 프로파일 | `cndcam_config.yaml`의 `isp_module_profile`. **비워 둔다**(설치된 CNS 모듈). 값을 적으면 배포 SW ISP에서는 열리지 않는다([7장](#7-직접-만든-모듈-프로파일-내부-빌드-전용)) | CND 세션으로 갔다가 CNS 세션을 다시 선택 |
| usage 프로파일 | CNS 패널의 **ISP Usage**. 목록은 모듈 프로파일 옆 `../usage/`의 파일과 사용자 폴더 `/var/lib/nexell_swisp/usage/`의 파일([6.1절](#61-직접-만든-usage-프로파일), 사용자 폴더 표시는 libcndcam 버전에 따름). `module default`는 모듈이 정한 것 | Apply (카메라를 다시 열고 그 usage 값으로 다시 시작) |
| 장비별 설정 | `/var/lib/nexell_swisp/overrides.yaml` ([5장](#5-이-장비에서만-바꾸기-overridesyaml)) | CNS 세션을 다시 선택 |
| SW ISP 버전 | About 창 | |

## 10. 이전 뷰어 ISP preset에서 옮기기

이전 버전에서 뷰어 ISP preset 파일에 적던 튜닝 값은 SW ISP 프로파일로 옮겨졌다. 이전 preset 키는 무시되고, 뷰어가 메시지로 알려 준다. 바꿀 수 있는 값은 `overrides.yaml`이나 직접 만든 usage 프로파일의 `isp_config`에 적는다.

| 이전 preset 키 | 지금 위치 |
|---|---|
| `denoise.luma`, `denoise.radius` | `isp_config.luma_nr.method`, `isp_config.luma_nr.radius` (0.9.x는 `tuning`) |
| `denoise.chroma_radius`, `denoise.chroma_coarse` | `isp_config.chroma_nr.radius`, `isp_config.chroma_nr.coarse_radius` (0.9.x는 `tuning`) |
| `shading` | `isp_config.shading` (켜기/끄기는 제품 고정값) |
| `ccm` (직접 적은 행렬) | 모듈의 색 캘리브레이션 파일 |
| `ae.dark_ref`, `ae.dark_slope`, `ae.highlight_max`, `ae.clip_limit` | 새 자동 노출로 바뀜 (제품 고정값, 바꿀 수 없음) |
| `fpn` | 고정 패턴 노이즈 보정은 없어짐 |

## 11. 문제 해결

| 증상 | 확인할 것 |
|---|---|
| overrides.yaml을 고쳤는데 그대로임 | 카메라를 다시 열었는지 확인. 열 때 로그에 `overrides: <경로>`가 있는지 확인. 앱이 같은 키를 `IspConfig`로 덮어쓰고 있지 않은지 확인 ([8.1](#81-열-때)) |
| 프로파일의 isp_config가 적용되지 않음 | 앱이 `StereoOpenParams{}`에서 시작하지 않았는지 확인. `defaultOpenParams()`에서 시작해야 함 |
| 직접 만든 모듈에서 색이 이상하고 AWB가 동작하지 않음 | 색 캘리브레이션 파일이 module.yaml과 같은 폴더에 있고 `awb_calibration`에 적혀 있는지 확인 |
| 설정한 값과 실제 값이 다름 | 범위를 벗어나서 조정된 것. `IspApplyResult::adjusted`에 이유가 있음 |
| 카메라가 열리지 않고 로그에 `profile bundle: ...: integrity check failed` | 설치된 `cns/module.bin`이 바뀌었거나 손상됨. 패키지를 다시 설치(`sudo apt install --reinstall ./libnexell-swisp_<버전>_arm64.deb`) |
| 카메라가 열리지 않고 `NotSupported: ProfileParams::module_profile ...` | 모듈 프로파일을 지정함(`isp_module_profile` 등). 비워 둔다 ([7장](#7-직접-만든-모듈-프로파일-내부-빌드-전용)) |
| 열 때 `tuning.xxx: ignored` 경고 | 사용자 파일의 `tuning`은 읽지 않음. 그 값은 바꿀 수 없음([부록 A](#부록-a-tuning-제품-고정값)). 바꿀 수 있는 값은 `isp_config`에 적는다 |
| 프로파일에 `version`이 없다는 경고 | 파일 맨 위에 `version: 1` 추가 |
| libcndcam 빌드에 CNS 카메라가 없음 | configure 경고 확인. SW ISP를 설치한 뒤 다시 빌드 ([2장](#2-설치)) |
| depth가 노이즈 많은 곳에서 잘못 매칭됨 | depth 입력에 샤프닝이 켜져 있지 않은지 확인 (`sharpen.profile: off`) |

카메라를 열 때 로그에는 SW ISP가 읽은 프로파일 파일이 모두 나온다. 설정이 예상과 다르면 먼저 이 로그를 확인한다.

## 부록 A. tuning (제품 고정값)

`tuning`은 ISP와 자동 노출·화이트밸런스의 내부 상수다(AE 단계 크기와 밝은 장면 보정, AWB 반응, sharpen profile 세부값, 센서 모드별 NR 반경 상한 등). 제품에 맞춰 측정해 정한 값이며, 설치된 프로파일 묶음 `cns/module.bin` 안에 있어 **읽거나 바꿀 수 없다**.

- 사용자 파일(usage 프로파일, `overrides.yaml`)의 `tuning` 섹션은 읽지 않는다. 카메라를 열 때 무시한 파일과 키를 경고로 남긴다.
- 0.10.0에서 `isp_config`로 옮긴 10개(NR 필터 반경·방식, shading 강도·상한, sharpen gain floor, toe)는 이제 [4장](#4-isp-설정-값-isp_config)의 설정이다. 0.9.x 파일에서 `tuning` 아래에 있어도 경고와 함께 `isp_config`로 읽는다.
- 제품 고정값을 바꿔야 하는 경우에는 Nexell에 문의한다.
