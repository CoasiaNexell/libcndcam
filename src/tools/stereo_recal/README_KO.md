# cndcam_stereo_recal

[English](README.md) | 한국어

미리 저장한 정류 전 좌우 영상 쌍으로 스테레오 캘리브레이션이 얼마나 틀어졌는지 재고, 원하면 보정을 넣은 캘리브레이션
파일을 쓴다. cndcam-viewer Calibration 탭과 같은 추정기(`cndcam::Recalibrator`,
[CALIBRATION_FORMAT.md 10절](../../../doc/CALIBRATION_FORMAT.md#10-recalibration-correction-format_version-2))를 카메라 없이
파일에 대해 돌린다.

## 빌드와 설치

`CNDCAM_BUILD_TOOLS`가 ON(기본값)이고 빌드에 `cndcam_rectify`가 있으면 SDK와 함께 빌드된다. 빌드 트리의 실행 파일
이름은 `cndcam_stereo_recal`이고, `cmake --install`은 `<prefix>/bin`에 설치한다.

## 사용법

```
cndcam_stereo_recal --calib <yaml> --pairs <dir> [--max N] [--sensor-mode M]
                    [--out-size WxH] [--store block|fold --out <yaml>]
```

| 옵션 | 설명 |
| --- | --- |
| `--calib <yaml>` | **필수.** 확인할 스테레오 캘리브레이션 파일 |
| `--pairs <dir>` | **필수.** `left_<이름>.png`, `right_<이름>.png`로 저장한 정류 전 영상 쌍이 있는 폴더 |
| `--max N` | 사용할 쌍의 수. 폴더 전체에서 고르게 뽑는다. 기본값 `20` |
| `--sensor-mode M` | 사용할 캘리브레이션 모드. 기본값: 읽기 크기가 영상 크기와 같은 모드 |
| `--out-size WxH` | 영상 크기를 읽는 모드가 둘 이상일 때 정류 출력 크기. 기본값: 영상 크기 |
| `--store block` | 보정을 `correction` 블록(format_version 2)으로 쓴다. solve는 그대로 둔다 |
| `--store fold` | 보정을 `solve.R2`에 곱해 넣는다(format_version 1). 캘리브레이션을 덮어쓴다 |
| `--out <yaml>` | `--store`의 출력 파일. `--store`와 함께 반드시 준다 |

영상은 캘리브레이션 모드가 읽는 크기여야 한다. 영상은 흑백으로 읽는다.

## 동작

1. 지금 캘리브레이션으로 영상 쌍의 행 오차를 재고, 보정(오른쪽 눈의 pitch, roll, 세로 배율)을 맞춘다.
2. 보정을 적용해 같은 쌍을 다시 재서 보정이 도움이 되는지 확인한다.
3. `--store`를 주면, 두 번째 측정의 행 오차 중앙값이 첫 번째보다 작을 때만 보정을 넣은 캘리브레이션을 `--out`에 쓴다.
   입력 파일은 바꾸지 않는다.

출력에는 사용한 캘리브레이션과 모드, 쌍의 수, 각 측정(`as is`, `corrected`)의 행 오차와 맞춘 보정, solve 기준 보정값
(pitch, roll, 세로 배율), 보정 전후의 행 오차 `|dy|` 중앙값, p95, RMS(픽셀)가 나온다.

## 종료 코드

| 코드 | 뜻 |
| --- | --- |
| `0` | 측정 완료(`--store`를 주었으면 저장까지). `--store` 없이 보정이 도움이 되지 않을 때도 0 |
| `1` | 캘리브레이션이나 영상을 읽지 못함, 맞는 모드 없음, 추정 실패, `--store`를 주었는데 보정이 도움이 되지 않음, 파일 쓰기 실패 |
| `2` | 인자 오류 |

GMSL 모듈의 캘리브레이션 EEPROM에 보정을 쓰려면 cndcam-viewer Calibration 탭을 쓰거나, 만든 파일을
`cndcam_gmsl_calib_eeprom`으로 쓴다.
