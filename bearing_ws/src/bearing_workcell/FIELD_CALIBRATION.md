# 현장 카메라 보정과 SO-101 티칭 후보

[구현](bearing_workcell/field_calibration.py) · [시험](test/test_field_calibration.py) · [팀 기준](../../../docs/08_전체_인터페이스_및_기능정의서.md#L516)

`F-A07`과 `F-A15a`의 계산 및 실측값 검토에 사용한다. 자동으로 검출하는 대상은 고정 마커다. 베이스와 포켓의 독립 측정값은 작업자가 입력한다. 이 도구는 팔·벨트에 명령을 보내지 않고 공동 설정도 덮어쓰지 않는다. 현장 10분 안에 티칭이 가능한지, 보정 후 실제 파지와 적재가 성공하는지는 별도 확인이 필요하다.

## 1. 기록 폴더와 빈 양식 준비

[현장 양식](FIELD_RUN.md)을 이미 만들었다면 `out="$site"`, `site_config="$site/config.yaml"`로 두고 2절로 간다. 단독 보정 시에는 저장소 루트에서 아래처럼 준비한다. Jetson은 해당 기기의 Humble과 팀 패키지 환경을 사용한다. `logs/dev`와 `dev_test`에서만 후보를 쓴다.

```bash
source .vscode/part-a.bash
export PYTHONPATH="$PWD/bearing_ws/src/bearing_workcell:$PYTHONPATH"
mkdir -p logs/dev
out="$(mktemp -d logs/dev/teaching-XXXXXXXX)"
python3 -m bearing_workcell.field_calibration --out "$out/measurements.json" template --tray-profile suction_tray_v2
read -r -p '현장용 설정 사본 경로 입력 > ' site_config
```

B의 `suction_tray_v2`는 중심 간격 X 0.035 m, Y 0.054 m이며 `tray_floor_m`의 설계값은 0.011 m다. 실제 높이를 측정해 입력한다. 보정 도구만 단독 실행할 때 옵션을 생략하면 이전 `team_print` 양식이 만들어진다.

실물용 `site_config`는 공용 설정을 복사해 `system.mode`를 `real`, `system.exp_tag`를 `dev_test`로 지정한 로컬 파일이다. 보정과 촬영 시 같은 사본을 사용해 모의 영상의 전처리가 섞이지 않게 한다. 값을 검토한 후 이 사본에만 아래 실측값을 반영한다.

## 2. 실제 D435i 확보 후 기준 영상 기록

공동 기준 마커는 `DICT_4X4_50`의 설정된 번호를 쓴다. 방향은 **마커 무늬를 똑바로 놓고 본 상태**에서 매트에 표시된 축으로 확인한다. 촬영 화면의 회전과 무관하다. 조명과 카메라를 고정하고 아래 검증점이 보이게 배치한다. 영상 발행기와 검사 서버를 닫아 [단일 소유](FIELD_CAMERA.md)를 유지한다.

```bash
read -r -p '연결한 D435i 일련번호 입력 > ' serial
bearing_ws/src/bearing_workcell/tools/field-python -m bearing_workcell.field_calibration \
  --config "$site_config" --out "$out/frame" capture --serial "$serial"
```

## 3. 측정값 입력

`measurements.json`에 빈칸을 모두 채운다. 거리 단위는 m, 픽셀은 원본 좌상단부터 오른쪽 u와 아래 v다. 작업대 좌표는 마커 중심과 작업대 상판 높이를 원점으로 쓴다.

| 입력 키 | 측정 방법 |
|---|---|
| `marker_axes` | 사진 `1000013860`의 인쇄 매트처럼 +X 오른쪽, +Y 위쪽이면 `"x_right_y_up"`을 입력한다. 기존 모의 배치처럼 +X 아래쪽, +Y 오른쪽이면 `"x_down_y_right"`를 쓴다. |
| `marker_side_m`, `marker_surface_z_m` | 흰 여백을 제외한 검은 정사각형 한 변과 상판에서 인쇄면까지의 높이 |
| `measurement_uncertainty_m` | 측정 기구와 점 지정 오차를 반영한 보수적인 거리 불확실성. 벨트와 경로 검사에는 양수가 필요하다. |
| `camera_checks.table`, `camera_checks.belt` | 각 평면에 3개 이상씩 서로 멀리 떨어진 실제 점을 배치한다. 한 줄은 `[실측 x, 실측 y, 사진 u, 사진 v]`다. 마커 모서리 또는 계산한 예측 픽셀을 재사용하지 않는다. |
| `base_fit_m` | 같은 기준점을 팔 베이스와 작업대 두 좌표계에서 각각 측정한다. 한 줄은 `[베이스 x, y, z, 작업대 x, y, z]`로 공선이 아닌 세 점 이상을 사용한다. 베이스 축의 높이 방향은 작업대 +Z와 같아야 한다. |
| `base_check_m` | 맞춤에 전혀 쓰지 않은 별도 지점 한 개 이상을 같은 형식으로 기록한다. 실제 팔 좌표를 쓸 때는 관절 영점과 집게 끝 위치를 먼저 실측한다. |
| `pockets_m.SLOT_A`, `pockets_m.SLOT_B` | 각 슬롯의 포켓 바닥 중심 작업대 XYZ를 0~5번 순서로 적는다. 0~2는 낮은 Y 행, 각 행은 X가 증가한다. 0·2·3·5번으로 원점을 구하고 1·4번을 독립 확인한다. |
| `tray_floor_m` | 트레이 지지면에서 포켓 바닥까지의 실제 높이 |
| `conveyor_surface_z_m`, `pick_xy_m` | 작업대 상판에서 평탄한 벨트 윗면까지의 실측 높이와 집기 기준점 XY. 프레임 높이는 [벨트 실측표](FIELD_CONVEYOR.md)의 `frame_top_mm`에 따로 적는다. |
| `bearing_heights_m` | 606ZZ·607ZZ·608ZZ·DUMMY_608 두께를 따로 측정한다. 상면 픽 높이는 벨트 상면에 각 두께를 더한다. |

새 양식의 `marker_axes`를 `null`로 두면 보정에 실패한다. 키가 없는 과거 자료는 `x_down_y_right`로 해석한다. 매트나 축 방향이 바뀌면 기준점·정지점·티칭 좌표를 같은 좌표계로 다시 측정한다.

## 4. 오차와 후보 확인

```bash
python3 -m bearing_workcell.field_calibration --config "$site_config" --out "$out/candidate.json" fit \
  --capture "$out/frame" --measurements "$out/measurements.json"
```

카메라 오차는 작업대와 벨트 모두 1.5 mm 미만, 티칭 오차는 2 mm 미만이어야 한다. 각 점의 최대 오차에 입력한 불확실성을 포함한다. 반전·퇴화한 점 배치, 평면별 축척 이상, 영상 밖의 검사 영역, 마커 검은 테두리의 강한 반사, 슬롯 뒤바뀜, 반경 밖의 목표는 거부한다. 이 검사는 관절 경로와 물리적 간섭을 증명하지 않는다.

`candidate.json`의 `marker.marker_axes`와 매트를 대조한다. `vision.conveyor_surface_z_m`과 `workspace_offsets_m.conveyor_pick_zone[2]`는 같은 실측 높이여야 한다. V3 모의값은 0.055 m, 공용 양식은 0.060 m다. 현장 사본에는 실측값을 쓴다. `base_yaw_rad`, `pockets_m`, `pick_top_z_m`도 검토한다. 후보 자체로 장비를 구동하지 않는다.

## 5. 현장 설정 사본 만들기

[실물 영상 수집](FIELD_VISION.md) 전에 보정 결과를 검토한다. 아래 명령은 같은 폴더의 `frame/`과 `measurements.json`에서 다시 계산해 `candidate.json`과 대조한다. 경로가 다르면 `apply` 뒤에 `--capture`와 `--measurements`로 지정한다. 측정과 계산은 같은 환경에서 실행한다.

```bash
python3 -m bearing_workcell.field_calibration --config "$site_config" --out "$out/measured.yaml" \
  apply --survey "$out/candidate.json"
```

명령이 성공하면 `measured.yaml`이 새로운 현장용 사본이다. `workspace_offsets_m`과 `vision`의 실측 항목만 반영하며 기존 파일은 덮어쓰지 않는다. 경로가 `logs/dev/` 밖이거나 재계산한 결과가 다르면 생성을 거부한다. 비전과 팔 검증에는 같은 `measured.yaml`과 `candidate.json`을 사용한다. 이 과정에서는 장치를 열거나 운전 허가를 발급하지 않는다.

12월 18일에는 [합성 입력](../../../logs/dev/field-1218-oDZ3WDuz/calibration/synthetic.measurements.json)과 [후보](../../../logs/dev/field-1218-oDZ3WDuz/calibration/synthetic.candidate.json)로 계산과 저장을 점검했다. 위 경로는 개발 노트북 전용이다. 실제 측정값을 입력할 때는 빈 양식부터 새로 만든다.
