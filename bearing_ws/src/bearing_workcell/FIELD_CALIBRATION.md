# 현장 카메라 보정과 SO-101 티칭 후보

[구현](bearing_workcell/field_calibration.py) · [시험](test/test_field_calibration.py) · [팀 기준](../../../docs/08_전체_인터페이스_및_기능정의서.md#L516)

`F-A07`과 `F-A15a`의 계산 및 실측값 검토에 사용한다. 자동으로 검출하는 대상은 고정 마커다. 베이스와 포켓의 독립 측정값은 작업자가 입력한다. 이 도구는 팔·벨트에 명령을 보내지 않고 공동 설정도 덮어쓰지 않는다. 현장 10분 안에 티칭이 가능한지, 보정 후 실제 파지와 적재가 성공하는지는 별도 확인이 필요하다.

## 1. 기록 폴더와 빈 양식 준비

노트북은 저장소 루트에서 아래처럼 시작한다. Jetson은 해당 기기에 설치한 Humble과 팀 패키지 환경을 사용한다. `logs/dev`와 `dev_test`에서만 후보를 쓴다.

```bash
source .vscode/part-a.bash
export PYTHONPATH="$PWD/bearing_ws/src/bearing_workcell:$PYTHONPATH"
out="$(mktemp -d logs/dev/teaching-XXXXXXXX)"
python3 -m bearing_workcell.field_calibration --out "$out/measurements.json" template --tray-profile suction_tray_v2
read -r -p '현장용 설정 사본 경로 입력 > ' site_config
```

[현장 양식](FIELD_RUN.md)으로 이미 만든 `measurements.json`이 있으면 그 파일을 사용한다. B의 `suction_tray_v2`는 중심 간격 X 0.035 m, Y 0.054 m이며 `tray_floor_m`의 설계값은 0.011 m다. 실제 높이를 측정해 입력한다. 보정 도구만 단독 실행할 때 옵션을 생략하면 이전 `team_print` 양식이 만들어진다.

실물용 `site_config`는 공용 설정을 복사해 `system.mode`를 `real`, `system.exp_tag`를 `dev_test`로 지정한 로컬 파일이다. 보정과 촬영 시 같은 사본을 사용해 모의 영상의 전처리가 섞이지 않게 한다. 값을 검토한 후 이 사본에만 아래 실측값을 반영한다.

## 2. 실제 D435i 확보 후 기준 영상 기록

공동 기준 마커는 `DICT_4X4_50`의 설정된 번호를 쓴다. 번호와 방향은 [마커 배치 코드](bearing_workcell/overhead.py)에 맞춘다. 정방향 마커의 왼쪽 위에서 오른쪽은 작업대 +Y, 아래쪽은 +X다. 조명과 카메라를 고정하고 아래 검증점이 보이게 배치한다. 영상 발행기와 검사 서버를 닫아 [단일 소유](FIELD_CAMERA.md)를 유지한다.

```bash
read -r -p '연결한 D435i 일련번호 입력 > ' serial
bearing_ws/src/bearing_workcell/tools/field-python -m bearing_workcell.field_calibration \
  --config "$site_config" --out "$out/frame" capture --serial "$serial"
```

## 3. 측정값 입력

`measurements.json`에 빈칸을 모두 채운다. 거리 단위는 m, 픽셀은 원본 좌상단부터 오른쪽 u와 아래 v다. 작업대 좌표는 마커 중심과 작업대 상판 높이를 원점으로 쓴다.

| 입력 키 | 측정 방법 |
|---|---|
| `marker_side_m`, `marker_surface_z_m` | 흰 여백을 제외한 검은 정사각형 한 변과 상판에서 인쇄면까지의 높이 |
| `measurement_uncertainty_m` | 측정 기구와 점 지정 오차를 반영한 보수적인 거리 불확실성. 합격 판정에 더한다. |
| `camera_checks.table`, `camera_checks.belt` | 각 평면에 3개 이상씩 서로 멀리 떨어진 실제 점을 배치한다. 한 줄은 `[실측 x, 실측 y, 사진 u, 사진 v]`다. 마커 모서리 또는 계산한 예측 픽셀을 재사용하지 않는다. |
| `base_fit_m` | 같은 기준점을 팔 베이스와 작업대 두 좌표계에서 각각 측정한다. 한 줄은 `[베이스 x, y, z, 작업대 x, y, z]`로 공선이 아닌 세 점 이상을 사용한다. 베이스 축의 높이 방향은 작업대 +Z와 같아야 한다. |
| `base_check_m` | 맞춤에 전혀 쓰지 않은 별도 지점 한 개 이상을 같은 형식으로 기록한다. 실제 팔 좌표를 쓸 때는 관절 영점과 집게 끝 위치를 먼저 실측한다. |
| `pockets_m.SLOT_A`, `pockets_m.SLOT_B` | 각 슬롯의 포켓 바닥 중심 작업대 XYZ를 0~5번 순서로 적는다. 0~2는 낮은 Y 행, 각 행은 X가 증가한다. 0·2·3·5번으로 원점을 구하고 1·4번을 독립 확인한다. |
| `tray_floor_m` | 트레이 지지면에서 포켓 바닥까지의 실제 높이 |
| `conveyor_surface_z_m`, `pick_xy_m` | 벨트 상면 높이와 정지한 제품의 중심 XY |
| `bearing_heights_m` | 606ZZ·607ZZ·608ZZ·DUMMY_608 두께를 따로 측정한다. 상면 픽 높이는 벨트 상면에 각 두께를 더한다. |

## 4. 오차와 후보 확인

```bash
python3 -m bearing_workcell.field_calibration --config "$site_config" --out "$out/candidate.json" fit \
  --capture "$out/frame" --measurements "$out/measurements.json"
```

카메라 오차는 작업대와 벨트 모두 1.5 mm 미만, 티칭 오차는 2 mm 미만이어야 한다. 각 점의 최대 오차에 입력한 불확실성을 포함한다. 반전·퇴화한 점 배치, 평면별 축척 이상, 영상 밖의 검사 영역, 마커 검은 테두리의 강한 반사, 슬롯 뒤바뀜, 반경 밖의 목표는 거부한다. 이 검사는 관절 경로와 물리적 간섭을 증명하지 않는다.

`workspace_offsets_m`과 `vision`은 변경 후보인 항목만 포함한다. `vision.conveyor_surface_z_m`과 `workspace_offsets_m.conveyor_pick_zone[2]`를 같이 검토한다. `base_yaw_rad`, `pockets_m`, `pick_top_z_m`은 검토용 수치다. 기존 시뮬레이터의 기본 베이스 회전값과 실제 설치 방향이 다르면 변환을 검증한 뒤 별도로 반영한다. 후보 자체로 장비를 구동하지 않는다.

## 5. 현장 설정 사본 만들기

[실물 영상 수집](FIELD_VISION.md) 전에 보정 결과를 검토한다. 아래 명령은 같은 폴더의 `frame/`과 `measurements.json`에서 다시 계산해 `candidate.json`과 대조한다. 경로가 다르면 `apply` 뒤에 `--capture`와 `--measurements`로 지정한다. 측정과 계산은 같은 환경에서 실행한다.

```bash
python3 -m bearing_workcell.field_calibration --config "$site_config" --out "$out/measured.yaml" \
  apply --survey "$out/candidate.json"
```

명령이 성공하면 `measured.yaml`이 새로운 현장용 사본이다. `workspace_offsets_m`과 `vision`의 실측 항목만 반영하며 기존 파일은 덮어쓰지 않는다. 경로가 `logs/dev/` 밖이거나 재계산한 결과가 다르면 생성을 거부한다. 비전과 팔 검증에는 같은 `measured.yaml`과 `candidate.json`을 사용한다. 이 과정에서는 장치를 열거나 운전 허가를 발급하지 않는다.

12월 18일에는 [합성 입력](../../../logs/dev/field-1218-oDZ3WDuz/calibration/synthetic.measurements.json)과 [후보](../../../logs/dev/field-1218-oDZ3WDuz/calibration/synthetic.candidate.json)로 계산과 저장을 점검했다. 위 경로는 개발 노트북 전용이다. 실제 측정값을 입력할 때는 빈 양식부터 새로 만든다.
