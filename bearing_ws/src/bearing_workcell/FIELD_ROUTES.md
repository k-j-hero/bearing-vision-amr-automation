# SO-101 티칭 경로 사전 검사

[검사 도구](bearing_workcell/field_routes.py)는 현장 제어기가 읽을 경로를 장비 연결 전에 검사한다. ROS 노드를 띄우거나 포트에 접근하지 않는다. 통과해도 구동을 허가하지 않는다.

| 시험 대상 | 적재 | NG 분리 | 합계 |
| --- | ---: | ---: | ---: |
| 606ZZ·607ZZ·608ZZ | 2개 슬롯 × 6포켓 × 3규격 | 규격별 1개 | 39 |
| 위 3규격과 DUMMY_608 | 2개 슬롯 × 6포켓 × 4규격 | 규격별 1개 | 52 |

더미를 운전할 때는 양식 생성부터 검사까지 `--require-dummy`를 사용한다. 더미 경로가 하나라도 있으면 13개 모두 필요하다. 더미의 외경은 기존 안착 판정과 같이 608ZZ 최대 외경으로 검사하므로 출력물도 해당 범위에 드는지 측정한다.

[B 흡착 트레이 v2](FIELD_TRAY.md)에서는 보정 후보와 실측 보고서의 `tray_profile`이 모두 `suction_tray_v2`여야 한다. 적재 구간의 `TRANSFER`부터 `RAISE`까지 요청 개도와 엔코더 반올림 후 개도 중 하나라도 0.105 rad를 넘으면 거부한다. 이 상한은 A의 오프라인 검사 조건이다. 집게 형상과 개도 범위, 위치·형상 오차, 보간 중 움직임을 반영한 외벽 여유 `descent.jaw_wall_mm`도 양수여야 한다. 개도만 줄여 통과를 판단할 수 없다.

## 장비 없이 재현

저장소 루트의 로컬 ROS 환경에서 실행한다. 시험용 관절값과 가짜 파일은 [시험 폴더](test/route_examples.py)에서만 만든다. 실제 구동용 파일로 내보내지 않는다.

```bash
source .vscode/part-a.bash
pkg=bearing_ws/src/bearing_workcell
export PYTHONPATH="$PWD/$pkg:$PYTHONPATH"
python -m pytest -q -p no:cacheprovider "$pkg/test/test_field_routes.py" "$pkg/test/test_field_bundle.py"
```

[묶음 시험](test/test_field_bundle.py)은 임시 경로에서 현장 양식, 티칭 경로 준비, 설치 기록 검사를 실행한다. 미검토 기록, 벨트 실측표를 포함한 7개 파일 중 하나의 변경, 해제 중 다른 관절 이동, 누락된 분리 경로, 다른 트레이와 잘못된 평가 결과를 차단하는지 확인한다. 가짜 가중치 파일은 해시 대조용이며 모델을 불러오지 않는다.

### 모의 공정의 투입 편차 확인

```bash
python -m bearing_workcell.field_routes replay \
  logs/dev/trial-20261219T014648237897Z/local.json \
  logs/dev/trial-20261219T015240056820Z/local.json
```

위 두 파일은 V3 도입 전인 12월 19일 시험 노트북에만 있다. 다른 회차에는 해당 공정의 `local.json`을 지정한다. 현장 기준 좌표로 대조하려면 `replay` 뒤에 `--config "$site/measured.yaml"`을 넣는다.

- `xy_mm`은 집기 목표와 컨베이어 기준 정지점의 수평 거리다. `xyz_mm`에는 규격별 두께를 반영한 높이 차이도 들어간다. 시뮬레이션의 무작위 투입 허용 범위는 적용하지 않는다.
- 두 회차의 목표 36개는 기본 정지점에서 수평으로 3.139~15.776mm 떨어져 모두 현재 3mm 한계를 벗어났다. 영상으로 찾은 위치와 가상 물체 중심의 차이인 [평균 0.137mm](../../../docs/logs/EXPERIMENT_WORKLOG.md#L614)와는 측정 기준이 다르다.
- 적어도 한 목표가 범위를 벗어나면 결과를 모두 출력하고 종료값 1을 반환한다. 입력 오류는 2다. 범위 안에 들어도 실제 티칭 반경, 물체 위치, 파지 성공을 별도로 확인한다. 위치가 계속 벗어나면 정지점과 정렬 가이드를 먼저 확인한다.

## 현장 자료 준비

[카메라·작업대 실측](FIELD_CALIBRATION.md), [벨트 정지점 검사](FIELD_CONVEYOR.md), [여섯 축 프로필](FIELD_ARM.md), [출력 트레이와 로트별 최대 외경](FIELD_TRAY.md)을 확인한다. 아래 `site`는 [현장 양식](FIELD_RUN.md)을 둔 폴더다. 실물 검사에는 `real/dev_test`로 보정한 `measured.yaml`과 같은 설치의 `belt.json`을 지정한다. 이미 `taught.json`이 있으면 양식 생성 명령은 생략한다.

```bash
site=logs/dev/site
python3 -m bearing_workcell.field_routes template --with-insertion --out "$site/taught.json"
```

빈 양식에 실제 티칭값을 채운다. 같은 경로의 시작과 종료는 공통 퇴피 자세이고 모든 경로가 그 자세에서 이어져야 한다.

- `part`, `slot`, `index`는 양식에 명시한 규격, 슬롯, 포켓 번호다. 분리 경로는 `NG_ZONE`과 `-1`을 쓴다.
- `pick_m`은 작업대 마커 좌표계에서 측정한 베어링 중심 X·Y와 상면 Z다. `pick_radius_m`은 그 티칭점에서 확인한 집기 허용 반경이다. 단위는 m이며 상한은 [설정 파일](config/bench.yaml)의 `pick_tolerance_m`이다.
- `clear_rad`와 `steps` 각 단계의 두 번째 항목에 관절값 6개를 rad 단위로 넣는다. 순서는 `shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper`다. 또는 [읽기 전용 티칭 도구](FIELD_ARM.md#현장-읽기-및-티칭)가 `--read --profile`로 출력한 JSON 객체 전체를 해당 배열 자리에 넣는다. 이 경우 정지 여부, 장치 ID, 보정과 원시 눈금에서 얻은 각도를 대조한다.
- 기본 10단계 순서는 `ABOVE → OPEN → DESCEND → GRASP → LIFT → TRANSFER → LOWER → RELEASE → RAISE → RETRACT_CLEAR`다. 집게를 열고 닫을 때 다른 관절의 목표 눈금이 바뀌면 거부한다. 모의 출력물 시험에서 해제 중 공구를 X 방향으로 0.84mm 보정한 명령은 이 조건에 맞지 않는다. 해당 자세를 복사하거나 자동 수정하지 않는다.
- `--with-insertion`을 고르면 적재 경로에 한해 `TRANSFER → INSERT → LOWER → RELEASE → WITHDRAW → RAISE` 순서를 쓴다. 새 두 자세는 실측 림보다 높고 기존 이송 높이보다 낮은 위치에서 별도로 티칭한다. 진입 시 집게를 닫고 후퇴 시 연 상태를 유지한다. NG 경로는 기본 10단계를 쓴다.

```bash
inputs=(--config "$site/measured.yaml" --axes "$site/axes.json" --belt "$site/belt.json" \
        --survey "$site/candidate.json" --tray "$site/tray/preflight-measured.json")
python3 -m bearing_workcell.field_routes prepare "${inputs[@]}" \
    --taught "$site/taught.json" --out "$site/routes.json"
python3 -m bearing_workcell.field_routes check "${inputs[@]}" --routes "$site/routes.json"
```

`prepare`는 모든 경로가 통과할 때만 새 경로 파일을 만든다. 기존 파일은 덮어쓰지 않는다. `check`는 축·보정·트레이·벨트 파일의 SHA-256과 경로를 다시 대조한다. 입력이 바뀌면 새 경로 후보를 만들고 설치 기록과 함께 재검토한다.

### V3 집기 기준

- 실측 벨트의 `max_od_mm`은 트레이 보고서의 로트별 최대 외경을 모두 포함해야 한다.
- 정지 기준점에서 실측 두께로 구한 부품 상면 XYZ를 규격상 위치 및 티칭 위치와 비교한다. 각 3차원 거리에 `stop_bound_mm`을 더해도 규격상 위치까지는 3 mm 미만, 티칭 위치까지는 `pick_radius_m` 미만이어야 한다. 운전 중에는 정지 편차가 반영된 검사 좌표로 거리를 구하고 `uncertainty_mm`만 더한다.
- `ABOVE`와 `LIFT`에서 예상 부품 바닥이 실측 프레임 최고점에 측정 불확실성을 더한 높이보다 높아야 한다. 이동 중 집게·팔과 프레임의 간섭은 현장에서 별도로 확인한다.

## 결과 해석과 남는 실측

1. [실물 경로 검사](bearing_workcell/field_cycle.py)의 관절 범위, 1회전 눈금과 방향, 구간 최대 변위, 집게 동작 조건을 그대로 확인한다. 이전 정지점의 허용 눈금만큼 여유가 있는지도 검사한다. 현장 기동 시에는 실제 시작 자세와 속도·가속도 레지스터를 다시 읽어야 한다.
2. 엔코더 눈금으로 반올림한 각도와 실측한 베이스 위치·회전으로 정기구학을 계산한다. 파지 시 추정한 공구와 부품 중심 사이의 편심을 유지한다고 가정해 `LOWER` 단계의 위치를 예측한다. 수직 자세와 트레이 홈 방향, 상승·하강 양 끝의 높이, 슬롯과 포켓 중심, 도달 반경을 확인한다.
3. `fk_xy_mm`은 해제 직전 예측 중심에서 목표 중심까지의 수평 거리다. 실측 트레이의 총 오차 상한을 적용한다. `release_gap_mm`은 예측한 부품 바닥과 안착면의 높이 차이다. 분리 경로는 팀 설정의 NG 위치와 높이를 기준으로 한다. 카메라의 안착 결과와 실물 NG 도착은 별도 확인한다.
4. 적재 하강 중에는 추가로 엔코더 목표 사이의 관절각을 동시에 선형 보간한다. 축별 한 눈금 이하의 간격으로 부품의 기울기, 림 진입 시점과 안착면까지의 간격을 다시 계산한다. `descent.samples`는 검사 표본 수, `max_rim_drift_mm`는 림 안쪽에서 최종 중심 대비 최대 이동량이다. 실측 내경과 설계 내경 중 작은 값, 최대 외경, 수평 오차 상한, 이동 및 기울기를 반영한 `rim_margin_mm`가 0 이하면 차단한다. `NG_ZONE`에는 이 계산을 적용하지 않는다.
5. 12월 19일 모의 608ZZ에서 긴 하강 구간의 림 부근 중심 편차가 약 0.64 mm까지 나왔다. 두 단계로 나눈 시험에서는 이 조건을 통과했다. 시험용 자세는 현장 파일에 복사하지 않는다. 실제 각 축의 진행률은 서로 다를 수 있다. 관절별 추종 편차, 전체 이동 중 손잡이·이웃 부품·다른 로봇과의 간섭, 실제 퇴피 시야, 집게의 파지력과 낙하, 비상정지 응답은 이 검사로 입증할 수 없다.
