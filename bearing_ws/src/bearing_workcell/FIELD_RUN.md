# 장비 인수와 실물 자동 운전 준비

2026-12-21 · 파트 A · 시험 모드 `real/dev_test` · 공식 실험 전

**팀 저장소에서는 1~2절의 파트 A 양식 작성과 파일 검사까지 진행한다.** `integration/` 스크립트와 3절의 기동 조건을 갖춘 중앙 제어기·두봇 노드는 별도 현장 배포본에만 해당한다. 팀 저장소의 파트 B 노드에 3절을 적용하지 않는다.

실측값, 실제 카메라 표본과 승인 자료가 없는 상태에서 구동을 시작할 수 없다. 이 절차는 독립된 비상정지 회로, 작업 반경 통제와 장비별 현장 검수를 전제로 한다. 소프트웨어 시험으로 실제 정지 거리와 시간을 판정할 수 없다.

## 1. 현장 양식과 실측 순서

[파트 A 빌드](README.md#처음-받은-소스에서-노트북-mock-한-사이클-실행)를 마친 뒤 프로젝트 루트에서 설치 환경을 불러온다. 각 보드에는 해당 보드용 패키지와 드라이버를 준비한다.

```bash
source /opt/ros/humble/setup.bash
source bearing_ws/install/local_setup.bash
ros2 interface show bearing_workcell_interfaces/srv/VerifyPlace
```

**팀 저장소**에서는 사용하지 않은 새 폴더에 파트 A 기본 양식을 만든다. [티칭 경로](FIELD_ROUTES.md)와 [트레이 측정 자료](FIELD_TRAY.md)는 따로 준비한다.

```bash
site=logs/dev/site
python3 -m bearing_workcell.field_host template "$site" --tray-profile suction_tray_v2
python3 -m bearing_workcell.field_routes template --with-insertion --out "$site/taught.json"
python3 bearing_ws/src/bearing_workcell/tools/field_tray.py --folder "$site/tray" --tray-profile suction_tray_v2
cp -n "$site/tray/measurements-template.json" "$site/tray-measurements.json"
```

더미 포함 시험은 `field_routes`의 `template`, `prepare`, `check`에 각각 `--require-dummy`를 추가한다. **별도 현장 배포본**에서는 `bash integration/init_site.sh`로 통합 양식을 만들고 출력된 `SITE=logs/dev/site-…/measure`를 사용한다. 구버전은 V3 양식과 검사 지원 여부를 먼저 확인한다.

| 준비 대상 | 현장 입력과 검증 |
|---|---|
| 환경 | 생성한 `config.yaml` 사본에서만 `real/dev_test`, `logs/dev`, 6구, 정지형 공급, 전용 IP, 직렬 포트, 실제 지도상의 AMR 목적지와 하역 방식을 확인한다. 작업자가 내리는 경우 `amr_waypoints.dropoff_mode`를 `manual`로 설정한다. 공동 설정 파일과 제한값을 유지한다. |
| 정지·허가 | `permit.json`에는 Jetson이 **읽는** 독립 구동 허가 접점의 GPIO 장치 경로, 회선 번호와 허가 레벨을 넣는다. 전원 차단·단선 상태의 차단 동작과 입력 전압을 확인한다. 이 접점은 이번 실행기에 추가한 현장 조건이다. 핀 번호를 추정하지 않는다. 컨베이어 RPi의 `wiring.json`은 별도다. [모터와 접점](FIELD_CONVEYOR.md) |
| 카메라·작업대 | [보정](FIELD_CALIBRATION.md)에서 `out="$site"`, `site_config="$site/config.yaml"`로 지정한다. `measurements.json`의 마커 축과 벨트 상면을 확인하고 `capture → fit → apply`로 `candidate.json`과 `measured.yaml`을 만든다. 이후 모든 장비와 검사에 같은 실측 설정을 쓴다. |
| V3 컨베이어 | [벨트 실측표](FIELD_CONVEYOR.md)의 `belt.json`에 평탄부·양 끝과 측면 거리·프레임 높이·최대 외경·정지 중심 좌표 3회 이상을 mm로 적는다. 시험한 펄스 수를 `measured.yaml`, `wiring.json`, `belt.json`에서 대조한다. |
| SO-101·트레이 | [축 프로필](FIELD_ARM.md)의 ID·극성·영점·허용 변위와 속도·가속도 상한을 `axes.json`에 넣는다. [트레이 검사](FIELD_TRAY.md)용 `tray-measurements.json`과 `lot-max-od-mm.json`에 12포켓과 3규격 최대 외경을 mm로 입력한다. `taught.json`에 [허가 경로 39개 또는 52개](FIELD_ROUTES.md)를 티칭한다. 위치는 m, 관절각은 rad다. |
| 비전 | [촬영·학습·평가](FIELD_VISION.md)에서 개체와 촬영 회차를 분리한다. 실측 외경 불확실성과 카메라 보정 자료를 고정하고 `score --require-pass`로 평가한 모델과 시험표를 사용한다. 합성 연습 모델은 사용하지 않는다. |
| 두봇·TB3 (별도 현장 배포본) | `dobot-teach.yaml`에는 두봇 베이스 기준 X·Y와 바닥 기준 절대 Z를 mm로 넣는다. 상판 높이, 양 슬롯과 데크 좌표, 실제 흡착판·집게, 마커 크기·위치, 도킹·하역·복귀를 대조한다. 티칭 검토자가 `reviewer`와 `status=commissioned`를 기록한다. |

## 2. 장비를 열지 않는 검사

명령을 한 단계씩 실행하고 오류가 나면 해당 단계를 먼저 해결한다. 변수에는 방금 측정한 파일과 검토한 값을 넣는다. 기존 경로와 출력 폴더를 덮어쓰지 않는다. 설치 장소가 바뀌면 해당 단계부터 다시 측정한다.

```bash
pkg=bearing_ws/src/bearing_workcell
read -r -p '설치 자료 폴더 > ' site
cfg="$site/measured.yaml"
survey="$site/candidate.json"
python3 -m bearing_workcell.field_conveyor --config "$cfg" --wiring "$site/wiring.json"
python3 -m bearing_workcell.field_host check-belt --config "$cfg" --survey "$survey" --belt "$site/belt.json"
python3 "$pkg/tools/field_tray.py" --folder "$site/tray" --tray-profile suction_tray_v2 --config "$cfg" \
  --measurements "$site/tray-measurements.json" --max-od "$site/lot-max-od-mm.json"
tray="$site/tray/preflight-measured.json"
common=(--config "$cfg" --axes "$site/axes.json" --survey "$survey" --tray "$tray" --belt "$site/belt.json")
python3 -m bearing_workcell.field_routes prepare "${common[@]}" \
  --taught "$site/taught.json" --out "$site/routes.json"
python3 -m bearing_workcell.field_routes check "${common[@]}" --routes "$site/routes.json"
read -r -p '평가한 실물 모델 경로 > ' weights
read -r -p '해당 평가표 경로 > ' evaluation
read -r -p '실측 안착 위치 불확실성 (m) > ' error_m
python3 -m bearing_workcell.field_host prepare "${common[@]}" --routes "$site/routes.json" \
  --weights "$weights" --evaluation "$evaluation" --permit "$site/permit.json" \
  --place-uncertainty-m "$error_m" --out "$site/deployment.json"
```

`field_routes prepare/check`와 `field_host prepare`에 같은 `--belt` 파일을 쓴다. `field_host check`는 설치 기록에서 해당 파일을 다시 읽는다. 벨트 실측값이 바뀌면 경로와 설치 기록을 새로 만들어 재검토한다.

`deployment.json`은 `candidate_only`로 생성된다. 실측 원본, 파일 경로와 해시, 최저 여유, 실제 배선 및 각 장비의 독립 시험 결과를 검토한다. 승인자가 검토자 이름을 `reviewer`에 기입하고 상태를 `commissioned`로 바꾼 최종본의 SHA-256을 별도로 보관한다. 해시 대조는 변경 감지 수단이다. 승인자의 신원을 인증하지 않는다. 컨베이어 배선과 두봇 티칭 파일은 별도로 대조한다.

```bash
read -r -p '검토 시 별도로 보관한 SHA-256 > ' approved
checked=(--config "$cfg" --manifest "$site/deployment.json" --approved-sha256 "$approved")
python3 -m bearing_workcell.field_host check "${checked[@]}"
```

여기까지가 팀 저장소의 파트 A 검사다. **별도 현장 배포본에서만** 아래 통합 검사로 컨베이어 설정과 두봇 4개 이송 경로의 24개 목표도 대조한다.

```bash
python3 integration/preflight.py "${checked[@]}" --wiring "$site/wiring.json" \
  --teach "$site/dobot-teach.yaml"
```

현장용 사본을 각 보드로 전달할 때 상대 경로를 유지한다. 출력의 파일 해시를 현장 사본과 비교한다. 어떤 검사도 포트를 열거나 출력을 허용하지 않는다.

## 3. 현장 기동·정지 순서 (별도 현장 배포본 전용)

1. 장비별 물리 정지 시험, 간섭과 토크·속도 확인 후 저속 단독 시험부터 한다. 빈 트레이와 모의 부품으로 확인한다. 시각차를 50 ms 미만으로 맞추고 전용망의 `ROS_DOMAIN_ID=42`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, 전용 `CYCLONEDDS_URI`, `ROS_LOCALHOST_ONLY=0`을 확인한다. 로컬 검증 셸과 Gazebo 모의 제어기를 종료한다.
2. 컨베이어 RPi에서 [설정 확인](FIELD_CONVEYOR.md) 후 담당자가 출력 여부를 결정한다. TB3의 센서·Nav2와 마커 기준을 준비한다. 별도 중앙 RPi에서 현장 배포본 `bearing_logistics`의 `logistics.launch.py`를 사용한다. `mode:=real`, `config_path`, `dobot_teach_config_path`, `auto_start:=false`, `use_sim_time:=false`를 확인한다. 실물용 카메라·마커와 MES 주소를 지정하고 미사용 브리지와 전송기는 비활성화한다.
3. 초기 `/cell/emergency_stop`은 참이다. 두봇은 기동·정지 해제만으로 연결하거나 원점으로 이동하지 않는다. 현장 담당자가 물리 상태와 양쪽 슬롯을 확인한 후 `/cell/operator_cmd`의 `CLEAR_ESTOP`을 명시적으로 보낸다. 오류 복구 중이면 원인 조치 후 `CONFIRM_RECOVERY`가 필요하다. 중앙 상태가 정지된 `IDLE`인지 확인한다.
4. Jetson에서 승인된 `field_host`의 `run`에 위 `checked` 인자와 명시적인 `--enable-output`을 사용한다. 이때부터 실물 명령이 가능하다. 단일 제어기, 허가 접점, D435i·마커, 실제 정지 퇴피 자세와 축 설정을 검사한다. `FIELD READY`를 확인한다. 임의의 원점 복귀는 수행하지 않는다.
5. MES 또는 작업지시 서비스 `/mes/set_work_order`에서 새 `run_id`, 승인된 규격, 6구, `dev_test`, 지그 버전을 제출한다. 수락 후 별도 `START`로 운전을 시작한다. 수동 하역은 도착과 실제 하역을 확인한 뒤 `CONFIRM_UNLOAD`한다. 정상 대기는 공정이 끝난 시점에 `PAUSE`를 사용한다. 빈 공급 연속 횟수 초과 시 원인 확인 후 재개한다. [관찰 화면](FIELD_TWIN.md)은 선택 사항이다.
6. 이상 시 현장 비상정지 절차를 우선한다. 소프트웨어 `ESTOP`은 새 동작 차단과 취소를 요청한다. 단선·통신 상실 시 명령 전달과 실제 정지 여부를 독립적으로 확인한다. 허가·영상·중앙 상태 소실 후 기존 세션은 재사용하지 않는다. 중단된 두봇 연결은 장치와 큐 상태를 확인하고 노드를 다시 시작한다. 현물을 대조한 뒤 복구하고 새 세션에서 주문을 다시 제출한다. 부분 적재 시 기존 주문만 허용한다.

중앙 제어기의 `runs.csv`와 `events.jsonl`이 기준이다. 파트 A는 `logs/dev/field-…`에 실측 설정 사본과 진단을 남긴다. 실물 파지 성공률, 연속 동작, 실제 정지 시간·거리, 두봇의 그립 유지력, TB3의 복귀 오차는 현장에서 별도로 측정한다.
