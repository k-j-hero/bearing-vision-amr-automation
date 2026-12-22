# 컨베이어 실물 연결 준비

2026-12-21 · 파트 A · [팀 명세 F-A01~04](../../../docs/08_전체_인터페이스_및_기능정의서.md#L504) · [RPi 구동](bearing_workcell/field_conveyor.py) · [정지점 검사](bearing_workcell/field_belt.py)

컨베이어 RPi는 ROS나 Gazebo 없이 배선과 구동 설정을 검사한다. 작업 셀 호스트는 별도로 벨트 실측값과 SO-101 경로를 대조한다. 아래 두 검사는 모두 무구동이다.

## V3 벨트 실측

[V3 모의 형상](config/bench.yaml)은 배출구를 제거한 사진에서 추정했다. 보이는 벨트 길이 260 mm 중 롤러 축 사이 평탄부는 226 mm다. 투입 중심과 집기 중심을 양 끝에서 각각 24 mm 안쪽에 두면 모의 이송량은 178 mm다. 실제 이송량과 펄스 수는 현장에서 확인한다. 팀 설정의 800펄스로 이 거리가 나온다고 가정하지 않는다.

[현장 양식](FIELD_RUN.md)의 `belt.json`에 같은 설치와 공급 조건에서 실측한 값을 채운다. 길이와 좌표는 **mm**다. [보정 파일](FIELD_CALIBRATION.md)의 길이 단위는 **m**다.

| 입력 키 | 측정 기준 |
|---|---|
| `step_pulses` | 정지 시험 한 번에 사용한 양의 정수 펄스 수. 현장 설정의 `conveyor.step_pulses` 및 배선의 `confirmed_step_pulses`와 일치시킨다. |
| `flat_length_mm`, `usable_width_mm` | 곡면을 뺀 평탄부의 길이와 실제 사용 가능한 폭 |
| `entry_inset_mm` | 상류 평탄부 시작점에서 투입 부품 중심까지의 거리 |
| `pick_to_exit_mm` | 집기 기준점에서 하류 평탄부 끝까지 남은 거리 |
| `min_side_mm` | 이송 중심선에서 양쪽 사용 한계까지의 거리 중 최솟값. 유효 폭의 절반 이하다. |
| `frame_top_mm` | 작업대 상판부터 프레임 최고점까지의 높이. 벨트 윗면보다 높아야 한다. |
| `max_od_mm` | 더미와 계측 불확실성을 포함한 최대 외경 상한. 트레이 검사에 쓴 모든 로트 외경을 포함한다. |
| `stop_xy_mm` | 독립 공급 3회 이상에서 정지한 부품 중심의 마커 기준 절대 좌표 `[[x, y], …]`. 평균을 빼거나 기준점을 옮기지 않는다. |

보정 후 작업 셀 호스트에서 검사한다. `site`는 [실측 설정](FIELD_CALIBRATION.md)과 양식을 둔 폴더다.

```bash
python3 -m bearing_workcell.field_host check-belt \
  --config "$site/measured.yaml" --survey "$site/candidate.json" --belt "$site/belt.json"
```

- `travel_mm`은 평탄부 길이에서 상류·하류 거리를 뺀 값이다. 실제 펄스당 이송량은 별도로 확인한다.
- `uncertainty_mm`은 측정 불확실성과 벨트 평면의 최대 보정 오차 합이며 1.5 mm 미만이어야 한다. 여기에 기준점에서 가장 멀리 정지한 부품의 XY 거리를 더한 `stop_bound_mm`은 3 mm 미만이어야 한다.
- 상류·하류·측면 세 거리에서 각각 외경의 절반, 집기 한계 3 mm, `uncertainty_mm`을 빼고도 `clearance_mm`이 모두 양수여야 한다. 외경은 입력 상한과 모의 규격 최대 외경 중 큰 값을 쓴다. [티칭 경로](FIELD_ROUTES.md)는 개별 집기 반경과 프레임 높이도 검사한다.

## 시험 범위

저장소 루트에서 실행한다. 두 통신 시험은 노트북 내부의 임시 TCP 포트만 사용한다. 모터 드라이버와 GPIO는 시험용 객체가 대신한다.

```bash
source .vscode/part-a.bash
export PYTHONPATH="$PWD/bearing_ws/src/bearing_workcell:$PYTHONPATH"
python -m pytest -q -p no:cacheprovider bearing_ws/src/bearing_workcell/test/test_field_{conveyor,belt}.py
```

- 팀 설정의 800펄스는 가상 시계에서 상승·하강 1,600회, 주파수 상한, 가감속, 안정화와 출력 해제를 점검한다.
- 시험 시간을 줄이기 위해 별도 설정 복사본에서 공급당 3펄스로 통신을 반복한다. 일반 pymodbus 클라이언트 100회와 [파트 B 클라이언트](../bearing_logistics/bearing_logistics_py/modbus_client.py) 100회를 독립 실행한다. 시험 중 중복 명령과 쓰기 권한, 재연결, 응답 시간 초과, 정지 후 재요청과 GPIO 읽기·쓰기 실패도 검증한다.
- 실제 주파수, 정지 시간, 이동 거리, 관성, 미끄러짐과 탈조는 미측정이다. 가상 시간과 임시 포트 결과는 공식 실험에 합산하지 않는다.

## 설정 확인

컨베이어 담당자는 드라이버 자료와 실제 배선에서 확인한 값을 `wiring.json`에 적는다. 아래는 같은 항목을 YAML로 표시한 예시다. 공용 설정은 수정하지 않는다.

```yaml
chip: null
offsets: {step: null, direction: null, enable: null, fault: null, estop: null}
active_levels: {step: null, direction: null, enable: null, fault: null, estop: null}
confirmed_step_pulses: null
start_hz: null
cruise_hz: null
ramp_pulses: null
min_phase_us: null
setup_ms: null
settle_ms: null
```

| 항목 | 확인할 값 |
|---|---|
| chip, offsets | 실제 GPIO 칩 장치 경로와 해당 칩의 고유 라인 오프셋. 물리 핀 번호와의 대응을 확인한다. |
| active_levels | 각 신호가 활성일 때의 전기 레벨 0 또는 1. direction은 공급 방향이다. fault와 estop은 외부 드라이버 이상과 정지 상태를 나타내는 별도 입력이다. |
| confirmed_step_pulses | 한 번 공급에 사용한 총 펄스 수. `--config`로 지정한 현장 설정과 다르면 기동을 차단한다. |
| start_hz, cruise_hz, ramp_pulses | 시작 주파수, 운전 주파수, 양 끝 각각의 가감속 구간 펄스 수. 코드상 상한은 팀 실물 설정과 같은 2000 Hz다. 현장 설정의 상한이 더 낮으면 그 값을 적용한다. 팀 보정 기록(2026-12-22)은 500~2000 Hz에서 탈조가 없었고 9950펄스 200 mm 이송에 6.23초가 걸렸다고 적었다. |
| min_phase_us | 드라이버가 요구하는 최소 활성·비활성 유지 시간 중 더 긴 값이다. |
| setup_ms, settle_ms | 출력 허용 후 첫 펄스까지의 대기, 출력 해제 후 정지 안정화 대기다. |

기존 의존성은 PyYAML과 pymodbus 3.6.x다. GPIO를 열 때만 [libgpiod Python API](https://kernel.googlesource.com/pub/scm/libs/libgpiod/libgpiod/%2B/master/bindings/python/README.md)를 가져온다. 배포판 v1과 v2의 호출을 분리했고 이 노트북에서는 두 형태를 모의 시험했다. 실제 보드의 패키지와 입출력 지원은 현장에서 확인한다. 이 구현은 STEP·DIR·ENA 출력과 두 상태 입력이 있는 구성을 전제로 한다. 기기 인터페이스가 다르면 임의 핀을 채우지 말고 어댑터를 다시 검토한다.

컨베이어 RPi에서 같은 현장 설정 사본과 배선을 검사한다. 이 명령은 `belt.json`이나 작업 셀의 운전 승인 여부를 확인하지 않는다.

```bash
python3 -m bearing_workcell.field_conveyor \
  --config "$site/measured.yaml" --wiring "$site/wiring.json"
```

현장용 설정 복사본의 `system.mode`가 `real`이고 운전 담당자가 명시적으로 `--enable-output`을 선택할 때에만 GPIO와 서버가 열린다. 이때 B의 명령이 실제 구동으로 이어진다. 상태 입력과 소프트웨어 감시는 독립적인 물리 정지장치를 대체할 수 없다.

## 명령·정지·복구

- [Modbus 계약](../../../docs/03_인터페이스_및_로그스키마.md#L92)에 따라 팀 설정의 컨베이어 주소·포트·Unit ID를 읽는다. `cell_modbus_host`와 일치하는 제어기 한 연결만 허용한다. 이는 접속 제한이며 기기 인증 기능은 없다.
- 제어기는 매 공급 전에 명령 0을 쓰고 상태 0을 읽은 뒤 1을 보낸다. 상태 1에서 지정된 펄스와 안정화 대기가 모두 끝나면 상태 3을 유지한다. 동작 또는 완료 중의 중복 1은 무시한다. 완료 확인 후 0을 쓰면 상태 0으로 복귀한다. 다시 공급하려면 새 초기화와 상태 확인이 필요하다.
- 이송 중 명령 0, 연결 종료, 제어기 상태 조회 중단, 동작 기한 만료, 정지 입력, 드라이버 이상을 감지하면 상태 2를 유지한다. 완료 상태를 확인하지 않고 초기화하려는 경우도 중복 공급 방지를 위해 상태 2로 전환한다. TCP 연결 종료 감지와 응답 없이 멈춘 연결의 감시 기한은 다르다. 후자는 팀 설정의 `modbus_io` 1초다. 공급 전체 기한은 `conveyor_step`이다. 공용 기본값은 5초, 팀 실물 설정은 12초다.
- 정지 요청 직후 시간 목표는 별도 검증 대상이다. 모터 작업자는 대기를 최대 2ms씩 나누고 매 출력 전 정지 여부를 확인한다. 운영체제 지연이나 GPIO 오류까지 포함한 50ms 이내 실물 정지를 보장하지 않는다. 전원 단절 후 위치나 검사 전 부품 유무도 자동 복원하지 않는다.
- 오류가 발생하면 자동 재요청과 자동 재시작을 중지한다. 현장 정지 절차를 따르고 원인과 미검사품 유무를 확인한다. 이 어댑터에서는 제어기의 자동 초기화만으로 오류가 해제되지 않는다. 복구 승인을 받은 뒤 담당자가 서버를 다시 시작하고 제어기와 새 초기화를 진행한다.
- 상태 3은 펄스 발행과 안정화 과정이 끝났다는 뜻이다. 실제 베어링의 존재와 위치는 별도로 검사해야 한다. 중앙 운전 기록은 파트 B가 맡는다.

## 실물 수용 기준

[팀 시험 기준](../../../docs/08_전체_인터페이스_및_기능정의서.md#L504)에 따라 실제 입출력과 독립 정지 기능 확인 후 현장 담당자와 함께 시험한다. 정지 명령 또는 드라이버 이상 신호부터 마지막 펄스까지 50ms 미만과 상태 2 유지, 단품 10회 연속 공급에서 정지 편차 절댓값 5mm 미만과 탈조 0건, 실제 제어기 100회 연속 공급에서 폴링 누락·교착 0건을 각각 기록한다. 이송 시험의 5 mm 기준을 통과해도 SO-101 집기에는 위 3 mm 한계와 각 티칭 반경을 별도로 적용한다.
