# 컨베이어 실물 연결 준비

2026-12-18 · 파트 A · [팀 명세 F-A01~04](../../../docs/08_전체_인터페이스_및_기능정의서.md#L504) · [구현](bearing_workcell/field_conveyor.py) · [시험](test/test_field_conveyor.py)

기존 Gazebo와 Mock 경로는 유지했다. 새 모듈은 ROS나 Gazebo 없이 컨베이어 RPi에서 사용하도록 분리했다. 기본 동작은 설정 검사다. 실물 핀과 모터를 사용한 검증은 남아 있다.

## 시험 범위

저장소 루트에서 실행한다. 두 통신 시험은 노트북 내부의 임시 TCP 포트만 사용한다. 모터 드라이버와 GPIO는 시험용 객체가 대신한다.

```bash
source .vscode/part-a.bash
export PYTHONPATH="$PWD/bearing_ws/src/bearing_workcell:$PYTHONPATH"
python -m pytest -q -p no:cacheprovider bearing_ws/src/bearing_workcell/test/test_field_conveyor.py
```

- 팀 설정의 800펄스는 가상 시계에서 상승·하강 1,600회, 주파수 상한, 가감속, 안정화와 출력 해제를 점검한다.
- 시험 시간을 줄이기 위해 별도 설정 복사본에서 공급당 3펄스로 통신을 반복한다. 일반 pymodbus 클라이언트 100회와 [파트 B 클라이언트](../bearing_logistics/bearing_logistics_py/modbus_client.py) 100회를 독립 실행한다. 시험 중 중복 명령과 쓰기 권한, 재연결, 응답 시간 초과, 정지 후 재요청과 GPIO 읽기·쓰기 실패도 검증한다.
- 실제 주파수, 정지 시간, 이동 거리, 관성, 미끄러짐과 탈조는 미측정이다. 가상 시간과 임시 포트 결과는 공식 실험에 합산하지 않는다.

## 설정 확인

컨베이어 담당자는 드라이버 자료와 실제 배선에서 확인한 값을 별도 로컬 YAML에 적는다. 아래 빈 칸은 **자동으로 추정하지 않는다**. 공용 설정은 수정하지 않는다.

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
| confirmed_step_pulses | 기구와 드라이버 설정에 따라 검수한 한 번 공급의 총 펄스 수. 공용 설정과 다르면 기동을 차단한다. |
| start_hz, cruise_hz, ramp_pulses | 시작 주파수, 운전 주파수, 양 끝 각각의 가감속 구간 펄스 수. 팀 주파수 상한은 350 Hz다. |
| min_phase_us | 드라이버가 요구하는 최소 활성·비활성 유지 시간 중 더 긴 값이다. |
| setup_ms, settle_ms | 출력 허용 후 첫 펄스까지의 대기, 출력 해제 후 정지 안정화 대기다. |

기존 의존성은 PyYAML과 pymodbus 3.6.x다. GPIO를 열 때만 [libgpiod Python API](https://kernel.googlesource.com/pub/scm/libs/libgpiod/libgpiod/%2B/master/bindings/python/README.md)를 가져온다. 배포판 v1과 v2의 호출을 분리했고 이 노트북에서는 두 형태를 모의 시험했다. 실제 보드의 패키지와 입출력 지원은 현장에서 확인한다. 이 구현은 STEP·DIR·ENA 출력과 두 상태 입력이 있는 구성을 전제로 한다. 기기 인터페이스가 다르면 임의 핀을 채우지 말고 어댑터를 다시 검토한다.

아래 명령은 설정만 검사한다. WIRING에는 검수한 파일 경로를 지정한다.

```bash
python -m bearing_workcell.field_conveyor \
  --config bearing_ws/src/bearing_interfaces/config/config.yaml \
  --wiring "${WIRING:?실측한 배선 설정 파일 경로가 필요합니다}"
```

현장용 설정 복사본의 `system.mode`가 `real`이고 운전 담당자가 명시적으로 `--enable-output`을 선택할 때에만 GPIO와 서버가 열린다. 이때 B의 명령이 실제 구동으로 이어진다. 상태 입력과 소프트웨어 감시는 독립적인 물리 정지장치를 대체할 수 없다.

## 명령·정지·복구

- [Modbus 계약](../../../docs/03_인터페이스_및_로그스키마.md#L92)에 따라 팀 설정의 컨베이어 주소·포트·Unit ID를 읽는다. `cell_modbus_host`와 일치하는 제어기 한 연결만 허용한다. 이는 접속 제한이며 기기 인증 기능은 없다.
- 제어기는 매 공급 전에 명령 0을 쓰고 상태 0을 읽은 뒤 1을 보낸다. 상태 1에서 지정된 펄스와 안정화 대기가 모두 끝나면 상태 3을 유지한다. 동작 또는 완료 중의 중복 1은 무시한다. 완료 확인 후 0을 쓰면 상태 0으로 복귀한다. 다시 공급하려면 새 초기화와 상태 확인이 필요하다.
- 이송 중 명령 0, 연결 종료, 제어기 상태 조회 중단, 동작 기한 만료, 정지 입력, 드라이버 이상을 감지하면 상태 2를 유지한다. 완료 상태를 확인하지 않고 초기화하려는 경우도 중복 공급 방지를 위해 상태 2로 전환한다. TCP 연결 종료 감지와 응답 없이 멈춘 연결의 감시 기한은 다르다. 후자는 팀 설정의 `modbus_io` 1초다. 공급 전체 기한은 `conveyor_step` 5초다.
- 정지 요청 직후 시간 목표는 별도 검증 대상이다. 모터 작업자는 대기를 최대 2ms씩 나누고 매 출력 전 정지 여부를 확인한다. 운영체제 지연이나 GPIO 오류까지 포함한 50ms 이내 실물 정지를 보장하지 않는다. 전원 단절 후 위치나 검사 전 부품 유무도 자동 복원하지 않는다.
- 오류가 발생하면 자동 재요청과 자동 재시작을 중지한다. 현장 정지 절차를 따르고 원인과 미검사품 유무를 확인한다. 이 어댑터에서는 제어기의 자동 초기화만으로 오류가 해제되지 않는다. 복구 승인을 받은 뒤 담당자가 서버를 다시 시작하고 제어기와 새 초기화를 진행한다.
- 상태 3은 펄스 발행과 안정화 과정이 끝났다는 뜻이다. 실제 베어링의 존재와 위치는 별도로 검사해야 한다. 중앙 운전 기록은 파트 B가 맡는다.

## 실물 수용 기준

[팀 시험 기준](../../../docs/08_전체_인터페이스_및_기능정의서.md#L504)에 따라 실제 입출력과 독립 정지 기능 확인 후 현장 담당자와 함께 시험한다. 정지 명령 또는 드라이버 이상 신호부터 마지막 펄스까지 50ms 미만과 상태 2 유지, 단품 10회 연속 공급에서 정지 편차 절댓값 5mm 미만과 탈조 0건, 실제 제어기 100회 연속 공급에서 폴링 누락·교착 0건을 각각 기록한다. 모의 시험과 현장 시험은 구분한다.
