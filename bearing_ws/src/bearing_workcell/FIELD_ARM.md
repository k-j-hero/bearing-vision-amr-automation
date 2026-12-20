# SO-101 실물 전환 준비

2026-12-18 · 파트 A · [코드](bearing_workcell/field_arm.py) · [시험](test/test_field_arm.py) · [팀 사양](../../../docs/08_전체_인터페이스_및_기능정의서.md#L462)

## 현재 범위

기존 ROS Python 3.10 환경의 pyserial 3.5를 사용한다. 노트북에서 확인한 LeRobot 0.6.0 및 feetech-servo-sdk 1.0.0은 별도 Python 3.12 환경에 그대로 둔다. Jetson의 패키지 설치 여부와 실물 모터 응답은 이 시험에서 확인하지 않았다. 이 모듈은 시리얼 통신과 관절 위치를 담당한다. [ROS 서버](bearing_workcell/field_server.py)와 [경로 실행기](bearing_workcell/field_cycle.py)는 모의 장치로 연결했다. 실측 경로와 안전 허가, 실제 파지 성공 여부는 현장에서 확인해야 한다.

실물에 쓰기 전에 장비 담당자와 링크별 영점과 회전 방향, 고유 ID, 전원 사양, 서보의 단회전 위치 모드, 기계적 범위 및 정지 수단을 확인한다. 소프트웨어의 정지 요청은 독립적인 물리 정지 수단을 대체할 수 없다. 통신이 끊어지면 마지막 장치 명령이 계속될 수 있다. 실물 승인 전에는 자동 구동하지 않는다.

## 모의 시험 재현

저장소 루트에서 실행한다. 아래 명령은 실물 포트를 열지 않는다.

```bash
source .vscode/part-a.bash
pkg=bearing_ws/src/bearing_workcell
export PYTHONPATH="$PWD/$pkg:$PYTHONPATH"
python -m bearing_workcell.field_arm --help
python -m pytest -q "$pkg/test/test_field_arm.py" "$pkg/test/test_field_cycle.py" "$pkg/test/test_field_ros.py"
```

모의 서보와 리눅스 가상 시리얼에서 63건 통과. 가상 포트에서는 pyserial로 여섯 축을 읽고 목표 패킷 하나를 보낸 뒤 여섯 축을 재확인했다. 취소, 비상정지, 허가 상실, 손상된 응답, 짧은 쓰기, 시간 초과, 단선 및 재시작 차단을 별도 검증했다. 이 결과만으로 실물 200ms 정지 성능이나 실제 하중에서의 안전성을 판단할 수 없다.

[경로 단위 시험](test/test_field_cycle.py) 95건과 [ROS 2 연동 시험](test/test_field_ros.py) 14건도 통과했다. 각 연동 시험은 노트북 로컬 통신과 전용 이름 공간을 사용했다. ROS 서비스, 액션, 정지 토픽은 실제 메시지를 주고받았고 팔, 카메라, 판정 및 안착 측정은 모의 장치로 대체했다.

## 검사부터 안착 확인까지

1. `InspectPart`가 전달한 규격과 픽 좌표를 다음 `PickPlace`에서 한 번만 사용한다. 파트 B가 주문 규격 불일치로 양품을 `NG`와 `NG_ZONE`으로 보내는 경우를 허용하고, 불량을 양품으로 올리는 경우는 구동 전 차단한다.
2. 실측 후 승인한 `Route`는 접근, 열기, 하강, 파지, 상승, 이동, 하강, 해제, 상승, 시야 밖 후퇴 순서의 관절 위치를 담는다. 첫 요청 전에 전체 관절 범위·구간 변위·집게 방향과 현재 시작 자세를 검사한다. 각 구간이 끝날 때 위치를 재확인한다. 외부 피드백은 팀 규약의 네 단계만 전송한다.
3. 트레이 경로에서는 마지막 후퇴 자세를 확인한 뒤 `VerifyPlace`를 한 번 요청한다. 후퇴 이전에 찍힌 영상과 반사로 인한 확인 실패는 성공으로 처리하지 않는다. 분리 경로는 트레이 검사를 생략하므로 이 경우의 성공은 경로 완료만 뜻한다.
4. 진행 중에 취소나 비상정지를 받으면 다음 구간을 시작하지 않는다. 중복 목표와 동시 검사, 정지 해제만으로 재시도하는 요청도 차단한다. 시험에서는 첫 구간 도중 중지한 뒤 추가 관절 요청이 없었다.

실물 승인 전에는 각 경로에서 다음을 따로 확인한다.

- [ ] 실측한 카메라·벨트·포켓 기준으로 픽 오차와 트레이 간섭을 계산하고, 여섯 관절이 이동하는 동안의 충돌 여유와 작업대 방향을 확인한다. 관절 변위 검사만으로 실제 하강 방향과 간섭 여부를 판정할 수 없다.
- [ ] 집게 폭, 파지력, 이송 중 낙하, 해제 후 안착을 실제 베어링별로 확인한다. 모터의 위치 도달만으로 파지 성공을 판정할 수 없다.
- [ ] 비상정지, 통신 단절, 전원 차단 시의 정지 시간과 잔여 이동을 별도로 측정한다. 정지 시각과 서보 표본, 영상, 제어기 로그를 같은 시험 식별자로 보관한다.

## 현장 읽기 및 티칭

설정의 `hardware_ports.so101_serial` 단일 장치만 1Mbps로 연다. 다른 프로그램의 포트 사용을 중지한 뒤 장비 구성을 확인한 담당자가 수행한다. 모터 전체를 탐색하거나 ID, 토크, 영점, 속도, 가속도를 변경하는 명령은 없다.

- `python -m bearing_workcell.field_arm --read --ids` 뒤에 실측으로 확인한 여섯 ID를 순서대로 입력한다. 순서는 `shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll gripper`다. 정지한 시점의 원시 레지스터값을 표준 출력으로 확인한다.
- 보정 후에는 `python -m bearing_workcell.field_arm --read --profile "$SO101_PROFILE"`로 관절별 `position_rad`도 확인한다. 작업대 원점과 베이스, 픽 위치, 슬롯별 포켓, 집게 중심의 대응은 별도 실측이 필요하다. 출력은 관절 스냅샷이며 작업대 좌표 보정값을 자동 변경하지 않는다.

`SO101_PROFILE`은 현장 확인을 마친 로컬 JSON 파일 경로다. 최상위 키는 위 관절명 여섯 개로 구성한다. 관절마다 다음 정수값이 모두 필요하다. 시험 코드의 예제는 가상 장치 전용이다.

| 필드 | 확인할 값 |
| --- | --- |
| `motor_id` | 물리 관절에 대응하는 고유 ID |
| `zero_tick`, `sign` | URDF 0 rad의 엔코더값, 정방향 부호 1 또는 -1 |
| `min_tick`, `max_tick`, `homing_raw` | 승인된 가동 범위와 장치에서 읽은 오프셋 원시값 |
| `velocity_limit`, `acceleration_limit` | 해당 서보·펌웨어에서 검증한 속도와 가속도의 기준 상한. 단위는 각 레지스터 단위 |
| `tolerance_tick`, `max_step_tick` | 정지 판정 허용 오차와 승인된 구간당 최대 변위 |

## 제어기 연결 시 조건

- `FieldArm(load_axes(path), mode='real', permit=callback)`에서 허가 콜백은 지연 없이 현재 운전 허가를 판정해야 한다. 허가 기본값은 차단이다. 상위 제어기는 비상정지 토픽을 `emergency(msg)`에 연결하고, 통신 상태와 장치 소유권, 경로 승인, 보호 상태를 계속 확인한다. 정지 상태 미수신 시 구동은 거부된다.
- `read()`는 관절 순서대로 rad를 반환한다. `move(target_rad, deadline=...)`는 단일 구간 요청으로 절대 `monotonic()` 마감 시각이 필수다. 한 액션 내에 같은 마감 시각을 사용한다. 서보의 기존 속도·가속도가 각각 승인 기준 × 공용 설정 배율 이하여야 한다. 배율이 0 이하 또는 팀 상한 0.3 초과이거나 서보 제한이 0이면 거부한다. 설정을 읽어 검사하는 방식이므로 실제 속도와 가속도는 별도로 측정한다.
- 위치 제어 중 단일 회전 모델 777과 프로필의 일치를 검사한다. 목표 위치 두 바이트만 여섯 축에 동시에 요청하고 목표값, 현재값, 정지 상태를 다시 읽는다. 각 회차에 설정의 관절 상태 표본 주기와 액션 잔여 시간 중 짧은 쪽을 적용한다. 포트 오류와 시간 초과는 `COM_TIMEOUT`, 장치 이상과 동작 차단은 `JIG_GRASP_FAIL`로 전달한다.
- `interrupt()` 또는 `emergency(msg)`가 동작을 차단하면 기존 세션은 다시 열리지 않는다. 진행 중인 요청은 새 관절 표본과 제한을 확인할 수 있을 때만 현재값 유지 요청을 한 번 보낸다. `hold_verified`는 표본상 유지 확인 시 True, 실패 시 False, 유지 시도가 없으면 None이다. 단선 시 보관된 좌표를 재전송하지 않는다. 물리 상태를 확인한 뒤 기존 연결을 `close()`하고 새 세션에서 다시 검증해야 한다. 자동 복귀나 Z 상승은 실행하지 않는다.

프로토콜 근거는 [Feetech 직렬 통신 구현](https://github.com/ftservo/FTServo_Arduino/blob/main/src/SCS.cpp), [STS 위치 제어 구현](https://github.com/ftservo/FTServo_Arduino/blob/main/src/SMS_STS.cpp), [LeRobot Feetech 제어기](https://github.com/huggingface/lerobot/blob/main/src/lerobot/motors/feetech/feetech.py)와 설치된 제어표다.
