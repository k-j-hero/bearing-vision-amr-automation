# 실물 작업 셀 상태를 Gazebo Classic에서 보기

이 화면은 현장 상태를 단방향으로 표시한다. 장비와 현장 실행기는 화면을 꺼도 독립적으로 동작한다. [Jetson HIL](GATE2_RETEST.md#실물-jetson에서-모의-d435i-영상-검사하기)은 가상 영상을 보드로 보내는 별도 시험이다. 관찰 화면은 실물 장비에 궤적·작업 지시·정지 해제를 보내지 않는다.

## 모의 데이터로 먼저 확인

ROS 2 Humble, Gazebo Classic 11, gazebo_plugins, 팀 인터페이스와 작업 셀 패키지, NumPy, PyYAML, ArUco를 지원하는 OpenCV가 필요하다. 빌드한 작업 공간 루트에서 실행한다. 92는 팀 ROS 도메인과 다른 빈 번호의 예시다. GUI가 필요하면 `--headless`만 뺀다.

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
python3 -m bearing_workcell.field_twin --demo --headless --view-domain 92
```

모의 시험은 실물 토픽을 구독하지 않는다. 여섯 관절과 표시등에 모의 상태 네 가지를 적용한 뒤 입력을 끊는다. 각 단계에서 Gazebo 관절값을 다시 읽고, 총 5회가 맞으면 `PASS`를 출력한다. 이 결과는 실제 서보의 추종 오차나 영상 판별 성능을 평가하지 않는다.

로봇과 트레이가 움직이는 약 33초 공정은 `--demo` 대신 `--demo-cell`로 본다. 빌드한 설치본이 오래되었으면 [scripts/field_view](scripts/field_view)를 쓴다. 이 스크립트는 소스 폴더의 코드를 바로 실행한다.

```bash
bash src/bearing_workcell/scripts/field_view twin --demo-cell --view-domain 92
```

`--nominal`은 보정 파일 없이 설계 좌표로 실제 신호를 표시한다. 위치 정확도는 보장하지 않는다.

## 현장 관찰

1. 카메라·팔을 관리하는 Jetson 현장 실행기가 실제 엔코더에서 읽은 여섯 축을 [팀 ROS-TOP-05](../../../docs/08_전체_인터페이스_및_기능정의서.md#L216)로 전송한다. 이 화면을 위해 다른 프로세스가 직렬 포트를 열지 않는다. 돌아가는 동안에는 구동 코드가 검사한 피드백을 재사용한다. 대기 중 읽기 허용 여부는 현장 실행기가 관리한다.
2. 관찰 노트북에서 팀 설치본과 현장 전용 CycloneDDS 설치 및 동료 주소 설정을 불러온다. 원격 관찰에는 현장망과 통하는 설정이 필요하다. 모의 시험의 Gazebo 프로세스는 로컬 연결 전용이다. 노트북과 장비의 시각차를 팀 기준 50 ms 미만으로 맞춘다.
3. 아래의 `config`와 `survey`는 같은 설치에서 검토한 설정 YAML과 보정 JSON의 로컬 경로다. 화면은 설정의 상판 높이, 작업대 기준 좌표, 실측한 `base_yaw_rad`를 사용한다. 팔·트레이·공급 위치·카메라의 설정과 보정 좌표가 다르면 시작하지 않는다.
4. 컨베이어 표시가 필요하면 노트북 사설 IPv4와 사용하지 않는 UDP 포트를 `observer`에 `IP:PORT` 형식으로 지정한다. 컨베이어 RPi 현장 실행 시 선택 인자 `--twin-destination "$observer"`를 같은 값으로 설정한다. 표시가 불필요하면 양쪽 모두 해당 인자를 생략한다. RPi는 제어기의 Modbus 접속과 독립적으로 상태값만 전송한다. UDP는 수신·인증·재전송을 보장하지 않는다.

```bash
python3 -m bearing_workcell.field_twin --view-domain 92 \
    --config "$config" --survey "$survey" --belt-listen "$observer"
```

젯슨이 중앙 RPi와 USB로만 연결되면 Wi-Fi 노트북은 `/so101/joint_states`를 직접 받지 못한다. 중앙 RPi의 ROS 환경에서 [joint_relay.py](bearing_workcell/joint_relay.py) 파일 하나를 실행하면 `/twin/so101_joint_states`로 넘겨준다. 화면은 두 토픽을 모두 구독하고, 측정 시각이 더 새로운 값만 쓴다.

파트 B의 소암 프로그램으로 움직일 때는 `joint_relay.py --udp 192.168.55.100:5101`로 켠다. 젯슨 쪽에 넣을 코드는 [so101_pose](field_handoff/20261222/so101_pose/README.md)에 있다.

## 현장 사진과 같은 모습으로 보기

`--look`을 붙이면 벽돌 작업대, 흰 상판, 컨베이어, 카메라 기둥과 TB3 통로를 2026-12-21 사진대로 그린다. 로봇, 트레이와 베어링은 위와 같은 실물 신호로 움직인다.

```bash
bash src/bearing_workcell/scripts/field_view twin --nominal --look --view-domain 92     # 실물 신호
bash src/bearing_workcell/scripts/field_view twin --demo-cell --look --view-domain 92   # 모의 공정
```

- `--picture 파일.jpg`는 전경을 1280×720 JPEG로 계속 갱신한다. 대시보드가 이 파일을 읽는다. `--headless`와 함께 쓸 수 있다.
- 신호가 없는 로봇은 숨기지 않고 마지막 자세나 대기 자세로 세워 둔다. **옆의 초록 표시가 켜진 로봇만 실물 신호로 움직인다.**
- `--arm-start 틱6개`는 첫 실물 신호가 오기 전까지 소암을 세워 둘 자세다. 멈춘 소암에서 읽은 값을 넣는다. 읽은 순간의 자세일 뿐이므로 초록 표시는 켜지지 않는다.
- `--dobot-page http://127.0.0.1:18090/api/status`는 파트 B의 두봇 조작 웹 화면에서 관절값을 0.25초마다 읽는다. 중앙 8090 포트를 SSH로 넘겨받아 쓴다. 상태 조회만 부르며, 다른 주소는 두봇을 움직이므로 거절한다. 웹 화면이 이동 중에는 답하지 않아 **이동이 끝난 뒤 자세가 바뀐다.** 홈을 잡기 전의 불가능한 자세는 버린다.
- `--tb3-docked`는 TB3를 실제로 도킹 자리에 세운 뒤 붙인다. 처음 받은 `/odom`을 도킹 위치로 보고 마커 없이 바로 따라간다. 마커가 보이면 그 위치로 다시 맞춘다.
- `--tb3-domain 32`는 TB3가 다른 ROS 도메인에서 켜졌을 때 그 도메인의 `/odom`만 듣는다. TB3 설정을 바꾸지 않고 화면만 확인할 때 쓴다. 중앙은 여전히 TB3를 보지 못하므로 통합 운전에는 도메인을 42로 맞춘다.
- 도킹 마커를 받지 못해도 중앙이 `TRAY_LOADED`를 보고하면 TB3가 도킹 위치에 있다고 보고 `/odom`을 따른다. 이때 위치는 도킹 허용 오차만큼 다를 수 있다.
- 배치는 [config/field_look.json](config/field_look.json)에 있다. 소암 위치는 실물에서 성공한 12칸 자세를 사진 속 트레이에 맞춰 구했고 평균 2.8 mm 어긋난다. 소암을 다시 고정해 12칸을 새로 티칭하면 이 값도 다시 구해야 한다.

### 파트 B 웹 뷰어와 같은 모습으로 보기

`--look web`(위에서 보려면 `--look web-top`)은 벽돌 작업대 대신 파트 B [웹 뷰어](../bearing_logistics/scripts/digital_twin/README.md)의 배치, 모양과 색으로 그린다. 신호 처리와 위의 선택 인자는 `--look`과 같다.

```bash
bash src/bearing_workcell/scripts/field_view twin --nominal --look web --view-domain 92     # 실물 신호
bash src/bearing_workcell/scripts/field_view twin --demo-cell --look web --view-domain 92   # 모의 공정
```

- 두봇, 소암, 트레이와 TB3 위치는 파트 B의 `dobot_teach_real.yaml`과 `so101_12pockets_ik_real.json`에서 계산한다. 다시 티칭하면 화면도 따라 바뀐다. 소암은 집게가 실제로 베어링을 무는 점을 12칸에 맞추므로 웹 뷰어보다 약 1 cm 옆에 선다. 웹 뷰어는 그 점에서 11 mm 떨어진 URDF 표시점을 맞춘다.
- 트레이 0.5도와 TB3 0.83도의 기울기, 글자 라벨, 버튼, 상태 카드와 로그는 그리지 않는다. 공용 구역 상자와 대기 부채꼴은 그림일 뿐 안전 판정이 아니다.
- TB3 모델은 `turtlebot3_description` 패키지에서 읽는다. 없으면 기존 TB3 모습으로 나온다.

## 표시와 한계

| 화면 | 입력과 해석 |
|---|---|
| SO-101 | `bearing_field_vision`이 발행한 `/so101/joint_states`의 여섯 실측 각도(rad)를 반영한다. `bearing_ik_cell`이 발행한 값도 받는다. 50 ms마다 가장 최근 표본을 확인한다. 새 측정이 없으면 시각을 갱신하지 않으며 1초 뒤 팔을 숨긴다. |
| 벨트 옆 표시등 | 컨베이어 RPi의 `reg[1]` 상태를 파랑 IDLE, 주황 MOVING, 빨강 FAULT, 초록 DONE으로 표시한다. 직전 1초 내 해당 RPi에서 받은 값만 표시한다. 벨트 위치·이송 거리는 측정되지 않는다. |
| 팔 옆 표시등 | B 제어기 `bearing_orchestrator`의 `/cell/state`에서 `estop_latched`가 참이면 빨강, 거짓이면 청록이다. 구동 허가를 의미하지 않는다. |
| 슬롯 옆 막대 | B가 보고한 슬롯별 개수를 한 칸씩 표시한다. 화면의 포켓은 기준 위치이며 실제 물체나 트레이의 검출 위치를 나타내지 않는다. |
| 도킹 마커 벽 위치의 보라색 표시등 | TB3 전면 카메라 노드의 `/amr/marker_pose`를 최근 1초 안에 수신했다. 터미널의 `dx`와 `dy`는 목표까지 남은 전방·좌측 오차(mm), `dyaw`는 방향 오차(도)다. 실제 도킹 판정은 B가 담당한다. |
| 두봇 | `dobot_handover`의 `/dobot/joint_states`를 반영한다. 신호가 없으면 숨긴다. 현재 실물 노드는 이 토픽을 발행하지 않으므로 B의 수정이 필요하다. 대기 위치도 받은 관절값을 그대로 따른다. |
| TB3 | `/odom`을 따른다. 도킹 마커가 보일 때 작업 셀 좌표에 맞추며, 한 번도 맞추지 못했으면 숨긴다. 마커가 없는 동안에는 바퀴 미끄러짐 오차가 쌓인다. |
| 트레이·베어링 | **추정 표시다.** 위치 센서가 없으므로 흡착 상태(`/dobot/suction_active`), 집게 각도, 슬롯 상태와 수량으로 계산한다. 벨트 위 부품은 컨베이어가 MOVING인 동안만 200 mm를 약 6.2초에 가는 속도로 움직인다. 중간에 멈추면 그 자리에 서고, DONE이면 집기 위치에 선다. |
| 터미널 | 셀·AMR 상태, 슬롯별 상태와 수량, 두봇·TB3 수신 여부를 표시한다. B의 상태가 2초 이상 갱신되지 않으면 셀 표시를 지운다. 5초마다 화면 속 로봇 끝점과 계산값의 차이를 출력한다. |

노트북의 현장 ROS 프로세스는 구독 전용이다. 한 방향으로만 열린 로컬 소켓으로 관측값을 전달한다. 별도 Gazebo 프로세스는 전용 ROS 도메인, 루프백 주소, 임시 포트에서 실행한다. 기존 작업 셀의 카메라, 접촉, `ros2_control`, 컨베이어 제어, 집기 액션을 불러오지 않는다. 현장 실측, 공정 안전 판정, 공식 기록은 각 장비와 팀 제어기에서 확인한다.

[관측값 검증](bearing_workcell/field_twin.py) · [Gazebo 화면](bearing_workcell/twin_view.py) · [컨베이어 상태 전송](bearing_workcell/twin_belt.py) · [시험](test/test_field_twin.py)

## 팀원 신호 받기 (2026-12-23)

- 팀원 프로그램이 이미 읽은 값을 UDP JSON 5종(`inspect`, `so101`, `dobot`, `conveyor`, `tb3`)으로 중앙 `192.168.110.135:5102`에 보내고, 팀원의 중계가 노트북으로 넘긴다. 팀원 프로그램에 아무것도 붙이지 않으며, 노트북은 아무것도 보내지 않는다.
- 노트북에서 `scripts/field_view listen 192.168.110.111:5102 기록.jsonl`이 그 값을 `/twin/telemetry` 토픽으로 바꾸고 받은 시각과 함께 기록한다.
- 화면은 도착한 시각을 기준으로 삼는다. 젯슨 시계가 약 14시간 느리기 때문이다.
- 두봇은 `j_deg`가 있어야 팔이 움직인다. `/cell/state`가 없으면 베어링을 집고 놓는 시점은 집게 움직임으로 추정한다.
- 터틀봇은 `MOVING`의 `odom`(m, m, 도)을 마지막 도킹 자리에 더해 움직이고, `DOCKED`가 오면 도킹 자리에 선다. 주행 중 `odom`이 0부터 다시 시작하면 재도킹으로 보고 서 있던 자리에서 잇는다. 그 사이 두봇이 트레이를 들었으면 새 주행으로 보고 도킹 자리에서 시작한다.
- 중간에 멈춘 터틀봇을 두봇 동작 없이 손으로 되돌리고 다시 주행하면 재도킹과 구별할 수 없다. 이때는 `twin`과 `ship`을 다시 켠다.
- RoboDK 1라인은 터틀봇이 도킹 자리를 떠난 것만 신호로 받는다. 슬롯과 수량은 신호에 없어 A, 6개로 둔다. 실적이 아니다.
- 컨베이어: `--belt-modbus 192.168.110.141:5020`은 `reg[1]`을 0.1초마다 읽는다. 쓰기 기능은 없다. 직접 GPIO로 돌릴 때는 `conveyor` 패킷을 쓴다.
- 검사 결과: `scripts/field_view inspect`가 젯슨 판정과 사진을 그대로 표시한다. 노트북에서 다시 판정하지 않는다.
