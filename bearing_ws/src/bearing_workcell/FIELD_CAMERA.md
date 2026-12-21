# D435i 실물 입력과 끊김 점검

[실행 모듈](bearing_workcell/field_camera.py) · [모의 시험](test/test_field_camera.py) · [팀 인터페이스](../../../docs/08_전체_인터페이스_및_기능정의서.md#L212)

12월 21일 Jetson에서 USB 3.2로 연결한 D435i를 확인했다. 카메라 단독 진단은 로봇이나 벨트에 명령을 보내지 않는다. [현장 시험 기록](../../../docs/logs/EXPERIMENT_WORKLOG.md)에서 `20261221-CAM01`부터 검색하면 초기화 실패와 후속 시험을 볼 수 있다.

## 실제 촬영과 관제에서 확인한 범위

- **시작 시간** · SDK 시작부터 첫 RGB까지 1.844초가 걸려 기존 1초 제한을 넘겼다. [파트 A 설정](config/bench.yaml)의 `camera_startup_timeout_s`는 장치를 열고 첫 유효 프레임을 기다리는 데만 5초를 허용한다. 시작 중에도 1초 이상 지난 프레임과 미래 시각은 거부한다. 이후 프레임 대기와 무응답 판정에는 공용 `camera_frame` 1초를 적용한다.
- **RGB 전송** · 별도 진단에서 초기 대기를 늘려 젯슨 내부에 RGB와 CameraInfo 450쌍을 발행했다. 전용 Wi-Fi 미리보기에서 720p Q80은 450/450장, 360p Q90 재시험은 900/900장을 수신했다. 두 시험 모두 수신 속도는 14.85 fps였다. 수집 단계의 프레임 번호 누락, 잘못된 시각과 USB 분리 이력은 계속 추적한다.
- **카메라 역할** · 현장 관제 화면의 Innomaker 탑뷰는 작업대와 트레이를, D435i는 벨트 정지점을 비춘다. 현재 실물 검사와 안착 검증 코드는 D435i 한 대의 보정 결과를 공유한다. D435i에 두 트레이가 보이지 않으면 그 배치로 안착 검증을 승인할 수 없다. 탑뷰를 검사에 사용하려면 카메라별 내부값과 좌표 변환을 따로 검증해야 한다.

## V3 정지점 검사와 카메라 위치

실물의 [검사 서비스](bearing_workcell/field_server.py)는 정지한 베어링을 D435i 원본에서 찾는다. [검사 함수](bearing_workcell/field_vision.py)는 마커로 투영한 정지점 주위 44 × 44 mm를 잘라 검출기에 전달한다. 같은 장치로 로봇 퇴피 후 트레이도 확인한다. [근접 카메라](bearing_workcell/belt_view.py)는 별도로 켤 수 있는 모의 관찰용이다.

- **첫 배치 후보** · 사진 `1000013860.jpg` 방향에서 ID 0 검은 사각형 중심을 원점으로 둔다. 오른쪽 90 mm, 위쪽 90 mm 지점의 수직 상공에 RGB 광학 중심을 둔다. 마커가 붙은 상판에서 렌즈까지 540 mm다. 벨트 상면이 55 mm이면 렌즈와 벨트 사이는 485 mm다. 긴 영상 축을 벨트 진행선과 평행하게 두고 상판을 직각으로 내려다본다. 지지대는 동작 공간 밖에 고정한다.
- **비교** · 1280 × 720, 가로 화각 69°의 정적 Gazebo 모형에서 이 후보와 기존 공용 위치 (90, 135, 540) mm 모두 정지점과 마커가 보였다. 같은 방향에서 정지점 직상부 (195, −10, 540) mm로 옮기면 마커가 잘렸다. 추천 후보에서 모의 팔의 기본 대기 자세는 NG 구역 일부를 가렸다. 모의 `clear_rad` 자세에서는 정지점·마커·두 트레이·NG 구역이 모두 보였다. 실제 팔의 자세는 따로 확인한다.
- **고정 전** · 전원을 넣어 구동하기 전 상판·벨트 지지부와 케이블을 고정한다. 카메라만 켜고 720p 원본에서 ID 0 네 모서리, 베어링 윤곽과 검사 영역, 두 슬롯 12포켓을 확인한다. 각 로봇의 검사·안착 확인 시점에 가림이 없어야 한다. 현장 렌즈의 실제 화각과 반사광도 확인한다. [보정](FIELD_CALIBRATION.md)과 [정지점 실측](FIELD_CONVEYOR.md)을 다시 하고, 3규격 및 실제 정상·불량 표본의 결과를 따로 기록한다.

위 좌표는 비교용 설치안이다. 공용 설정은 그대로 두고 실측된 카메라 자세를 현장 설정에 사용한다. 인쇄 매트가 위 사진과 같은 방향일 때 `marker_axes`는 `x_right_y_up`이다.

## 장비 없이 다시 시험하기

저장소 루트에서 실행한다. 카메라가 없어도 설치된 SDK를 호출하지 않는다. ROS 초기화 없이 돌리는 첫 시험에서는 ROS 메시지·발행기 관련 네 건을 건너뛴다.

```bash
PYTHONNOUSERSITE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  PYTHONPATH="$PWD/bearing_ws/src/bearing_workcell" \
  python3 -m pytest -q -p no:cacheprovider bearing_ws/src/bearing_workcell/test/test_field_camera.py

source .vscode/part-a.bash
export PYTHONPATH="$PWD/bearing_ws/src/bearing_workcell:$PYTHONPATH"
python3 -m pytest -q -p no:cacheprovider bearing_ws/src/bearing_workcell/test/test_field_camera.py
```

모의 SDK로 초기 대기, 프레임 만료, 시각 오류와 USB 해제를 검사한다. 모의 SDK에서 만든 실제 ROS 메시지를 기존 `Camera` 구독 콜백에 전달해 영상과 내부값의 일치를 확인했다. 발행기 시험은 노드를 대역으로 교체했다. 실제 DDS 송수신률은 별도로 측정한다.

## 실물 카메라만 점검하기

1. Jetson 또는 노트북의 ROS 2 Humble과 팀 설정을 불러온다. Jetson에서 [시험 환경](FIELD_READINESS.md)을 불러온다. 노트북에서는 촬영 명령의 python3 대신 bearing_ws/src/bearing_workcell/tools/field-python을 쓴다. 실행할 Python 환경에 팀 지정 `pyrealsense2`가 있어야 한다. 카메라 한 대의 일련번호를 확인한다. RealSense Viewer, Gazebo 카메라와 다른 실물 영상 발행기는 먼저 종료한다.
2. 이 진단 발행기는 `ROS_LOCALHOST_ONLY=1`과 팀의 ROS 도메인을 요구한다. 송신과 관찰을 카메라가 연결된 같은 컴퓨터에서 한다. 다른 장치의 정지 신호를 이 로컬 전용 발행기가 받을 것으로 가정하지 않는다.
3. 다음은 실물 연결 후에만 실행한다. 두 번째 터미널에서 같은 환경을 불러오고 `python3 -m bearing_workcell.watch --mode real --raw --after 5`로 원본을 확인할 수 있다. 기록기는 `logs/dev`와 `dev_test`일 때만 쓴다.

```bash
read -r -p '연결한 D435i 일련번호 입력 > ' D435I_SERIAL
python3 -m bearing_workcell.field_camera --serial "$D435I_SERIAL" --frames 450
```

발행 쌍 수는 송신 측 기록이다. `watch`의 진단 사진은 일부만 저장하므로 수신 손실률은 각 구독자가 받은 시각 쌍 수와 대조해 확인한다. 영상은 `/camera/color/image_raw`의 RGB8, 내부값은 `/camera/color/camera_info`로 보낸다. 두 메시지는 같은 시각과 광학 프레임을 사용한다. 기본 프로필은 1280×720, 15Hz다. 깊이·관성 센서는 열지 않는다.

## 검사·적재 확인과 함께 쓸 때

비전 노드 안에서 `D435i.from_team_config(serial=...)` 인스턴스를 한 번만 연다. 진단 발행기를 따로 실행하지 않는다. 같은 핸들을 검사와 퇴피 후 안착 확인에 공유한다.

```python
from bearing_workcell.field_camera import D435i

with D435i.from_team_config(serial=serial) as camera:
    frame = camera.capture()
    bgr, info = frame.bgr_info()
    # 검사 또는 보정 처리 후, 결과 채택 직전에 다시 확인한다.
    camera.check(frame)
```

- `capture(deadline=...)`는 `time.monotonic()` 기준 절대 마감과 팀의 프레임 제한 1초 중 앞선 시각까지만 기다린다. 정지 확인 이후 호출하면 호출 시각보다 늦은 SDK 촬영 시각을 요구한다. `fresh=False`는 연속 출력용이다.
- 노출 시작 시각과 SDK 시각은 다를 수 있다. 실제 정지 후 진동 및 노출이 안정되었는지 별도 확인한다. SDK의 `global_time` 또는 `system_time`만 허용한다. 장치 자체 시계만 계속되면 시간 동기화를 확인한다.
- 표준 Brown 계수 또는 왜곡이 없는 지원 프로필을 처리한다. 0이 아닌 inverse/modified Brown 계수는 그대로 OpenCV 보정에 넣지 않는다. 지원하지 않는 프로필은 촬영을 중단하며 실제 카메라의 보정값을 다시 검토해야 한다.
- 단일 소유 잠금은 같은 Linux 네트워크 네임스페이스에서 이 모듈을 쓰는 프로세스에 적용된다. 다른 프로그램의 USB 선점은 SDK 오류로 처리한다. 일련번호가 바뀌거나 연결이 끊기면 이전 영상으로 결과를 만들지 않는다.
- 정지 콜백에서 `camera.stop()`을 호출한다. 대기자와 기존 프레임이 무효화된다. `CameraFault` 발생 시 `COM_TIMEOUT`을 반환하고 피킹 좌표를 폐기한다. SDK 오류·영상 단절·정지 후에는 기존 인스턴스를 닫고, 원인과 일련번호를 확인한 뒤 새 인스턴스로 재기동한다. 정지 해제 신호만으로 촬영을 재개하지 않는다. 이 동작은 장비의 물리적 정지를 보장하지 않는다.

SDK 동작 근거는 [RealSense Python 파이프라인](https://github.com/realsenseai/librealsense/blob/master/wrappers/python/pyrs_pipeline.cpp), [프레임 시계 구분](https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_frame.h), [왜곡 모델 정의](https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_types.h)에 있다.
