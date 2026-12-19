# D435i 실물 입력과 끊김 점검

[실행 모듈](bearing_workcell/field_camera.py) · [모의 시험](test/test_field_camera.py) · [팀 인터페이스](../../../docs/08_전체_인터페이스_및_기능정의서.md#L212)

12월 18일 노트북에서 카메라 SDK 대역으로 점검했다. Jetson에서 RSUSB 모듈 로드를 확인했다. 실제 D435i 인식과 보드 발열·프레임 손실률, 카메라 보정 정확도는 현장에서 확인해야 한다. 이 모듈은 로봇이나 벨트에 명령을 보내지 않는다.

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

첫 시험은 25건 통과, 4건 제외다. Humble 환경에서는 29건을 통과했다. 모의 SDK에서 만든 실제 ROS 메시지를 기존 `Camera` 구독 콜백에 전달해 영상과 내부값의 일치를 확인했다. 발행기 시험은 노드를 대역으로 교체했다. 실제 DDS 송수신률은 별도로 측정한다.

## 21일 이후 실물 카메라만 점검하기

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
