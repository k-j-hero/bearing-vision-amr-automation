# 파트 A 개발 및 시뮬레이션 인수인계

> **12월 21일 V3 현장 준비** · [장비별 양식과 무구동 검사](FIELD_RUN.md)에서 시작한다. [매트 축과 벨트 높이 보정](FIELD_CALIBRATION.md) → [벨트 실측표와 정지점 검사](FIELD_CONVEYOR.md) → [SO-101 경로 확인](FIELD_ROUTES.md) 순으로 진행한다. 아래 이전 시험 기록은 V3 실물 검증과 구분한다.

2026-12-16 · 임나경 · `feat/a-init` · `dev_test` · Ubuntu 노트북과 Jetson Orin Nano

**[12월 19일 모의 D435i 검사와 SO-101 연동](GATE2_RETEST.md#jetson-없이-자동-이송-주문-두-건-재현하기)**

노트북 단독 시험과 [실물 Jetson 연동 시험](GATE2_RETEST.md#실물-jetson에서-모의-d435i-영상-검사하기) 모두 상부 영상은 모니터링에 사용한다. 연동 시험에서는 Jetson이 벨트의 근접 RGB 영상으로 모의 표식과 규격을 판별하고 SO-101 파지 위치를 계산한다. 두봇 인계와 TB3 이동은 모의 응답이다.

**[12월 18일 실물 전환 준비와 현장 확인 순서](FIELD_READINESS.md)**

**[12월 15일 시험 범위와 재현 방법](GATE2_RETEST.md#5-12월-15일-병합-제어기-재점검)**

팀 제어기의 검사와 적재 경로를 실물 Jetson, Gazebo 모의 카메라·컨베이어·SO-101로 시험했다. 고정 지그에서 매회 18개를 처리해 12개를 적재하고 6개를 배출했다. 세 회차 중 한 회차에는 흐림과 반사를 넣어 재촬영 4건을 확인했다. 자동 트레이 이송 스레드는 이 시험에서만 대기시켰다.

전체 공정에 연결하기 전에 비상정지 뒤 늦게 도착한 응답, 전체 일시정지 뒤 새 이송 시작, 복귀 실패 뒤 완료 수 증가를 팀 제어기에서 재검증해야 한다. [손잡이 트레이 시험편](TEAM_TRAY.md)은 실물에서 바닥 높이와 집게 여유를 확인해야 한다.

- 새로 받은 저장소에서는 [로컬 Mock 시험](#처음-받은-소스에서-노트북-mock-한-사이클-실행)부터 진행한다. Jetson과 학습 가중치 없이 실행할 수 있다.
- [팀 제어기 시험](UT01.md#팀-제어기-시험-재현-절차)과 [복구 관찰](GATE2_RETEST.md#복구-도구-사용-범위)은 각각 필요한 장비와 시작 조건이 다르다. 아래의 `.vscode/part-a.bash`와 `logs/dev/` 원본 자료는 시험 노트북에만 있다.

**[12월 15일 데크 위치와 외경 측정 재시험](HIL_RETEST.md)**에서 이전에 관측한 4.242 mm 이탈의 원인을 비교했다. 수정 후 실물 Jetson으로 모의 608ZZ 6개를 처리했다. Gazebo 인계 뒤 60초간 트레이 중심 오차는 최대 0.0036 mm, 같은 영상 6장의 평균 외경 절대오차는 0.2025 → 0.0385 mm였다. [비교 그래프와 검사 사진](../../../logs/dev/part-a-drift-1215-z7m4WbEo/report.html)

**[첫 검사 지연, ROS 서비스와 18개 연속 시험](JETSON_SERVICE_LINE.md)**에서 예열 조건과 주문 규격 대조, 재촬영 후 보류, 팔 동작 시간을 확인한다. [18개 부품의 검사 사진과 배치 결과](../../../logs/dev/service14-rw7bALOf/report.html)

**[Jetson 원본 수신과 30분 대조 시험 2회](JETSON_RAW_SOAK.md)**에서 임시 8 MiB 수신 조건과 프로세스별 메모리 정책을 비교했다. 영상 54,000쌍 수신, 검사 3,600건 통과. 기본 수신 상한은 복구했다. [분별 그래프](../../../logs/dev/jetson-30m-6N64nKfp/report.html)

**[12월 14일 파트 A 검증](DAY14_VALIDATION.md)**에서 UT-01, 손목과 집게 퇴피, Jetson 재촬영과 메모리 시험을 확인한다. [사진과 지표 비교](../../../logs/dev/part-a-1214-aPO81cGY/report.html) · 파트 B의 정지 후 지연 응답은 통합 전에 재검증해야 한다.

**[SO-101 동작 시간과 경로 개선](SO101_MOTION.md)**에서 접근·파지·이동·해제 시간, 베어링과 가이드의 접촉, 고정 트레이 하강 중간점, 단계별 정지 시험을 확인한다. [경로별 시간 비교 화면](../../../logs/dev/so101-rkA9TRmo/motion.html) · [실물 Jetson 연동 시험 화면](../../../logs/dev/so101-rkA9TRmo/line/review.html)

**[광학 재촬영과 연속 공정 검증](OPTICAL_LINE.md)**에서 실물 Jetson의 18개 처리 결과와 두 트레이 대기, 지속 흐림 보류, 비상정지 후 지연 응답 문제를 확인한다. [연속 공정 화면](../../../logs/dev/line-kFF8g7OJ/full2/review.html) · [보류 화면](../../../logs/dev/line-kFF8g7OJ/hold2/review.html)

**[초점 저하와 국소 반사 재촬영](OPTICAL_RECAPTURE.md)**에서 한 번의 검사 요청 안에서 새 영상을 확인하는 기준, 실물 Jetson의 별도 60쌍 평가와 USB 응답 67건을 확인한다. [촬영별 진단 화면](../../../logs/dev/recapture-T35VntDy/diagnosis.html)은 이 노트북에서 열린다.

**[병합 후 재시험](VISION_RECHECK.md)**에서 병합본과 개발본의 자동 시험, 실물 Jetson의 새 장면 비교, 반사 보류 후 공급 순서와 정지 시점의 문제를 확인한다. 실물 운전과 전체 물류 통합은 보류한다.

**[파트 A 재검증과 인수 기준](VALIDATION_RUN.md)**에서 원본 30분 수신, 비전 실패 장면, 설치 오차, 4종 반복 피킹과 복구 결과를 확인한다. 얇은 표식 누락과 팀 제어기의 정지 후 응답 문제가 남아 실물 구동은 보류한다.

[이전 재검증과 두봇·TB3 모의 연계](REVALIDATION.md)에서 신규 영상 60장과 초기 수신 손실, 팀 제어기 정지 문제의 재현 절차를 확인한다.

[팀 제어기와 실물 Jetson 연속 시험](UT01.md#팀-제어기와-실물-jetson-연속-시험)에서 Gazebo 공급부터 두 고정판 만재와 다음 공급 대기까지 확인했다. 제어기는 노트북에서 실행했다. 후속 모의 물류 시험은 별도 실행 옵션으로만 동작한다.

**통합을 준비할 때** [파트 A 통합 전 재검증](UT01.md#파트-a-통합-전-재검증)에서 두 지그의 차이, 공동 월드에 좌표만 연결하는 방법, 일반 ROS 클라이언트로 Jetson에 집기를 요청하는 절차와 정지 시 동작을 먼저 확인한다. 최근 진단 파일 위치는 [현장 점검표](FIELD_GUIDE.md#기록의-범위)에 정리했다.

최근 720p 시험에서 측정한 좌표 오차, 트레이 이탈과 재시험, 양쪽 슬롯·NG·정지 결과는 [작업 셀 단위 시험](UT01.md)에 모았다. [혼합 규격 시험](UT01.md#혼합-규격-연속-시험)은 고정된 32 mm 지그를 사용한다. 이동식 지그도 같은 32 mm 간격을 쓰며, 모의 두봇은 가상 파지점으로 이송을 시험한다.

문서에서 `logs/dev/`로 이어지는 링크는 시험한 노트북의 원본 기록이다. 원본 영상, 학습 가중치, 개인 인수인계 문서, Windows에서 복원한 `mes/`와 `pick_lab/`은 이번 시뮬레이터 소스에서 제외했다. 다른 PC에서 원본을 대조하려면 해당 회차의 기록과 같은 해시의 가중치가 필요하다.

**이전 흡착형 지그 인계 시험 두 회차**에서 실물 Jetson과 Gazebo를 연결해 608ZZ 여섯 개 검사·적재와 모의 두봇 인계를 완료했다. 빈 트레이부터 모의 운반차 상차까지 각각 120.830초와 121.074초가 걸렸다. 12번 모두 팔이 퇴피한 뒤 보드에서 안착을 확인하고 집기 성공을 반환했다. 가장 긴 집기 액션은 12.652초였다. 실물 카메라·로봇과 파트 B 제어기 연결은 현장 시험 항목이다. [첫 번째 보드 대조](../../../logs/dev/fix-retest-iST00HNG/audit-new.json) · [두 번째 보드 대조](../../../logs/dev/fix-retest-iST00HNG/audit-repeat.json) · [이전 기준 130.727초 회차의 4배속 영상](../../../logs/dev/hil-retest-OOW2Es6B/video/workcell-preview-4x.mp4)

- [시뮬레이션 시험별 목적·절차·데이터 분석](SIMULATION_TESTS.md)에서 Windows 선행 시험부터 Gazebo·실물 Jetson 연속 공정까지의 흐름도, 회차별 원본과 실패 복구 기록을 확인한다.
- [실물 Jetson을 연결한 공정 재시험](HIL_RETEST.md)에서 보드가 계산한 팔 관절각, 실시간 포켓 확인, NG 분리와 원본 입력 시험을 확인한다.
- [실시간 영상과 USB 양방향 시험](STREAM_AND_CAMERA_TEST.md)에서 상단·벨트 동시 촬영, Jetson 원본 손실, 해상도별 검사와 케이블 부하를 확인한다.
- [규격·표면 검사 실험](VISION_TEST.md)에서 96건 판정, 오판 사진과 해상도 비교 108건을 확인한다.
- [실패 진단과 병목 점검표](FIELD_GUIDE.md)에서 고장 증상별 확인 순서와 교정 방법을 찾는다.
- [로컬 시험 기록 분석](../../../logs/dev/part-a.html)에서 공정별 시간, 원본 영상, 검사 영역, 실패 전후 관절값을 비교한다. 로컬 데이터는 Git에 올라가지 않는다.
- [공통 규칙](../../../AGENTS.md) · [담당 범위](../../../docs/01_WBS_RACI_역할분담.md) · [동결 계약](../../../docs/03_인터페이스_및_로그스키마.md) · [통합 점검표](../../../docs/05_Gate별_통합체크리스트.md) · [좌표와 기능](../../../docs/08_전체_인터페이스_및_기능정의서.md)
- [실험 일지](../../../docs/logs/EXPERIMENT_WORKLOG.md) · [결정 기록](../../../docs/logs/DECISION_LOG.md) · 개인 인수인계 파일 `UBUNTU_HANDOFF.md`는 로컬에서만 확인할 수 있다.

## 1. 복원과 개발 환경

작업 경로는 `~/projects/bearing-part-a-20261212`다. 다운로드 폴더의 `PartA-Ubuntu-20261212.zip`에서 복원한 파일 60개는 오늘 일지 추가 전 인수인계 체크섬과 모두 일치했다. `mes/`, `pick_lab/`, `pick_lab/reference/{bc,ppo}.pt`, 기존 실험 일지 변경 7줄을 보존했다. 기존 경로에서 복원이나 복제를 반복하지 않는다. 일지 추가 후에는 그 파일의 체크섬이 달라지는 것이 정상이다.

복원 당시 `git fetch origin` 직후 `feat/a-init`과 `origin/main`은 모두 `d9db7ef`였다. 당시 양쪽 전용 커밋은 각각 0개였다.

| 대상 | 확인한 구성 | 구분 |
|---|---|---|
| 노트북 | Ubuntu 22.04.5, Python 3.10.12, ROS 2 Humble, ros2cli 0.18.20, colcon-core 0.21.3, Gazebo Classic 11.10.2 | 물리 계산, 카메라, 컨베이어, SO-101, 로컬 시험 클라이언트 |
| 편집기 | VS Code 1.144.0, OpenAI Codex `openai.chatgpt` 26.1209.22210 | 저장소 루트 창 확인. 계정 비밀번호와 로그인 상태는 수집하지 않았다 |
| 노트북 영상 | OpenCV 4.10.0, RTX 4050 Laptop | ROS 가상환경과 모델 학습용 파이썬 분리 |
| Jetson | Orin Nano Super 개발 키트, L4T 36.4.4, 커널 5.15.148-tegra, Python 3.10.12, Humble, CycloneDDS | USB 통신, 검사 서비스 및 합성 가중치 추론 |
| Jetson 영상 | OpenCV 4.8.0, CUDA 12.6, NVIDIA PyTorch 2.5.0a0+872d972e41.nv24.08, torchvision 0.20.1, Ultralytics 8.3.161, NumPy 1.26.4 | GPU에서 실제 실행. 별도 `.venv-vision` 사용 |

### 처음 받은 소스에서 노트북 Mock 한 사이클 실행

파트 A 소스가 포함된 브랜치 또는 인수인계 작업본이 필요하다. 루트에서 `test -f bearing_ws/src/bearing_workcell/package.xml`로 확인한다. 복원 기준 커밋 `d9db7ef`의 해당 디렉터리에는 `.gitkeep`만 있다. 아래 순서는 Ubuntu 22.04, Python 3.10과 Humble 패키지 저장소를 기준으로 한다. Mock에 필요한 입력은 소스의 설정과 기하 모델이다.

1. 새 노트북에서 필요한 기본 패키지를 준비한다. 이 노트북의 복원된 환경을 계속 쓸 때는 다음 절의 명령을 쓴다.

```bash
sudo apt update
sudo apt install build-essential cmake python3-colcon-common-extensions python3-pip \
  python3-venv python3-pytest ros-humble-ament-cmake-pytest \
  python3-opencv ros-humble-desktop ros-humble-gazebo-msgs \
  ros-humble-rosidl-default-generators ros-humble-rmw-cyclonedds-cpp
```

2. 새로 받은 저장소 루트에서 Mock이 쓰는 Python 패키지를 팀 버전 범위 안에서 설치하고 ROS 패키지 세 개(`bearing_interfaces`, `bearing_workcell_interfaces`, `bearing_workcell`)를 빌드한다. 가상환경에서 시스템 ROS 모듈과 배포판의 pip를 함께 읽는다.

```bash
cd "$(git rev-parse --show-toplevel)"
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m venv --without-pip --system-site-packages .venv
source .venv/bin/activate
python -m pip install -c requirements.txt numpy pyyaml pymodbus opencv-contrib-python
cd bearing_ws
colcon build --packages-up-to bearing_workcell --cmake-args \
  -DAMENT_CMAKE_SYMLINK_INSTALL=OFF -DPython3_EXECUTABLE="$VIRTUAL_ENV/bin/python3"
source install/local_setup.bash
ros2 interface show bearing_interfaces/srv/InspectPart
ros2 interface show bearing_interfaces/action/PickPlace
ros2 interface show bearing_workcell_interfaces/srv/VerifyPlace
cd ..
```

공동 인터페이스는 `InspectPart`와 `PickPlace`다. [VerifyPlace](../bearing_workcell_interfaces/srv/VerifyPlace.srv)는 SO-101이 물러난 뒤 파트 A가 트레이 안착을 확인하는 내부 서비스 `/workcell/verify_place`에 쓴다. 위 명령은 설치된 타입을 조회한다.

3. **각 터미널에서** 저장소 루트로 이동하고 다음 환경을 불러온다. 두 터미널이 같은 ROS 도메인과 가상환경을 사용해야 한다.

```bash
cd "$(git rev-parse --show-toplevel)"
export PYTHONNOUSERSITE=1 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
source /opt/ros/humble/setup.bash
source bearing_ws/install/local_setup.bash
source .venv/bin/activate
export ROS_DOMAIN_ID=$(python -c 'import yaml; print(yaml.safe_load(open("bearing_ws/src/bearing_interfaces/config/config.yaml"))["network"]["ros_domain_id"])')
```

4. 첫 터미널에서 `ros2 launch bearing_workcell bench.launch.py mode:=mock gui:=false hil:=true`를 실행한다. `mock Modbus localhost:5020`이 뜨면 두 번째 터미널에서 `ros2 run bearing_workcell check_cell --cycles 1`을 실행한다. 여기서 `hil:=true`는 Mock 카메라가 JPEG를 발행하는 설정이다. 공급 상태 `0→1→3→0`, BGR 크기와 CameraInfo, 마지막 줄의 `PASS | SO-101 approach and return, six joints confirmed`를 확인하고 첫 터미널에서 `Ctrl+C`로 종료한다. 이 시험의 범위는 로컬 통신, 카메라 수신, 가상 여섯 관절의 접근과 복귀다.

원본 수신은 `hil:=false`와 `check_cell --raw`로 시험한다. 클린 환경에서 1280 × 720 원본은 첫 프레임 대기 중 1초 제한을 한 번 넘겼다. 별도의 6초 루프백 관측에서 원본은 CameraInfo 90건 중 영상 70건과 짝지어졌고 첫 쌍에 995.8 ms가 걸렸다. 커널의 UDP 수신 버퍼 오류는 1,100건이었다. 같은 조건의 640 × 360 JPEG는 90쌍, 첫 쌍 21.4 ms, 버퍼 오류 0건이었다. 이 수치는 노트북 내부 Mock 구독 결과다. [원본 타임아웃](../../../logs/dev/fix-retest-iST00HNG/clean/raw-camera-timeout.log) · [원본 수신 계측](../../../logs/dev/fix-retest-iST00HNG/clean/raw-transport.json) · [JPEG 대조](../../../logs/dev/fix-retest-iST00HNG/clean/jpeg-transport.json)

루프백을 격리해 720p 원본을 15 Hz로 6초씩 다시 보냈다. 시험 프로세스에서만 CycloneDDS의 UDP 최대 페이로드 `MaxMessageSize`를 기본 14,720바이트에서 62,000바이트로 높이자 수신된 영상·CameraInfo 쌍이 66쌍에서 29쌍으로 줄었다. 각 회차에서 수신한 CameraInfo는 88건과 89건이었다. 이 결과에 따라 기본값을 유지했다. [기본값 재시험](../../../logs/dev/fix-retest-iST00HNG/clean/udp-size/default/raw-transport.json) · [62,000바이트 재시험](../../../logs/dev/fix-retest-iST00HNG/clean/udp-size/max62000/raw-transport.json)

### Gazebo Classic 11 독립 시험 준비

위의 Mock 환경에 더해 아래 패키지를 확인한다. 이 노트북에서는 CycloneDDS와 압축 영상 플러그인을 프로젝트 전용 `.vscode/ros-runtime`에서 읽는다. 이 경로가 빠지면 빌드가 끝나도 `librmw_cyclonedds_cpp.so`를 찾지 못한다. 복원한 노트북에서는 `source .vscode/part-a.bash`를 사용한다. 새 노트북에서 설치할 때는 위의 기본 패키지와 아래 패키지를 준비한다. 이미 준비돼 있으면 설치를 건너뛰고 ROS 환경을 읽은 터미널에서 두 번째 블록으로 경로를 확인한다.

```bash
sudo apt install gazebo ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-controller-manager ros-humble-joint-state-broadcaster \
  ros-humble-joint-trajectory-controller ros-humble-robot-state-publisher \
  ros-humble-compressed-image-transport ros-humble-gazebo-model-attachment-plugin \
  ros-humble-gazebo-model-attachment-plugin-msgs
```

```bash
source /usr/share/gazebo/setup.sh
gazebo --version
for pkg in rmw_cyclonedds_cpp gazebo_ros gazebo_plugins gazebo_ros2_control controller_manager \
  joint_state_broadcaster joint_trajectory_controller robot_state_publisher \
  compressed_image_transport gazebo_model_attachment_plugin gazebo_model_attachment_plugin_msgs
do
  ros2 pkg prefix "$pkg" || break
done
```

여기까지는 파트 A 독립 시험에 필요한 패키지다. [팀 제어기 시험](UT01.md#팀-제어기-시험-재현-절차)에서는 `bearing_description`과 `bearing_logistics`를 포함한 다섯 패키지를 빌드하기 전에 `nav2_msgs`도 확인한다. 팀 제어기가 시작할 때 읽는 액션 메시지이며, 노트북에서 Nav2 주행 서버를 실행할 필요는 없다.

로컬 임시 결합 플러그인은 파트 A 독립 시험에만 쓴다. 팀 통합 전에는 공동 모델과 서비스 어댑터를 별도로 확인한다.

전체 회귀 시험은 위 플러그인과 메시지를 준비하고 가상환경을 활성화한 뒤 실행한다. 시험 수는 `colcon test-result --all`에서 `workcell_pytest.xunit.xml` 항목으로 확인한다. 총계에는 pytest를 호출하는 CTest 한 건도 들어간다. 기존 빌드가 시스템 Python을 사용했다면 아래처럼 경로를 다시 지정한다.

### 복원한 노트북의 새 터미널 준비

```bash
cd ~/projects/bearing-part-a-20261212
source .vscode/part-a.bash
git status --short --branch
nvidia-smi
```

프로젝트 터미널 설정은 이 노트북에만 있다. 다른 노트북에서 Git 복제만으로 `.vscode/ros-runtime`, `.venv`, 학습 가중치가 생기지 않는다. Codex 확장에서 로그인을 요청하면 본인이 VS Code의 ChatGPT 로그인 버튼을 사용한다.

**그래픽 드라이버** · 실행 중인 커널 모듈은 580.178.04, 디스크 모듈은 580.196.07이었다. [프로젝트 로더](tools/gpu.bash)가 이 불일치 상태에서 노트북용 라이브러리를 맞춘다. 프로젝트 환경에서 `nvidia-smi`와 학습을 확인했다. 운영체제 업그레이드나 재부팅은 하지 않았다. 다음 정상 재부팅 후 `cat /sys/module/nvidia/version`, `modinfo -F version nvidia`, `nvidia-smi`로 다시 비교한다. Jetson의 드라이버와는 별개다.

### 복원한 노트북에서 다시 빌드하고 점검할 때

```bash
cd ~/projects/bearing-part-a-20261212
source .vscode/part-a.bash
cd bearing_ws
colcon build --packages-select bearing_interfaces bearing_workcell_interfaces --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
source install/local_setup.bash
colcon build --symlink-install --packages-select bearing_workcell \
  --cmake-args -DPython3_EXECUTABLE="$VIRTUAL_ENV/bin/python3"
colcon test --packages-select bearing_workcell --return-code-on-test-failure
colcon test-result --all
cd ..
source .vscode/part-a.bash
ros2 interface show bearing_interfaces/srv/InspectPart
ros2 interface show bearing_interfaces/action/PickPlace
ros2 interface show bearing_workcell_interfaces/srv/VerifyPlace
python -m pytest -q -p no:cacheprovider bearing_ws/src/bearing_workcell/test
python -m bearing_workcell.survey
```

## 2. 데이터 흐름과 책임

```mermaid
flowchart TD
    A[노트북 시험 클라이언트] -->|Modbus 5020 요청| B[컨베이어 1회 공급]
    B -->|DONE 확인 후 해제| C[정지 상태에서 촬영]
    C --> D[색상 720p PNG 또는 축소 JPEG와 CameraInfo]
    D -->|USB 전용 CycloneDDS| E[Jetson OpenCV 마커·포화·외경·중심]
    E --> F[Jetson GPU 합성 표식 검사]
    F -->|InspectPart 응답| G{608ZZ 양품이며 오류 없음}
    G -->|아니요| H[정지하고 검사 근거 보관]
    G -->|예| I[지정된 포켓으로 SO-101 이동]
    I --> J[파지·이동·해제·팔 회피]
    J --> K[영상 및 모델 위치 재검증]
    K -->|오차 초과| H
    K -->|남은 포켓| A
    K -->|6개 재확인| L[가상 파지점에 고정 조인트 연결]
    L -. 공동 통합 시 대체 .-> M[파트 B의 두봇과 운반 로봇]
```

노트북에서 가상 카메라를 만든다. `hil`은 시간과 프레임이 짝지어진 JPEG와 CameraInfo만 USB에 전달한다. Jetson이 `/cell/inspect`에 응답한다. OpenCV로 마커, 난반사, 외경과 중심을 확인하고, GPU 모델은 중심을 맞춘 검사 영역의 합성 표식을 구분한다. ROS 서비스의 `pick_z_m`는 작업대 기준 베어링 윗면이다. 집기 중심으로 바꿀 때 두께 절반을 한 번만 뺀다.

기본 옵션에서는 SO-101 운동과 적재 확인을 노트북에서 실행한다. 보드 액션 시험 옵션은 실물 Jetson에서 ROS 액션, 관절 계획과 적재 영상 확인을 수행하고 노트북이 Gazebo의 관절 명령·피드백을 처리한다. 실물 설계에서 Jetson은 파트 A의 검사와 SO-101 제어 노드를 맡는다. 두봇, 도킹, 슬롯 배정, 만재 카운트와 공식 기록은 파트 B다. 모의 시험이 이 역할을 대신 배포하지 않는다.

## 3. 실행 순서

각 노트북 터미널에서 저장소 루트로 이동한다. 새로 복제한 환경은 [Mock 3단계](#처음-받은-소스에서-노트북-mock-한-사이클-실행)와 [Gazebo 준비](#gazebo-classic-11-독립-시험-준비)를 따르고, 기존 시험 노트북은 `source .vscode/part-a.bash`를 실행한다. 시험을 바꿀 때는 이전 공정과 서버를 `Ctrl+C`로 종료하고 새 월드를 연다. `gui:=false`로 Gazebo 창을 생략할 수 있다.

| 확인할 범위 | 실행할 공정 | 검사와 피킹 담당 |
|---|---|---|
| 노트북의 가상 팔과 트레이 | 아래 첫 단계의 `trial` | 노트북에서 위치만 읽고 로컬 액션 실행 |
| Jetson 검사와 노트북 피킹 | 아래 두 번째 단계의 `trial` | 보드에서 검사하고 노트북에서 액션 실행 |
| 팀 제어기의 두 슬롯 적재 | [고정 지그 시험](UT01.md#팀-제어기-시험-재현-절차)의 `verify_team_hil.py` | 보드에서 검사와 피킹 액션 실행. 도구가 팀 제어기를 한 번만 기동 |
| 두봇·TB3의 자동 이송과 복귀 | 공동 월드와 파트 B 제어기 | [통합 조건](#6-파트-b-통합-전-합의할-사항)에 따라 별도 검증 |

한 회차에는 표에서 고른 공정 하나만 실행한다. 고정 지그 시험의 `--mock-logistics`는 적재 후 별도 모의 이송을 확인하는 옵션이다. 공동 월드에서 팀 제어기를 직접 실행할 때는 `trial`, `verify_team_hil.py`, 시험용 `route_action`을 함께 띄우지 않는다.

### 첫 단계 · 노트북에서만 확인

첫 터미널에서 빈 트레이로 시작한다.

```bash
ros2 launch bearing_workcell bench.launch.py gui:=true tray:=team trial_picks:=6
```

두 번째 터미널에서 로컬 OpenCV로 위치를 읽어 모의 양품의 액션 계약과 운동을 확인한다. 불량 판정은 생략한다.

```bash
python -m bearing_workcell.trial --picks 6 --local-geometry-only --action
```

두봇의 모의 이송까지 확인하려면 위 파이썬 명령 끝에 `--dobot-hil`을 추가한다. 이 옵션 없이 쓰는 짧은 인수 시험은 수평 65 mm 이동만 확인한다.

`trial_picks:=1`과 `--picks 1`을 짝지으면 5개가 이미 담긴 빠른 시험이다. 기본값 `trial_picks:=0`은 인수 도구가 없는 일반 벤치다. 일반 벤치만 구동한 상태에서는 별도 터미널에서 `ros2 run bearing_workcell check_cell --save`로 공급과 센서, 접근 및 복귀를 확인할 수 있다. `mode:=mock`은 물리 계산 없는 어댑터 시험이다.

### 두 번째 단계 · Jetson 검사까지 포함

아래 절차는 USB 연결과 보드 환경이 준비된 경우에 사용한다. [보드 준비 사항](HIL_RETEST.md#같은-시험을-실행하는-순서)과 [가중치](#7-가중치와-재현)를 먼저 확인한다. 보드의 `~/part-a-20261212/models/`에는 `sim-mark-v1.pt`와 해당 파일의 검증값이 담긴 `SHA256SUMS`가 있어야 한다. 이 파일들과 보드의 `jetson.bash`는 Git 복제만으로 생기지 않는다.

1. 노트북의 첫 터미널에서 위 빈 트레이 월드를 새로 연다.
2. Jetson 접속 터미널에서 아래 명령을 차례로 실행한다. 로그인 비밀번호는 SSH가 요청할 때 본인이 입력한다.

```bash
ssh ssafy@192.168.55.1
cd ~/part-a-20261212
source jetson.bash
python -m bearing_workcell.jetson --serve-sim --record
```

3. 노트북의 두 번째 터미널에서 영상 전달을 시작한다.

```bash
python -m bearing_workcell.hil
```

4. `/cell/inspect ready`와 영상 송신 시작을 확인하고 노트북의 세 번째 터미널에서 한 번만 실행한다.

```bash
python -m bearing_workcell.trial --picks 6 --action
```

5. 로그의 `PASS`와 이송량, 생성된 `report.html`을 확인한다. 위 옵션에서는 실물 Jetson이 검사를 하고 노트북이 픽 액션을 실행한다. **수정 후 120.830초 HIL 회차**에서는 보드 액션과 두봇 모형을 함께 켰다. 첫 명령은 그 회차의 Gazebo 기록을 Jetson에 따로 저장된 영상·검사·액션 결과와 대조한다. 둘째 명령은 노트북이 액션을 실행한 **99.900초 선행 회차**의 Gazebo 기록을 검사한다. 두 경로 모두 회차별 로컬 증빙이 필요하다. [보드 액션 실행 절차](HIL_RETEST.md) · [120.830초 대조 결과](../../../logs/dev/fix-retest-iST00HNG/audit-new.json) · [이전 기준 130.727초 대조 결과](../../../logs/dev/hil-retest-OOW2Es6B/audit-final.json) · [99.900초 선행 대조 결과](../../../logs/dev/trial-20261212T080611762070Z/audit.json)

```bash
python bearing_ws/src/bearing_workcell/tools/audit_jetson_trial.py \
  logs/dev/trial-20261212T094210288767Z logs/dev/fix-retest-iST00HNG/board/logs/dev
python bearing_ws/src/bearing_workcell/tools/audit_trial.py logs/dev/trial-20261212T080611762070Z
```

6. 시험이 끝나면 영상 전달, Gazebo, Jetson 서비스 순서로 종료한다. `exit`로 SSH를 닫는다. 세션 종료 시 이번 시험용 SSH 연결을 닫는다.

환경은 USB 전용 주소 `192.168.55.100 ↔ 192.168.55.1`과 도메인 42를 사용한다. 기본 Gazebo는 루프백 전용이다. 노트북에서 카메라와 관절을 전체 무선망에 공개하지 않는다. `--serve-sim`은 모의 송신기만 받는다. 물리 카메라가 연결되더라도 실물 모드로 바뀌지 않는다.

## 4. 실제 검증 결과

| 회차 | 관측한 결과 | 해석 |
|---|---|---|
| 복원 및 빌드 | 체크섬 60개 일치, 두 패키지 빌드, 양쪽 장치에서 두 인터페이스 필드 확인 | 사용자 작업 보존 |
| 새 소스에서 노트북 Mock | 기존 IDE 설정·설치 폴더 없이 두 패키지 빌드, 두 인터페이스 출력. JPEG 640 × 360과 CameraInfo 수신, 공급 2.437초, SO-101 여섯 관절 접근·복귀 | 격리된 루프백에서 실행. 완료 신호가 남은 실제 Modbus TCP 재접속에서 해제 쓰기 1회, 5초간 IDLE과 중복 공급 요청 0회를 확인했다. [빌드](../../../logs/dev/fix-retest-iST00HNG/clean/build.log) · [Mock](../../../logs/dev/fix-retest-iST00HNG/clean/mock-probe.log) · [재접속](../../../logs/dev/fix-retest-iST00HNG/clean/resumed-done.log) |
| 모의 공급 | 606ZZ, 607ZZ, 608ZZ 각각 4회, 모의 장치 2회 | 영상 수신과 접근·복귀까지. 606ZZ와 607ZZ의 적재는 미시험 |
| 센서 전송 | 재생 영상 45쌍, 약 15.24 Hz | 두 장치의 벽시계 차이는 별도로 취급 |
| GPU 검사 포함 6개 | 96.097초, 적재 직후 영상 최대 0.65 mm, 인수 직전 최대 0.53 mm | 6개 모두 모의 양품. 이 회차는 액션 래퍼 추가 전 |
| **선행 시험 · Jetson 검사 + 로컬 ROS 액션** | **99.900초**. 여섯 건 모두 양품 응답, 액션 성공, 네 단계 피드백, 인수 직전 영상 최대 오차 0.605 mm | [통합 기록](../../../logs/dev/trial-20261212T080611762070Z/telemetry.jsonl)과 [자동 대조](../../../logs/dev/trial-20261212T080611762070Z/audit.json) 확인. 실제 두봇은 제외 |
| 모의 인수 | 수평 −65.00 mm, 수직 +54.99 mm | 인수 전 여섯 칸을 다시 검사했다. 이송 중에는 고정 조인트를 사용했다 |
| 액션 경로 2회 | 94.863초와 95.181초, 12건 전부 성공, 가장 긴 액션 12.465초 | Jetson 없는 노트북 기하 시험. 전체 경로의 내구성 증거로 확대하지 않는다 |
| 검사 반복 | 같은 장면 30회, 왕복 중앙값 133.44 ms, 95백분위 326.68 ms, 최대 457.39 ms | 서비스 탐색 제외. 서로 다른 제품 30개를 분류한 시험이 아니다 |
| 실패 주입 | 합성 표식 NG, 포화 98.0% `VIS_GLARE_FAIL`, 마커 가림 `CAL_MARKER_MISS`, 송신기 중단 `COM_TIMEOUT` | 저장한 영상 10건의 기하와 GPU 판정 재현. 미수신 1건은 오류 기록만 확인 |
| 자동 점검 | 파이썬 테스트 29개 통과 | 공급 반복 100회, 비상 정지 상태, 역기구학, 계약 입력, 영상 이상, 모델·트레이 검사 포함 |

위 독립 시험은 `logs/dev/`만 사용했고 중앙 로그를 쓰지 않았다. 후속 팀 제어기 시험은 같은 개발 경로에 파트 B 제어기가 `runs.csv`와 `events.jsonl`을 단독 작성했다. 정식 UT-01과 통합 게이트의 승인 여부는 별도로 판단한다.

## 5. 실물 사양과 모의 모델의 차이

| 항목 | 근거와 반영값 | 실물에서 확인할 항목 |
|---|---|---|
| SO-101 팔로워 | [공식 모델](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101)과 URDF 해시 일치. STL 13개, 팔 관절 5개와 그리퍼 1개, 새 영점 규약 | 팔로워 종류, 개별 영점, 감속기 유격, 손끝 중심과 변형. 충돌은 단순 도형이고 중력 보상과 임시 결합을 사용 |
| 모터 | [LeRobot 팔로워 기준](https://huggingface.co/docs/lerobot/en/so101) STS3215 1/345 6개. [C001 제조사 표](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf#page=3) 7.4 V에서 무부하 60도당 0.192초를 가정. URDF 10 rad/s보다 낮은 약 5.45 rad/s에 팀 속도 비율 적용 | 7.4 V형인지 실물 라벨 확인. 다른 모델의 전압·속도로 간주하지 않는다. 실제 부하 속도와 가속도는 별도 계측 |
| 두봇 매지션 | [제조사 사양](https://www.dobot-robots.com/products/education/magician.html) 4축, 반경 320 mm, 가반하중 500 g, 반복정밀도 ±0.2 mm, 컵 지름 20 mm. 축별 각도·속도는 [참조 설정](config/hardware.yaml)에 기록 | 파트 A는 컵 지름, 수평 도달, 첫 축 기준각과 하중만 선별한다. 파트 B의 4축 운동, 진공, 호스, 실제 가반하중, 충돌은 별도 검증 |
| D435i | [제조사 자료](https://www.realsenseai.com/products/depth-camera-d435i/)와 팀의 RGB 시야각 약 69도 × 42도. 작업대 기준 위치 90, 135, 540 mm. 바닥 기준 720 mm | 광학 중심, 기울기, 실제 CameraInfo와 왜곡, 조명. 현재는 RGB 모의 영상이며 깊이·관성·실제 노출과 롤링 셔터 미구현 |
| V3 컨베이어 | [배출구를 뺀 모의 형상](config/bench.yaml) 추정치. 본체 284 × 148 mm, 모터 포함 폭 186 mm, 벨트 260 × 100 mm, 상판 기준 벨트 윗면 55 mm·프레임 상단 62 mm | 평탄부 226 mm에서 양 끝 24 mm씩을 뺀 모의 이송량은 178 mm다. 실물은 보정한 `measured.yaml`과 실측한 `belt.json`으로 대조한다. |
| 개방형 트레이 | 125 × 90 mm, 바닥 2.4 mm, 벽 높이 5.9 mm, 합계 8.3 mm. 내경 23 mm, 간격 32 × 32 mm, 집게 개방부 14 mm | 팀 본체 높이 18 mm와 손잡이를 재현하지 않은 적재용 시제품이다. 608ZZ의 한쪽 여유는 0.55 mm로 모의 시험 허용값 3 mm보다 작다 |

트레이와 608ZZ 6개의 추정 합계는 129.4 g이다. 실제 출력물, 도구, 부착물은 저울로 따로 확인한다. 두봇 베이스 방향을 0도로 가정할 때 양 슬롯 반경은 각각 207.2 mm, 운반대는 246.8 mm다. 수평 범위가 맞더라도 높이·손목 자세와 접근 경로는 별도다.

### 12월 15일 베어링 실측과 출력 기준

임나경이 제공한 외경과 두께를 [파트 A 설정](config/bench.yaml)에 반영했다. 단위는 아래 표에서 mm, 코드에서 m다. 내경·질량은 이전 가정값을 유지한다. 모의 더미는 실측 전까지 608ZZ의 형상을 빌려 쓴다.

| 규격 | 외경 | 두께 | OpenCV 외경 분류 | 한쪽 여유 | 포켓 위 노출 |
|---|---:|---:|---|---:|---:|
| 608ZZ | 21.9 | 6.9 | 20.4 초과 | 0.55 | 1.0 |
| 607ZZ | 18.9 | 5.9 | 17.9 이상 20.4 이하 | 2.05 | 0 |
| 606ZZ | 17.0 | 5.9 | 17.9 미만 | 3.00 | 0 |

[검사 함수](bearing_workcell/inspection.py)는 링 외경을 반올림 전에 분류한다. 최소·최대 실측 외경 바깥에만 기존 0.95 mm 허용 범위를 둔다. 규격 사이에 탈락 구간은 없다. 형상·난반사 보류 조건과 공용 설정의 7 mm 기본값을 유지한다. 최초 탐색에는 608ZZ 두께를 쓰고, 규격이 결정되면 해당 두께로 중심점과 상면 Z를 구한다.

보정된 1280 × 720 영상에서는 밝기 변화로 픽셀 사이의 경계를 찾고 원통 옆면이 보이는 길이와 외경을 따로 추정한다. 저해상도, 보정 자료 부족, 불안정한 윤곽에서는 기존 타원 방식으로 돌아간다. 진단 기록의 `diameter_method`는 선택한 방식, `ellipse_od_mm`는 기존 타원 추정값, `measured_od_mm`는 최종 측정값이다. `glare_roi_diameter_mm`는 반사율 계산용 기준 지름이다. 실물 카메라에서는 실측 외경과의 편차를 먼저 확인한다.

포켓 바닥 위 5.9 mm까지 벽이 올라오며, 상단 1 mm는 모따기로 내경이 23에서 25 mm까지 넓어진다. 606ZZ와 607ZZ는 벽과 높이가 같고 좌우 유격이 크다. 중앙 두 칸의 중심은 트레이 중앙에서 16 mm 떨어져 있다. 지름 28 mm 고정 흡착판을 달면 608ZZ의 수직 투입 경로와 8.95 mm 겹치므로 흡착판은 제외했다.

먼저 [2구 시험편](../../../logs/dev/print/Team-open-fit-test-38x90x8.3-P32-D23-H5.9.3mf)으로 안착·상면 노출·집게 통로를 검수한 뒤 [6구 개방형 트레이](../../../logs/dev/print/Team-open-608ZZ-125x90x8.3-P32-D23-H5.9.3mf)를 출력한다. 저장소 루트에서 개발 환경을 불러오고 `python -m bearing_workcell.tray`를 실행하면 mm 단위 STL과 3MF를 다시 만든다. 기존 `Dobot-*` 파일은 이전 간격이다. 인쇄 명령은 포함하지 않는다.

## 6. 파트 B 통합 전 합의할 사항

팀 문서 06의 작업대 마커 좌표와 파트 B 제어기 `f2df97d`의 좌표를 대조했다. 마커 기준 XY에서 두봇 베이스 XY (−150, 165)를 뺀다. 아래 Z는 바닥 기준이며, 두봇 실기에서 쓸 좌표는 현장에서 별도 보정한다. 단위는 mm다.

| 위치 | 마커 기준 지지면 XYZ | 팀 제어기 파지 XYZ | 접근·후퇴 Z |
|---|---|---|---|
| SLOT_A | 45, 95, 0 | 195, −70, 210 | 250 |
| SLOT_B | 45, 235, 0 | 195, 70, 210 | 250 |
| TB3 데크 | −180, 410, 20 | −30, 245, 230 | 270 |

- **적재 기준** · 슬롯 원점에 포켓 0~2는 (−32, −16), (0, −16), (32, −16)을 더한다. 3~5는 같은 X에 Y만 +16을 쓴다. 608ZZ가 앉은 중심은 지지면 위 5.85 mm다. 두봇의 가상 파지점은 지지면 위 30 mm다.
- **모의 인계** · `tray:=team`이 기본이다. `tray:=reference`는 고정 지그용 단순 형상이고 이전 실행 옵션 `tray:=suction`도 현재 개방형 형상을 쓴다. 두봇의 `pad` 링크에는 시각·충돌 형상이 없다. `virtual_grip=true`인 기록은 고정 조인트로 시험한 결과다. 이 출력물로 중앙 흡착이나 손잡이 파지를 시도할 수 없다.
- **과거 기록** · 이전 36 × 58 mm, 작업대 198 mm와 데크 218 mm의 기록은 회차별 `bench.yaml`로 대조한다. [12월 15일 시험 보고서](../../../logs/dev/part-a-team-tray-1215-FczYXIWk/team-report.html)는 변경 후 노트북 모의 시험이며 실물 Jetson과 불량 판정은 포함하지 않는다.
- **인터페이스** · 팀은 `/sim/attach_link`와 `/sim/detach_link`를 정의한다. 여기서는 설치된 `/gazebo/attach`와 `/gazebo/detach`를 쓴다. 통합 시 `Trial.fixture_joint`를 지정 플러그인 어댑터로 교체한다. 세계 전체를 일시 정지하는 현재 방식은 독립 시험 전용이다.
- **상태 소유권** · 별도 제어기가 `target_slot`과 `pocket_idx`를 정한다. 이동식 개방형 트레이의 `PickServer`는 608ZZ, OK, SLOT_A, 0~5, DETERMINISTIC만 받는다. 고정 지그의 [혼합 시험](UT01.md)은 두 슬롯과 불량 구역 이동을 별도로 검증한다. 독립 시험의 Jetson 액션은 시험기가 미리 등록한 목표와 UUID를 확인한다. 팀 마스터와 직접 연결하려면 별도의 통합 검증이 필요하다.
- **인수** · 실제 통합에는 파트 B의 슬롯 잠금, 팔 회피, 재확인, 도킹 완료가 필요하다. `/cell/handover_tray`와 `LOAD_TO_AMR`, `RETURN_TO_SLOT`은 파트 B에서 실행한다. A의 시험 클라이언트와 시험용 컵을 함께 띄우지 않는다. `trial_picks:=0`은 독립 도구를 끄는 설정이고 공동 월드 통합은 별도다.
- **공동 파일** · `bearing_interfaces`, `bearing_description`, `bearing_logistics`, `mes_app`은 수정하지 않았다. 팀 합의 전 공용 값을 바꾸지 않는다.

### 99.900초 선행 회차의 요청과 결과

| 포켓 | 공급 ms | Jetson ms | 액션 ms | 적재 직후 영상 mm | 인수 직전 영상 mm |
|---:|---:|---:|---:|---:|---:|
| 0 | 2715 | 467 | 11872 | 0.398 | 0.487 |
| 1 | 2608 | 168 | 11636 | 0.558 | 0.526 |
| 2 | 2594 | 176 | 11357 | 0.456 | 0.386 |
| 3 | 2658 | 169 | 12458 | 0.646 | 0.605 |
| 4 | 2659 | 141 | 12731 | 0.138 | 0.186 |
| 5 | 2649 | 155 | 12247 | 0.533 | 0.495 |

합계 99.900초에서 공급 15.883초, 검사 서버 내부 1.276초, 액션 72.301초, 그 외 10.440초다. 나머지에는 요청 프로세스, 통신, 초기화와 최종 인수 등이 포함된다. 액션 내부의 팔 동작 72.008초는 액션 합계에 이미 들어 있다. 최대 액션 12.731초는 15초 제한까지 2.269초가 남았다. 모든 배치는 독립 모의 시험이다.

## 7. 가중치와 재현

`bc.pt`와 `ppo.pt`는 피킹 실험용이다. `logs/dev/models/yolo11n-coco.pt`는 [기본 모델](https://github.com/ultralytics/assets/releases/tag/v8.3.0)이고 `sim-mark-v1.pt`는 [학습 코드](tools/train_sim.py)로 합성 학습 240장과 검증 60장, 18회 학습한 모의 링·표식 구분용이다. 두 파일은 Jetson의 `~/part-a-20261212/models`에도 있고 SHA-256 일치를 확인했다. 가중치와 데이터는 커밋하지 않는다.

실물 결함 가중치는 미확보다. [공개 후보 데이터](https://github.com/JackMa-coder/bearingdefectDataset)는 사용 조건, 결함 정의, 촬영 방향과 대상 규격을 대조한 뒤 채택 여부를 정한다. 현장 표본을 제품과 촬영일별로 분리하고 실제 불량 누락률, 정상 오분류율과 보류율을 측정한 후 실물 사용을 결정한다. 임의의 외부 모델 파일을 자동으로 읽지 않는다.

Jetson의 파이썬 의존성 기록은 설치 당시 버전 목록이다. 보드에 보관한 NVIDIA 전용 휠과 직접 빌드한 torchvision을 사용했다. 최종 HIL에서 보드가 실행하는 기능은 `/cell/inspect` 영상 검사, `/cell/pick_place` 액션, SO-101 관절 계획과 포켓 안착 영상 확인이다. 노트북은 센서 영상을 만들고 Gazebo에서 관절 운동과 두봇 인계를 모의한다. [Jetson 의존성](tools/jetson/requirements.txt) · [NVIDIA 설치 안내](https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform/index.html) · [노트북·Jetson 실행 순서](HIL_RETEST.md)
