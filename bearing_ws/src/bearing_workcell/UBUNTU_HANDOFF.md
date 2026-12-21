# 임나경 · Ubuntu 22.04 파트 A 인수인계

## 2026-12-22 · SO-101 단독 적재 이어가기

먼저 [A1~B6 실험 안내](so101_field/README.md)와 [시작 장애 및 현장 잔여 항목](so101_field/CHECK_FIRST.md)을 확인한다. 원격 브랜치는 `feat/a-v3-field-validation`이다. 기존 작업 폴더에서 변경 사항을 보존하고 현재 브랜치가 맞는지 확인한 후, 저장소 루트에서 다음 순서로 모의 시험을 진행한다.

```bash
git status -sb
git pull --ff-only origin feat/a-v3-field-validation
cd bearing_ws/src/bearing_workcell/so101_field
bash selftest.sh
python3 demo.py
python3 so101.py review
```

장치가 연결된 노트북에서는 별도 LeRobot 환경에서 `python3 jetson.py`로 남아 있는 설정을 찾고 `bash diagnose.sh cell`로 상태를 확인한다. `python3 start.py cell`은 모터 목표를 보내지 않는다. 자동 실행은 실물 검증까지 보류한다. 기존 현장 양식과 별개인 실험용 폴더이며 실측을 마친 cell 폴더는 배포되지 않는다. **팀 배포의 permit.json 검사와 중앙 제어는 변경하지 않았다.**

## 2026-12-21 현장 시험 인계

집에서 팀 저장소의 `feat/a-v3-field-validation`을 받아 이 절과 [공통 실험 기록](../../../docs/logs/EXPERIMENT_WORKLOG.md)의 12월 21일 항목을 확인한다. 아래 Git 명령은 로컬에 같은 브랜치가 있는 경우 원격 변경을 빠른 전진 방식으로 받는다. 새 복제본에서는 `git switch --track origin/feat/a-v3-field-validation`으로 브랜치를 만든다.

```bash
git fetch origin
git switch feat/a-v3-field-validation
git pull --ff-only origin feat/a-v3-field-validation
```

| 추적 번호 | 막힌 지점과 마지막 확인 | 다음 확인 |
| --- | --- | --- |
| `20261221-ARM02` · 팀 배포 구동 허가 | Jetson GPIO 196라인의 메타데이터와 배포 설정을 대조했지만 물리 정지 버튼에 연결된 입력을 식별하지 못했다. 팀 배포의 `field_host.py`는 `permit.json`의 장치·라인·활성 레벨을 검사한다. 단독 LeRobot은 시리얼 제어를 사용한다. | 팀 배포의 상태선 종단 사진 또는 배선도로 입력을 확인하고 구동 전에 입력 수신과 정지 동작을 검증한다. [SO-101 현장 절차](FIELD_ARM.md) |
| `20261221-ARM02` · 608ZZ → A1 | LeRobot 재보정 후 저장값과 모터 판독 24/24 일치. 손목 굽힘 상한은 3117→2835틱으로 바뀌었다. 현재 집기 위치에서 수직 집기와 10 mm 상공은 두 영점 가정 모두 상한 초과, 40 mm 상공은 모델 해를 구하지 못했다. 실물 자동 집기·적재 0회. | 6축 영점·방향과 집게 중심을 실측하고 새 관절 범위에서 시작·집기·놓기·후퇴 경로를 검증한다. [현장 경로 검사](FIELD_ROUTES.md) |
| `20261221-TRAY01` · 탑뷰·깊이·티칭 | 수동으로 A1~B6 정지 표본을 확보했지만 구 기구학 모델의 제외점 차이는 1.65~15.60 mm였다. 깊이 11쌍에서 608ZZ 돌출 높이 중앙값 6.71 mm. 두 카메라의 외부 보정과 시각 동기화는 미검증이다. | 탑뷰의 ID 0 마커 실제 치수·높이와 집게 중심을 확인하고 새 보정으로 독립 검증점을 다시 비교한다. [D435i 현장 절차](FIELD_CAMERA.md) |
| `20261221-BELT01` · 컨베이어 | 350 Hz 적재 단독 시험에서 D435i 중앙 부근 정지를 확인했다. 이후 우측 목표 시험은 Pi 통신 유실 6/10과 오래된 좌표 수신으로 보류했다. 500 Hz 코드 경계는 무출력 시험으로 확인했고 Pi에는 별도 보관본으로 전송했다. 팀 실물 명세는 350 Hz이며 500 Hz 실물 운전은 미검증이다. | Pi 부팅·출력 상태, 영상 좌표 지연·유실, 시각 동기화부터 재확인한다. 팀 명세와 현장 검수 결과를 대조한다. [컨베이어 현장 절차](FIELD_CONVEYOR.md) · [DEC-073](../../../docs/logs/DECISION_LOG.md#dec-073--파트-a--컨베이어-코드상-주파수-상한-500-hz) |
| `20261221-NET01`, `20261221-CLK01`, `20261221-CAM05` · 연결 | Jetson 자동 무선 인증 이후 IP 통신 실패가 재현됐다. 노트북 AP 재기동과 관제 영상 재연결 후 일시 복구했고 USB 통신은 별도 확인했다. Jetson 재부팅 뒤 날짜가 2025년으로 돌아갔다. | USB와 전용 Wi-Fi에서 각각 연결·새 프레임·시각을 확인한다. AP 재기동 없이 자동 복구되는지와 노트북 재부팅 후 상태를 각각 검증한다. [시간순 결과](../../../docs/logs/EXPERIMENT_WORKLOG.md) |

현장 노트북의 `~/Downloads/Ubuntu_setting/output/field-20261221/`에는 원본 로그, 영상, 실물 판독·보정 JSON, 진단 스크립트가 있다. 위 수치의 시험 조건과 원본 위치는 공통 실험 기록에서 추적 번호로 찾을 수 있다. 저장소에는 [조회용 MES 실험](mes/README.md)과 [SO-101 모의 피킹 소스·평가 결과](pick_lab/README.md)도 있다. 피킹 체크포인트는 Git 제외 규칙에 따라 기존 로컬 인수인계 자료에 있다.

## 2026-12-12 최초 인계

2026-12-12 기준. Windows 데스크톱에서 작업한 베어링 검사 셀을 별도 Ubuntu 노트북으로 옮기는 절차다. **노트북에 옮길 파일은 `PartA-Ubuntu-20261212.zip` 하나다.** 여기에는 이 문서, GitHub에 없는 코드·실험 결과·학습 가중치, 실험 일지 변경분이 들어 있다. 이전 대화를 열 수 없어도 아래 절차로 같은 소스 상태에서 시작할 수 있다.

## 1. Ubuntu 노트북에 작업물 복원

1. Windows의 **다운로드** 폴더에서 ZIP을 일반 USB 메모리 등으로 Ubuntu 노트북에 옮긴다. Jetson용 microSD는 Jetson 부팅용으로 보관한다.
2. Ubuntu **터미널**에서 아래 명령을 실행한다. 기본 다운로드 폴더가 `다운로드`처럼 번역되어 있어도 첫 줄이 해당 위치를 찾는다. 다른 곳에 ZIP을 두었으면 첫 줄의 경로만 바꾼다. GitHub에서 팀 저장소를 복제할 인터넷 연결과 `git`, `unzip`이 필요하다.

   ```bash
   zip_file="$(xdg-user-dir DOWNLOAD)/PartA-Ubuntu-20261212.zip"
   transfer_dir="$(mktemp -d)"
   unzip -q "$zip_file" -d "$transfer_dir" &&
     bash "$transfer_dir/restore.sh" "$HOME/projects/bearing-part-a-20261212"
   ```

3. 복원이 성공하면 다음 폴더를 연다. 이 폴더가 **팀 저장소 루트**다.

   ```bash
   cd ~/projects/bearing-part-a-20261212
   git status --short --branch
   git rev-parse --short HEAD
   ```

   기대값은 브랜치 `feat/a-init`, 커밋 `d9db7ef`이다. 실험 일지는 `M`으로, `mes/`, `pick_lab/`, 이 문서는 `??`로 표시된다. `bc.pt`와 `ppo.pt`는 복원되지만 팀 Git 제외 규칙 때문에 상태 목록에는 나타나지 않는다.

복원 도구는 전송 파일의 SHA-256을 검사하고 새 폴더에 팀 저장소를 복제한다. 12월 11일의 기준 커밋에 Windows 변경분을 복원한다. 같은 이름의 폴더가 이미 있으면 중단하므로 다른 새 경로를 지정하고 이후 명령에서도 그 경로를 쓴다. 원격 변경 여부는 `git fetch origin`과 `git log --oneline HEAD..origin/main`으로 확인한다. 새 커밋이 있으면 복원된 작업을 검토·보존한 뒤 통합한다.

## 2. Ubuntu에서 로컬 Codex 열기

2026-12-12 기준 공식 ChatGPT Linux 데스크톱 앱의 Ubuntu 지원 버전은 24.04와 26.04다. 이 팀은 ROS 2 Humble·Gazebo Classic을 위해 **22.04를 유지**한다. 창에서 작업하고 싶으면 **VS Code → Open Folder**로 위 저장소를 열고 OpenAI의 **Codex 확장**에서 로그인한다. 터미널을 선호하면 같은 폴더에서 `codex`를 실행한다. CLI가 없다면 공식 설치 안내를 따른다. [Linux 데스크톱 앱 지원 범위](https://learn.chatgpt.com/docs/linux/linux-app) · [Codex IDE 확장](https://learn.chatgpt.com/docs/codex/ide) · [Codex CLI 설치](https://learn.chatgpt.com/docs/codex/cli)

**새 Codex 대화에 붙여넣을 첫 메시지**

> 나는 임나경이고 파트 A를 맡고 있어. 이 저장소의 AGENTS.md, bearing_ws/src/bearing_workcell/UBUNTU_HANDOFF.md, docs/01·03·05·08, bearing_interfaces의 실제 계약과 config.yaml을 읽어줘. 먼저 현재 브랜치·origin/main과의 차이, mes/·pick_lab/·가중치 두 개·실험 일지의 복원 여부를 확인해줘. Ubuntu 22.04에서 ROS 2 Humble과 Gazebo Classic 버전을 확인하고 공통 인터페이스 빌드를 검증해줘. 그다음 12/12 일정 중 파트 A 컨베이어 Sim/Mock부터 진행해줘. 작업 셀은 모의 장치로 시작하고 공동 파일 변경은 먼저 알려줘. Jetson 첫 부팅·SSH·실물 테스트는 실제 확인 결과로 상태를 갱신해줘.

## 3. 인계한 것과 아직 확인할 것

| 대상 | 12월 12일 현재 상태 | 새 작업에서 확인할 것 |
| --- | --- | --- |
| 팀 GitHub | PR #1이 합쳐진 `main`의 기준은 `d9db7ef`. 동결된 ROS 인터페이스와 설정, `docs/00~08`이 있다. 당시 원격에는 `main`과 `chore/common-spec-v2`가 있었고 `feat/a-init`은 Windows 로컬 브랜치였다. | 노트북에서 새로 받은 `origin/main`과 기준 커밋의 차이 |
| MES 실험 | `bearing_ws/src/bearing_workcell/mes/`에 FastAPI·PostgreSQL 조회, Redis 캐시, 모델·프롬프트 벤치마크가 있다. 합성 로그 한 질문의 첫 LLM 응답 2,184 ms, 같은 조건의 캐시 적중 3회 10~32 ms. 별도 한국어 질문의 지표 선택 정확도 6/10. | 실험 조건은 `mes/BENCHMARK.md`, 재실행은 `mes/README.md`. DB 볼륨·로컬 모델 서버·자격 증명은 노트북에서 별도 구성한다. 팀 운영 MES와 AI 에이전트 `mes_app/`은 파트 B 소유다. |
| SO-101 피킹 실험 | `pick_lab/`에 시연·정책 코드, CSV, 3D 모델과 체크포인트 `reference/{bc,ppo}.pt`가 있다. Windows RTX 5080의 고정된 30조건에서 기구학 20/30, 모방학습 24/30, 모방학습+PPO 25/30. 추가 성공은 606ZZ에서 나왔다. | `pick_lab/README.md`와 `reference/combined_summary.csv` 확인. 이는 **시뮬레이션 Pick 결과**다. Ubuntu GPU 재현·실물 성능은 미확인이다. Isaac 환경은 ROS Python과 분리하고 Place는 결정론적 IK/FK로 진행한다. |
| Jetson | Windows 데스크톱에서 **64GB microSD에 JetPack 6.2.1 기록 및 Etcher 검증 성공**. | 전원이 꺼진 Orin Nano에 카드 삽입 → 동봉 전원 → Ubuntu 첫 계정 설정 → 노트북에서 USB 통신 확인. 첫 부팅, SSH, 카메라·추론은 확인 전이다. |
| Gazebo와 작업 셀 | 노트북 Gazebo가 640×360 JPEG를 보내고 Jetson이 YOLO 추론하는 구성이 문서에 있다. 기준 커밋의 `bearing_description/`에는 자리표시자만 있고, 파트 A ROS 패키지·Mock 노드·통합 launch는 아직 구현 전이다. | 파트 A 장치를 Mock으로 연결한 뒤 양쪽에서 같은 영상을 주고받는지 검증한다. `docs/08`과 실제 ROS 토픽을 대조한다. |

이 인계본의 범위는 팀 저장소 `k-j-hero/bearing-vision-amr-automation`이다. Windows 바탕 화면의 `261204.관통프로젝트`는 이전 RoboDK·공정 실습용 별도 저장소다. 그 아래 `bearing_postprocess/` 등은 원래 Windows 폴더에 있다. 두 저장소의 피킹 실험은 조건과 성적표가 다르므로 출처를 구분한다.

## 4. 첫 세션에서 확인할 순서

1. **노트북 환경과 인터페이스.** Ubuntu 22.04, Python 3.10, ROS 2 Humble, 팀 기준 Gazebo Classic 11.10.2를 확인한다. ROS와 colcon이 준비됐다면 아래 명령을 **노트북 터미널**에서 실행한다. 두 인터페이스의 필드가 출력되면 계약을 읽을 수 있는 상태다. [Humble의 Ubuntu 설치 안내](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

   ```bash
   cd ~/projects/bearing-part-a-20261212/bearing_ws
   . /etc/os-release && echo "$PRETTY_NAME"
   python3 --version
   gazebo --version
   source /opt/ros/humble/setup.bash
   echo "$ROS_DISTRO"
   colcon build --packages-select bearing_interfaces &&
     source install/setup.bash &&
     ros2 interface show bearing_interfaces/srv/InspectPart &&
     ros2 interface show bearing_interfaces/action/PickPlace
   ```

2. **Jetson 연결.** DP 모니터·USB 키보드를 쓰면 Jetson에서 계정을 만든 뒤 노트북을 USB-C **데이터 케이블**로 연결한다. 모니터 없이 설정할 때는 전원을 넣기 전에 노트북과 USB-C를 연결하고 USB 직렬 콘솔로 첫 계정을 만든다. 노트북에서 `ip -br -4 addr`, `ping -c 3 192.168.55.1`, `ssh 계정명@192.168.55.1` 순서로 확인한다. 팀 설정은 Jetson `192.168.55.1`, 노트북 USB `192.168.55.100`, `ROS_DOMAIN_ID=42`다. 노트북에 실제 할당된 USB 주소를 확인한다. 후속 HIL에서 확인할 영상 토픽은 `/camera/color/image_raw/compressed`다. [팀 네트워크 설정](https://github.com/k-j-hero/bearing-vision-amr-automation/blob/d9db7ef/bearing_ws/src/bearing_interfaces/config/config.yaml)

3. **파트 A 개발.** 12/12에는 컨베이어 Sim/Mock → 카메라 어댑터 → SO-101 어댑터를 진행하고, 작업 셀 URDF는 공동 `bearing_description/` 변경 범위를 협의한다. 컨베이어는 `:5020`의 `reg[0]` 요청과 `reg[1]` 상태를 사용한다. 완료 상태 `3=DONE`을 명령 해제까지 유지하는 한 사이클부터 확인한다. 12/13에는 캘리브레이션·비전·IK/FK, 12/14에는 `/cell/inspect` 서비스·`/cell/pick_place` 액션과 단위 시험, 12/15에는 공동 HIL·`baseline_sim`이 계획돼 있다. 슬롯·포켓 배정, Dobot의 `/cell/handover_tray`, 중앙 로거는 강주호의 파트 B다. [팀 역할과 일자별 WBS](https://github.com/k-j-hero/bearing-vision-amr-automation/blob/d9db7ef/docs/01_WBS_RACI_역할분담.md)
