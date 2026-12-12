# 실물 Jetson과 Gazebo 작업 셀 재시험

2026-12-12 · 임나경 · 파트 A 독립 개발 시험 · `feat/a-init`

아래는 640×360 JPEG 연동의 기준 기록이다. 이후 720p 무손실 영상과 프레임별 자세 보정을 적용한 네 회차의 성공·보류·실패는 따로 기록했다. [720p 실물 Jetson 연동](UT01.md#2-720p-실물-jetson-연동)

## 수정 후 실물 Jetson 재시험

빈 트레이로 시작해 608ZZ 여섯 개를 검사하고 모의 두봇이 트레이를 운반차 데크에 내려놓기까지 **120.830초**가 걸렸다. 보드의 검사 원본 6장과 안착 원본 6장을 노트북의 요청 번호, 촬영 시각, 해시와 대조했다. 여섯 번 모두 팔이 퇴피한 뒤 촬영한 영상에서 안착을 확인하고 그 오차를 `PickPlace` 성공 응답으로 보냈다. [이번 회차 원본 대조](../../../logs/dev/fix-retest-iST00HNG/audit-new.json) · [사진과 공정 기록](../../../logs/dev/trial-20261212T094210288767Z/report.html)

| 계측 구간 | 이전 한 배치 | 수정 후 한 배치 |
|---|---:|---:|
| Jetson 안착 1회 왕복 | 액션 반환 후 2.037~2.133초 | 액션 반환 전 89.288~92.645 ms |
| 6회 중 가장 긴 집기 액션 | 12.431초 | 12.535초, 안착 판독 포함 |
| 인계 직전 영상 중심 오차 최댓값 | 0.681 mm | 0.609 mm |
| 인계 확인부터 데크에 놓인 트레이 검증까지 | 19.773초 | 19.761초 |
| 전체 배치 | 130.727초 | 120.830초 |

표는 수정 전 기준 회차와 수정 후 첫 회차를 비교한다. 새 월드에서 같은 절차로 6개를 한 번 더 적재했다. 두 번째 배치는 **121.074초**, 안착 확인은 **89.210~99.391 ms**, 집기 액션 최댓값은 **12.652초**였다. 인계 직전 영상 중심 오차 최댓값은 0.646 mm였다. 두 번째 인계는 19.766초로, 두 배치에서 20초까지 남은 시간은 각각 0.239초와 0.234초였다. [두 번째 보드 원본 대조](../../../logs/dev/fix-retest-iST00HNG/audit-repeat.json) · [두 번째 공정 기록](../../../logs/dev/trial-20261212T094734089340Z/report.html)

생산 여유 시간을 정하려면 실물 컵과 만재 트레이로 반복 측정해야 한다. 독립 시험의 Jetson 안착 판독기는 한 배치 동안 실행하며, 팀 마스터와 연결할 정식 안착 서비스는 후속 통합 대상이다.

## 수정 전 기준 시험 · 빈 트레이부터 운반차 상차까지

**실물 Jetson 한 대와 노트북의 Gazebo 작업 셀 하나로 608ZZ 6개를 검사·적재하고, 같은 트레이를 운반차 데크에 내려놓기까지 130.727초가 걸렸다.** 같은 회차에서 빈 트레이부터 시작해 마지막 베어링까지 추적했다. 보드에 따로 저장된 검사·안착 영상 12장의 시각·해시를 찾아 노트북 기록과 대조하고, 검사 결과·픽 좌표·액션 요청 번호·경유점과 포켓 순서를 검증했다. [원본 대조 결과](../../../logs/dev/hil-retest-OOW2Es6B/audit-final.json) · [사진과 공정 기록](../../../logs/dev/trial-20261212T090230307011Z/report.html)

| 단계 | 어디에서 무엇을 확인했나 | 측정 결과 |
|---|---|---|
| 컨베이어 정지 후 검사 | 노트북이 모의 이송을 요청하고 Gazebo에서 영상을 생성했다. Jetson이 상단 640×360 JPEG와 카메라 정보를 USB 네트워크로 받아 규격·표면을 판정하고 픽 좌표를 응답했다. | 608ZZ 양품 6/6, 검사 서비스 내부 121~302 ms |
| 집기와 적재 | Jetson의 ROS 액션 서버가 목표를 접수하고 진행 단계와 결과를 회신했다. 보드에서 계산한 SO-101 관절 경유점으로 노트북이 가상 관절을 구동했다. | 6회 모두 완료, 총 48개 경유점, 가장 긴 액션 12.431초 |
| 안착 확인 | 보드가 적재할 때마다 새 프레임에서 여섯 포켓의 점유를 대조했다. 여섯 번에 걸쳐 찬 포켓 확인 21건과 빈 포켓 확인 15건을 수행했다. | 인계 직전 6/6, 상단 영상 기준 중심 오차 최대 0.681 mm |
| 두봇 트레이 인계 | 파트 A 시험용 두봇이 같은 월드의 트레이를 들어 높이 200 mm의 정지한 모의 운반차 데크로 옮겼다. 진공과 운반 중 부품 유지는 임시 고정 조인트로 재현했다. | 인계 시작부터 내려놓기 확인까지 19.773초, 제한 20초까지 0.227초. 그중 두봇 액션 19.688초 |
| 해제 후 상태 | 컵과 부품 고정을 모두 풀고 컵이 55.02 mm 물러난 뒤 Gazebo 좌표를 측정했다. | 트레이 중심 목표 오차 약 0.071 mm, 6개 모두 유지, 포켓 상대 오차 최대 0.098 mm |

두봇 모형의 위팔과 아래팔은 제조사 치수 135 mm와 147 mm를 사용했다. 어깨 높이 131.305 mm와 손목·컵 오프셋 각 60 mm는 공개 모델을 기준으로 가정했다. 실물 컵, 두 팔의 장착 위치, 진공 형성 시간과 트레이 하중은 실측해야 한다. [제조사 가이드](https://download.dobot.cc/DobotStudio-pro/20230816/Dobot%20Magician%20V2%20User%20Guide%20%28DobotLab-based%29%20V2.3.1.pdf#page=15) · [참조한 공개 모델](https://github.com/jkaniuka/magician_ros2/blob/6d322f4cc2d752f6bb59c67b4cdb09317a287721/dobot_description/model/magician.urdf.xacro)

실시간 상단 카메라에서 받은 1,931장을 보존했다. 검사·안착·이송 완료 사진 13장의 시뮬레이션 시각이 영상 프레임과 모두 일치한다. [전체 공정 4배속](../../../logs/dev/hil-retest-OOW2Es6B/video/workcell-preview-4x.mp4) · [수신 시각 기준 원속도](../../../logs/dev/hil-retest-OOW2Es6B/video/workcell-wall-time.mp4) · [두봇 인계 구간](../../../logs/dev/hil-retest-OOW2Es6B/video/dobot-handoff.mp4) · [6구 만재 사진과 컵 경로](../../../logs/dev/trial-20261212T090230307011Z/same-world-handover.png)

## 장치와 데이터 경로

- 노트북의 Gazebo Classic이 컨베이어의 정지 이송, 작업대와 베어링, 카메라 픽셀, SO-101 관절 상태와 트레이의 위치를 계산한다. 별도 Raspberry Pi를 대신하는 시험 클라이언트가 공급과 슬롯 A의 포켓 번호를 지시한다.
- 실제 Jetson Orin Nano Super가 USB 전용 ROS 2로 Gazebo JPEG와 같은 시각의 CameraInfo를 받고, OpenCV 외경 측정 및 GPU 모의 표면 모델로 `/cell/inspect`에 응답한다. 노트북의 모의 셀 마스터와 보드 사이에서 `/cell/pick_place`의 목표, 피드백, 결과는 USB 네트워크의 ROS 2 액션을 사용한다. 시험 어댑터는 인증된 SSH 연결로 보드에서 계산한 관절 목표와 Gazebo 구동 상태를 주고받는다.
- 이 회차에서 Jetson은 매 집기마다 8개 경유점의 SO-101 관절 목표를 계산했다. [이후 이동식 트레이 재시험](UT01.md#재시험과-중단-원인-확인)에서는 입구 경유점을 추가해 9개를 사용한다. 노트북은 같은 URDF의 해시, 관절 한계와 정기구학을 확인한 뒤 Gazebo에 명령을 전달한다. 각 적재가 끝나면 보드가 새 영상 한 장에서 여섯 포켓 전체를 확인하고, 채워져야 할 포켓과 비어 있어야 할 포켓이 모두 맞아야 다음 공급을 시작한다.
- 실제 기기의 카메라 USB 드라이버, SO-101 모터 버스와 두봇 진공은 별도 실물 시험 항목이다. 파트 B의 본 프로그램과 생산 기록은 이번 개발 시험에 포함하지 않았다.

## 비교용 선행 시험 두 회차

| 회차 | 실물 보드가 수행한 일 | 적재 | 배치 시간 | 인계 직전 최대 상단 영상 중심 오차 |
|---|---|---:|---:|---:|
| 기존 구성 대조군 | 규격·표면 검사 | 6/6 | 99.423초 | 0.660 mm |
| 관절 계획과 포켓 재검사를 보드에 추가 | 검사, 총 48개 관절 경유점 계산, 6회 포켓 검사 | 6/6 | 112.406초 | 0.606 mm |

위 두 회차의 마지막 이송은 모의 흡착컵으로 실제 시뮬레이션 트레이를 수평 약 −65 mm, 수직 약 +55 mm 이동하는 독립 인계 시험이다. [대조군 결과](../../../logs/dev/hil-retest-OOW2Es6B/audit-baseline.json) · [보드 계획·검증 회차](../../../logs/dev/hil-retest-OOW2Es6B/audit-enhanced.json) · [포켓별 영상과 실행 기록](../../../logs/dev/trial-20261212T085015213579Z/report.html)

벨트 근접 카메라는 보조 관찰용 1920×1080 RGB8로 두 번째 회차를 촬영했다. 검사 직전과 적재 직후 각 6장, 총 12장이 상단 카메라와 같은 시뮬레이션 시각이었다. 검사 전 벨트 정지점의 608ZZ 외곽은 약 87×89픽셀이었고, 적재 후에는 해당 위치에서 베어링 윤곽이 사라졌다. [촬영 시각과 원본 해시](../../../logs/dev/hil-retest-OOW2Es6B/side/summary.json) · [검사 전](../../../logs/dev/hil-retest-OOW2Es6B/side/inspect-0.png) · [적재 후](../../../logs/dev/hil-retest-OOW2Es6B/side/seated-0.png)

## 불량과 누락 시험

- **다른 규격과 표면 표식**. 608ZZ 주문 기준으로 세 규격의 Gazebo 원본 12장에 8조건을 적용해 실제 Jetson 서비스로 다시 보냈다. 기대한 규격·판정·오류 코드에 모두 맞은 것은 92/96건이다. 다른 규격을 분리해야 하는 40건은 모두 식별했다. 목표 규격의 합성 표식 12건 중 2개는 양품으로 잘못 통과했고 1개는 보류됐다. 난반사, 마커 가림, 빈 벨트는 각각 12/12건에서 기대한 보류 응답이 나왔다. 송신기를 끊은 별도 요청은 `UNKNOWN / NONE / COM_TIMEOUT`이었다. [96건 기록](../../../logs/dev/vision-20261212T084706892081Z/observations.jsonl) · [집계](../../../logs/dev/hil-retest-OOW2Es6B/vision-score.txt) · [송신 중단](../../../logs/dev/hil-retest-OOW2Es6B/stream-interrupted.json)
- **원본과 축소 영상의 비교**. 실제 Jetson GPU로 720p 정상 608ZZ 원본 4장과 8방향 인공 표식 32장을 두 형식으로 각각 검사했다. 정상은 모두 양품이었다. 720p 원본은 표식 32건을 모두 검출했고, 640×360 축소 후 JPEG에서는 21건 검출, 5건 정상 오판, 6건 보류였다. 같은 장면의 저장 영상을 사용했으며 실물 흠집에 대한 검출률은 아직 측정하지 않았다. [입력별 점수](../../../logs/dev/hil-retest-OOW2Es6B/board/logs/dev/hil-retest-OOW2Es6B/native-cases.json)
- **실물 사양의 입력 부하**. 실물 D435i 대신 저장한 720p 모의 RGB8을 실제 보드 안에서 15 Hz로 발행했다. 표식이 있는 원본 4장을 돌려가며 20초 동안 검사한 결과, 팀 기본 BEST_EFFORT 설정에서 300장 중 244장과 CameraInfo가 짝을 이뤘다. 초당 한 번 요청한 검사 20건은 모두 608ZZ/NG였고, 요청 지연 95백분위는 465.24 ms였다. 영상 전체를 기록하는 용도와 정지한 부품 한 개를 판정하는 용도는 수신 조건이 다르다. [보드 내부 전송과 판정](../../../logs/dev/hil-retest-OOW2Es6B/board/logs/dev/hil-retest-OOW2Es6B/ros-native-marked.json)
- **불량품 실제 경로의 모의 운동**. 실시간 Gazebo 영상의 송신 사본에 밝은 표식을 넣었다. Jetson이 608ZZ/NG로 응답한 뒤 보드가 NG 구역의 8개 경유점을 계산했고, 모의 SO-101이 내려놓은 베어링은 고정 조인트 없이 0.5초 뒤 목표 중심에서 0.007 mm 떨어진 위치에 머물렀다. 마지막 확인 도구 경로가 잘못되어 같은 월드에서 경로를 바로잡고, 추가 공급·집기 없이 Jetson의 새 영상으로 양품 트레이 6칸이 비었음을 확인했다. NG는 이 시험 전용 동작 경로를 사용했다. [불량 판정과 이동](../../../logs/dev/hil-retest-OOW2Es6B/ng-run-1/result.json) · [6칸 공백 확인](../../../logs/dev/hil-retest-OOW2Es6B/ng-run-1/completed-post-release.json)
- **저장된 증거의 대조군**. 정상 회차의 복사본에 잘못된 판정, 픽 좌표, 액션 시간 초과, 누락 사진, 잘못된 인계 이동량을 넣어 검증기가 거절하는지 확인했다. 광학 검사에서는 빈 곳과 중심이 4픽셀 옮겨진 링도 검출했다. [대조군 7건](../../../logs/dev/hil-retest-OOW2Es6B/negative-controls.json)

## 연동하면서 발견한 문제

- 두 카메라의 좌표 변환을 각각 독립 프로세스로 띄웠을 때 로컬 CycloneDDS의 사용 가능 참여자 번호가 소진돼 공정 시작 전에 ROS 노드 생성이 실패했다. 벨트 카메라 위치와 광학 좌표를 기존 작업 셀 노드의 정적 TF 발행기에 포함했다. 재실행에서 작업대 기준 렌즈 (330, −160, 350) mm와 검사점을 향한 광학축을 확인했다. [최종 TF 실측](../../../logs/dev/hil-retest-OOW2Es6B/final-camera-tf.json)
- 보드에 남아 있던 이전 HIL 모듈에는 다중 스레드 실행 옵션이 없어 최초 보드 액션 기동이 실패했다. 이전본을 보관하고 노트북에서 검증한 모듈과 맞췄다. 보드 서버가 승인하지 않은 요청을 거절하고, 별도 무구동 취소 시험에서 취소를 받아들여 CANCELED로 종료하기까지 49.03 ms가 걸렸다. 모터의 실제 정지 시간은 여기서 측정하지 않았다. [보드 취소 응답](../../../logs/dev/hil-retest-OOW2Es6B/action-contract/usb-cancel.json)
- 첫 보드 액션 통합 회차는 한 개 적재 후 두 번째 요청에서 멈췄다. 액션 서비스가 탐색됐지만 소유 노드의 이름이 ROS 그래프에 아직 등록되기 전이었다. 클라이언트가 원래의 3초 탐색 기한 안에서 소유 노드 한 곳을 확인한 뒤 요청하도록 수정했다. [실패 회차](../../../logs/dev/trial-20261212T090057757121Z/report.html) · [양쪽 배포 파일 일치 확인](../../../logs/dev/hil-retest-OOW2Es6B/board-code-check.txt)
- 같은 월드에 두봇을 추가한 첫 시험에서 대기 중인 팔이 상단 카메라의 기준 마커를 가려 `CAL_MARKER_MISS`가 발생했다. 판정 기준을 유지하고 모의 컵의 대기점을 월드 기준 (−45, 170, 245) mm로 옮겼다. 동일 장면에서 마커, 608ZZ, 선적재한 다섯 포켓을 다시 식별했고 SO-101 베이스에서 대기 컵까지의 수평 거리는 260.05 mm였다. [대기점 비교](../../../logs/dev/hil-retest-OOW2Es6B/dobot-park-check.json) · [수정 후 카메라 사진](../../../logs/dev/hil-retest-OOW2Es6B/dobot-clear-park.png)
- 실제 Jetson에서 같은 표식·같은 720p 원본 발행을 양쪽 RELIABLE로 맞춘 개발 대조군은 300/300장과 CameraInfo가 일치했고 20/20건 NG로 응답했다. 요청 지연 95백분위는 485.76 ms였다. 팀 기본 BEST_EFFORT의 244/300과 비교하는 진단용으로 실행했다. 실제 카메라 발행자의 QoS와 운영 설정은 연결 후 다시 확인한다. [전송 대조군](../../../logs/dev/hil-retest-OOW2Es6B/board/logs/dev/hil-retest-OOW2Es6B/ros-native-marked-reliable.json)

## 같은 시험을 실행하는 순서

모든 노트북 명령은 프로젝트 루트에서 실행한다. 보드의 작업 경로는 `~/part-a-20261212`다. 실행한 보드에는 모의 검사 환경과 가중치, 노트북과 맞춘 `hil.py`, `hil_plan.py`, `hil_action.py`, `pick_action.py` 및 `bearing_ws/src/bearing_workcell/tools/verify_seating.py`가 설치돼 있다. 아래의 SSH 소켓은 이번 세션 동안만 사용하는 로그인 연결이다.

```bash
cd ~/projects/bearing-part-a-20261212
source .vscode/part-a.bash
session_dir=$(mktemp -d)
ssh -M -S "$session_dir/master" -o StrictHostKeyChecking=yes -fN ssafy@192.168.55.1
```

1. 위 소켓을 만든 터미널은 마지막 공정 명령에 사용한다. Jetson의 다른 SSH 터미널에서 `cd ~/part-a-20261212`, `source jetson.bash`, `python -m bearing_workcell.jetson --serve-sim --record` 순서로 실행한다.
2. 노트북의 새 터미널 두 개에서 각각 프로젝트 루트로 이동해 `source .vscode/part-a.bash`를 실행한다. 첫 번째에서 `ros2 launch bearing_workcell bench.launch.py gui:=false hil:=true belt_camera:=true trial_picks:=6`, 두 번째에서 `python -m bearing_workcell.hil`을 실행한다. 검사 서비스의 ready와 영상 송신 로그를 확인한다.
3. 소켓을 만든 첫 터미널에서 아래 명령을 한 번 실행한다. 같은 월드에서 재시도하려면 이미 이동한 부품이 있으므로 새 빈 월드부터 시작한다.

```bash
python -m bearing_workcell.trial --picks 6 --action --jetson-action \
  --jetson-plan-socket "$session_dir/master" \
  --jetson-seat-tool bearing_ws/src/bearing_workcell/tools/verify_seating.py --dobot-hil
```

4. `Trial evidence`에 표시된 회차 폴더와 보드의 검사·안착 사진을 보존한다. `tools/audit_trial.py`는 Gazebo 기록을, `tools/audit_jetson_trial.py`는 해당 회차와 보드에서 복사한 `logs/dev`를 함께 읽어 영상 해시, 응답, 관절각과 포켓 순서를 대조한다. 두 파일은 파트 A 패키지 아래에 있다.
5. 영상 송신기, Gazebo, 보드 검사 노드를 각각 Ctrl+C로 종료한다. 마지막으로 `ssh -S "$session_dir/master" -O exit ssafy@192.168.55.1`로 이번 시험용 연결을 닫는다.

## 실물 장착 후 첫 시험

1. D435i 하나로 실물의 720p RGB8 15 Hz 입력, 프레임 번호, CameraInfo와 수신 지연을 기록한다. 실측 마커와 컨베이어 정지 높이로 카메라 좌표를 보정하고, 캘리퍼로 잰 베어링 3규격의 실제 외경·중심 오차를 비교한다.
2. 같은 부품을 조명과 방향을 바꿔 촬영한다. 실제 정상·흠집·변색·오염 정답을 부품 단위로 분리해 정상 거부와 불량 오통과를 센다. 정상/불량 기준을 정할 때까지 시험 결과로 생산 양품을 자동 승인하지 않는다.
3. SO-101 관절 영점, 손끝 중심, 집게 폭과 컨베이어·포켓 위치를 실측한다. 이번 시뮬레이션은 집게에 임시 고정 조인트를 사용했다. 실물 첫 회차에서 1개를 저속으로 집어 자유 상승과 적재를 촬영하고, 6개를 적재하기 전에 포켓 여유와 실제 반복 오차를 비교한다. 시험 트레이의 23 mm 포켓과 22 mm 베어링의 명목 반경 여유는 0.5 mm다. 영상 허용 오차 3 mm만으로 실제 끼워짐을 판정할 수 없다.
4. 실물 두봇에서는 빈 트레이와 6개 적재 트레이 각각의 흡착, 유지, 해제, 실측 도킹 위치와 두 팔 간섭을 확인한다. 별도 셀 마스터, 슬롯 B 교대, 비상 정지, 로봇별 USB 장치·재접속까지 연결한 뒤 팀 통합 시험으로 넘어간다.
