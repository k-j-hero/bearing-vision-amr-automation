# 12월 21일 장비 인수 전 파트 A 점검

> **12월 21일 V3 현장 준비** · [실행기와 검토 절차](FIELD_RUN.md)에서 시작한다. 아래 이전 시험 기록과 별도로 [벨트 정지점](FIELD_CONVEYOR.md)을 실측하고 검토한다.

2026-12-18 · 임나경 · `feat/a-init` · `dev_test`

**자동 운전은 보류한다.** 아래 시험은 장치 통신 코드, 모의 장치, 실물 Jetson 연산과 Gazebo를 조합했다. 오늘 확인한 실물은 Jetson뿐이다. 팀 제어기가 주문과 슬롯을 결정한다. 파트 A는 허가와 목표를 대조하고 실행 결과만 반환한다.

## 1. 장치와 기동 환경

- [D435i](FIELD_CAMERA.md)는 RGB와 내부값의 시각을 맞추고 장치 한 대를 한 프로세스가 소유한다. [SO-101](FIELD_ARM.md)은 여섯 축의 ID와 영점, 부호, 속도 및 가속도 상한을 확인한다. [컨베이어](FIELD_CONVEYOR.md)는 별도 RPi에서 사용한다. 출력 허용 전 배선과 드라이버 극성을 실측한다.
- 노트북 대체 환경과 보드는 동시에 제어 서비스를 띄우지 않는다. 아래는 읽기 전용 진단이다. 검출되지 않은 항목이 있으면 종료값 2를 반환한다. 항목이 모두 채워져도 이 명령만으로 장비가 움직이지 않는다.
- 노트북 ROS 환경은 기본적으로 ML 라이브러리와 분리돼 있다. 대체 진단은 저장소 루트에서 다음 명령으로 실행한다.

```bash
source .vscode/part-a.bash
(cd bearing_ws && colcon build --symlink-install --packages-up-to bearing_workcell)
source bearing_ws/install/local_setup.bash
pkg=bearing_ws/src/bearing_workcell
"$pkg/tools/field-python" -m bearing_workcell.field_check --host laptop
```

Jetson에는 새 인터페이스와 파트 A 패키지를 시험 폴더에 따로 빌드했다. 아래 경로는 이번 시험에 한정된다. 기존 JetPack과 기본 실행 환경은 유지했다. RSUSB 방식의 pyrealsense2 2.59.2로 합성 투영 왕복을 확인했다. 실카메라에서 USB 속도와 장치 권한, 스트림의 시각 동기화가 맞는지는 남아 있다.

```bash
cd ~/part-a-20261212
source logs/dev/field-1218-oDZ3WDuz/field.bash
python -m bearing_workcell.field_check --host jetson
```

양쪽 모두 CUDA와 ROS 인터페이스를 불러왔다. 카메라, 팔 포트, 축별 실측값, 실물 모드가 빠진 상태다. `field.bash`는 로컬 시험 전용이다. 중앙 제어기와 연결할 때 필요한 전용 네트워크 설정은 현장에서 별도로 확인한다.

## 2. 정지와 장애

[구동 연결부](bearing_workcell/field_runtime.py)의 `bind`는 두 ROS 노드, 검토한 설치 기록과 해시, 실제 현장의 연속 허가 확인 함수를 받는다. 노드는 다중 스레드 실행기에 등록한다. 구동을 허가하는 기본값이나 모의 허가를 제공하지 않는다.

- `/cell/state`의 주문 번호, 시각, 실물 모드, 공정 상태를 읽는다. 정상 검사 상태와 팔 이동 상태를 구분한다. 적재는 제어기가 PICK을 발행한 뒤 SO101의 통로 점유, 해당 슬롯 LOADING과 포켓 번호를 확인해야 한다. NG 구역은 팀 규칙에 따라 통로를 사용하지 않는다. 주문 변경, 통신 만료, 중복 제어기, 영상 단절, 정지 시 다음 구간을 차단한다.
- 실물 기동 전에는 `batch_active=false`, 비어 있는 통로, 두 슬롯의 상태와 `interrupted_slots`의 일치를 확인한다. 두봇 인계 중단 상태인 `HANDOVER_LOCKED`와 `RETURNING_LOCKED`는 현물 대조와 제어기 복구가 필요하다. `ON_AMR` 한 슬롯은 중앙 제어기의 `RESUME_RETURN` 복구를 위해 대기할 수 있다. 파트 A는 슬롯을 초기화하거나 복귀 명령을 보내지 않는다.
- **팀 확인 필요**. 현재 B의 `cycle_fsm.py`는 비상정지와 해제 때만 `/cell/emergency_stop`을 발행한다. A는 미수신을 해제로 취급하지 않는다. 정상 기동 시 마스터가 확인한 초기 상태를 전달하는 절차를 합의한다. 임의 발행으로 우회하지 않는다.
- 정지 후 세션 재개를 막는다. 팔 연결이 끊기면 실제 정지를 확인할 수 없다. 안전한 상승·홈 복귀 경로, 독립 정지 수단, 200ms 이내 팔 정지와 50ms 이내 벨트 정지는 현장 검증 사항이다.
- 설치 기록은 `status=commissioned`, 검토자 `reviewer`, 실측 `place_uncertainty_m`과 `survey, axes, routes, evaluation, weights, tray, belt` 각각의 `path, sha256`을 참조한다. 실물 경로 파일은 `axes_sha256, survey_sha256, tray_sha256, belt_sha256`과 [Route](bearing_workcell/field_cycle.py) 목록 `routes`로 구성한다. 좌표 후보만으로는 운전할 수 없다. 공용 설정에 반영할 값은 팀 검토 후 확정한다.

## 3. 트레이와 해제 위치

[출력 형상과 간섭 검토](FIELD_TRAY.md)를 먼저 확인한다. B 흡착 트레이 v2는 35 × 54 mm 간격, 안착면 11 mm, 포켓 림 18 mm, 외벽 24 mm 기준으로 새로 보정하고 티칭한다. [현장 양식](FIELD_RUN.md)을 사용한다.

이전 T자 출력물은 바닥 기준 안착면이 2.4mm에서 12.1mm로 높아진다. 기존 경로 재사용 시 해제점이 8.2mm 낮다. 48mm·0.105rad 가설도 수평 오차 0.5mm를 더하면 36개 중 8개가 위험하다. 현재는 54mm 이송과 26mm 경유, 안착면 위 3.4mm에서 해제 전 50ms 대기를 적용한다. [보정 후 수평 오차 상한 0.3mm](FIELD_TRAY.md#현재-제어-기준)를 확인한다. 이전 보고서는 새 기준으로 재생성하고 승인 해시를 대조한다. 현장 오차와 출력 치수는 아직 실측해야 한다. 한 개 시험 출력 후 포켓별 내경, 바닥, 전체 높이, 집게 폭과 손잡이 간섭을 측정한다.

## 4. 카메라와 로봇 보정

[마커 및 티칭 절차](FIELD_CALIBRATION.md)로 원본과 내부값을 함께 저장한다. 기준 마커, 보정에 쓰지 않은 검증점, 컨베이어 높이, 베이스, A·B 각 6개 포켓 중심과 바닥을 확인한다. 시야에 필요한 영역이 가려지면 카메라부터 조정한다. 후보 파일은 공용 설정을 덮어쓰지 않는다.

## 5. 실물 비전검사

[수집·학습·평가 절차](FIELD_VISION.md)에 따라 실물 개체와 촬영 회차를 먼저 나눈다. OpenCV 외경 측정과 검출 모델이 불일치하면 좌표를 내보내지 않는다. 같은 규격에 속한 결함과 다른 주문 규격은 별도 사유로 기록한다. 실물 가중치, 오차 폭, 정확도, 실물 추론 속도와 빈 벨트 오검출률은 아직 미측정이다. 모의 표식 모델을 실물에 배포하지 않는다.

## 6. 안착 판정

[ROS 연결부](bearing_workcell/field_server.py)는 검사에 사용한 적재 전 장면을 보관한다. B가 지시한 목표와 검사 좌표를 대조한 뒤 승인된 순서로만 이동한다.

```text
InspectPart → 목표 대조 → 상공 접근 → 집게 열기 → 하강 → 파지
→ 상승 → 이송 → 하강 → 해제 → 상승 → RETRACT_CLEAR 확인
→ VerifyPlace → 새 영상과 적재 전 영상 비교 → PickPlace 결과
```

[파트 A 내부 서비스](../bearing_workcell_interfaces/srv/VerifyPlace.srv)는 팀 계약상 슬롯과 포켓만 받는다. 한 번의 퇴피 확인에 한 번만 측정한다. 제3자가 같은 요청을 먼저 보내지 않도록 전용 실행 환경에서 호출원을 하나로 유지한다. NG는 이 서비스를 호출하지 않는다. 탑뷰로 확인하는 값은 중심의 수평 오차다. 내경·외경 윤곽과 변화 영역이 함께 검출되고, 중심 오차와 실측 불확실성의 합이 반경 여유보다 작아야 통과한다. 608ZZ와 지름 23mm 포켓의 설계 여유는 반경 0.55mm다. 깊이, 기울기, 파지 유지와 NG 실물 도착은 독립 확인이 필요하다.

## 7. 장애 주입

노트북의 저장소 루트에서 별도 Gazebo 실행 없이 반복한다. 10개 구간마다 정지, 취소, 허가 상실, 시간 초과, USB 단절을 주입했다. 50가지 경우 모두 다음 구간이 시작되지 않았다. ROS 서비스와 액션 시험은 14건이다. 양품의 규격 불일치 분리, 불량을 양품으로 바꾸는 요청 차단, 주문 변경과 중복 호출을 포함한다.

```bash
source .vscode/part-a.bash
pkg=bearing_ws/src/bearing_workcell
export PYTHONPATH="$PWD/$pkg:$PYTHONPATH"
python -m pytest -q -p no:cacheprovider "$pkg"/test/test_field_*.py
out="$(mktemp -d logs/dev/field-review-XXXXXXXX)"
python "$pkg/tools/check_stop_race.py" "$out/stop"
python "$pkg/tools/check_batch_recovery.py" "$out/batch"
```

## 8. 실패 데이터 분석

[기록과 분석](bearing_workcell/field_review.py)은 중앙 파일을 읽기만 한다. 현장 연결부가 저장한 검사·안착 원본 PNG와 카메라 정보, 해시, 단계 시간, 보류 사유를 주문별로 대조한다. 주문 중 최초 오류와 후속 중단은 분리한다. 대기 중 작업 슬롯 없이 노드를 닫은 사건도 따로 보관한다. 기록 큐가 차거나 디스크 여유가 부족하면 누락 수를 기록한다. `summary.json`이 없는 강제 종료 자료는 완전한 기록으로 취급하지 않는다.

```bash
python -m bearing_workcell.field_review "$central/events.jsonl" --field "$field_log"
```

`central`은 개발용 중앙 로그 폴더이고 `field_log`는 같은 시험의 `logs/dev/field-…` 폴더다. 중앙 기록만 검토할 때는 `--field`를 생략한다. 이전 실패를 재생하면 첫 오류는 복귀 도킹 허용치 초과이고 그 뒤 통신 시간 초과가 3건이다. [현장 진단 순서](FIELD_GUIDE.md)로 영상을 대조한다.

## 9. 장비 인수 리허설

1. 전원·회로와 독립 정지 수단을 확인하고 구동을 차단한 상태에서 장치 식별과 정지 상태 전달부터 점검한다.
2. 카메라 단독 촬영과 독립 보정점 확인, 실물 3종 및 빈 벨트 검사를 진행한다.
3. 출력 트레이 측정값으로 간섭 검사를 반복한다. 승인된 현장 절차에 따라 빈 경로, 단품, 6개, 두 슬롯 순으로 검증한다.
4. 실물 컨베이어 정지 편차, 팔 파지·유지·해제, NG 도착, 정지와 복구를 실측한다. 두봇 인수와 TB3 실주행은 파트 B와 함께 확인한다.

[로컬 회귀 결과](../../../logs/dev/field-1218-oDZ3WDuz/REPORT.md)는 `dev_test`로 분리했다. 공식 기준 실험은 생성하지 않았다.
