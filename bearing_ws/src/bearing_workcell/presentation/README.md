# 발표 자료 모음 · AI 구현과 프롬프트

「관통PJT AI 구현 안내」 기준에 맞는 자료를 `feat/a-v3-field-validation` 브랜치(12/23 `main` 병합 반영, 코드 기준 `3148d02`)에서 모았다. 원본은 옮기지 않았고, 수치마다 출처를 적었다.

발표 PPT와 대본은 [deck/HANDOFF.md](deck/HANDOFF.md)에서 이어서 작업한다.

## 안내 기준과 자료

| 안내 기준 | 우리 자료 | 상태 |
|---|---|---|
| 임베디드: 젯슨에 AI 적용 | [1. 베어링 불량 검사](1_VISION.md) · Jetson에서 YOLOv8s-cls 실행 | 실물 확인 |
| 데이터 수집·분석에 AI 활용 | [1. 베어링 불량 검사](1_VISION.md) 합성 불량 데이터, [2. 집기 학습](2_PICK_LEARNING.md) 시연 데이터 | 1은 실물, 2는 시뮬레이션 |
| 생성형 AI로 논리·데이터 구성 | [3. 장애 진단 에이전트](3_AGENT.md) · SSAFY GMS | 모델 비교 실측 |
| 주요 코드 캡처 | [captures/](captures) `code_*.png` 6장 | 있음 |
| 프롬프트 캡처 | [captures/](captures) `prompt_*.png` 4장, [4. 개발에 쓴 프롬프트](4_PROMPTS.md) | 대화 화면 캡처는 직접 찍어야 함 |

## 발표에서 바로 쓸 숫자

| 항목 | 전 | 후 | 조건 |
|---|---|---|---|
| 젯슨 검사 시간 (`/cell/inspect`) | 906 ms | 107 ms | 전은 빈 벨트 1회, 후는 607ZZ 5회 평균. 카메라를 계속 열어 둔 효과가 포함됨 |
| 깨끗한 607ZZ의 불량 확률 | 평균 0.573 (정상 판정 2/5) | 평균 0.022 (10/10) | 젯슨 실물, YOLO v2 → v3 |
| 표면 불량 검출 | 14/16 | 15/16 | 네임펜으로 표시한 607ZZ, v1 → v3 |
| 시뮬레이션 집기 성공 | 20/30 | 25/30 | 기구학 → 모방학습+강화학습 |
| 진단 에이전트 비용 | 30 크레딧/회 | 4 크레딧/회 | 트랙 B 모델 교체, 5초 제한 준수 |

## 장면 사진

| 파일 | 내용 |
|---|---|
| [system_architecture.png](captures/system_architecture.png) | 12/23 최종 실행 기준 시스템 구성도 (원본 [system_architecture.html](system_architecture.html)) |
| [photo_cell.jpg](captures/photo_cell.jpg) | 실물 작업대 (12/23) |
| [result_608_ng.jpg](captures/result_608_ng.jpg) | 젯슨 판정: 608ZZ, 외경 22.19 mm, 규격이 달라 NG |
| [result_607_defect_ng.jpg](captures/result_607_defect_ng.jpg) | 젯슨 판정: 607ZZ, 외경 19.00 mm, 불량 확률 1.00으로 NG |
| [result_live_twin.jpg](captures/result_live_twin.jpg) | 실물 신호로 움직이는 Gazebo와 RoboDK (12/23 09:32) |
| [result_pick_learning.png](captures/result_pick_learning.png) | 집기 학습 결과 그래프 |

## 발표할 때 조심할 것

- **집기 학습은 시뮬레이션 결과다.** 실물 SO-101은 학습 모델이 아니라 기구학(IK)으로 움직인다.
- **불량 표본은 네임펜 표시다.** 실제 흠집이나 마모에 대한 성능은 측정하지 않았다.
- **불량 검출 16건은 완전히 새로운 시험이 아니다.** v1이 놓친 2건을 보고 합성 데이터를 고친 뒤 같은 16건으로 다시 쟀다.
- **12/23 09:30~09:51의 `607ZZ OK` 신호에는 외경과 불량 확률이 없다**(`od_mm` 0, `p_defect` 없음). 모델 결과 화면으로 쓰지 않는다. `result_live_twin.jpg`의 검사 칸도 이 신호다.
- **도킹 "8.60 mm → 2.24 mm"는 쓰지 않는다.** `demo_baseline`(8.60 mm)과 `demo_imp1`(2.45 mm)은 AI 에이전트를 시험하려고 `mes_app/backend/scripts/seed_agent_scenarios.py`에 써 넣은 가상 값이다(`mode=sim`). 대신 작업 로그의 실측값을 쓴다: 도킹 실패(12.53 mm, 30초 초과) → 제어 개선 후 5/5 성공, 평균 1.02 mm. 최종 전체 공정에서는 2.24 mm / 0.05°였다.
- **6구 만재 영상은 6개를 모두 로봇이 채운 것이 아니다.** 5개를 미리 놓고 마지막 1개를 로봇이 놓았다(`--prefill-count 5`).
- **적재 오차 1.2 mm는 쓰지 않는다.** `run_real_5node_integrated_test.py` 939행에 `place_err_mm=1.20`으로 고정되어 있어 매번 잰 값이 아니다.
- **전체 공정 실행에서 YOLO가 판정했다고 말하지 않는다.** 그 프로그램은 판정을 실행할 때 입력으로 받는다. YOLO 판정은 `demo_ng_clips`(불량 분류 영상)에서 보여 준다.
- **최종 실행은 운영 노트북이 SSH로 각 장비에 명령했다.** 중앙 라즈베리파이가 ROS 2로 전체를 지휘하는 구조는 설계와 별도 시험이다. "노트북이 꺼져도 공정이 계속된다"는 최종 실행에는 맞지 않는다.
- **RoboDK의 수량은 가상이다.** 실물 신호는 TB3 출발에만 쓰인다.
- **AI 에이전트는 로봇을 제어하지 않는다.** 조회와 설명만 한다.

## 담당

| 자료 | 만든 사람 |
|---|---|
| 집기 학습, 실물 신호용 Gazebo·RoboDK 화면 | 임나경 (파트 A) |
| YOLO 불량 검사, 장애 진단 에이전트 | 강주호 (파트 B) |

## 아직 없는 것

1. **대화 화면 캡처** · Claude Code, Codex, Antigravity의 실제 화면은 직접 찍어야 한다. 어떤 대화를 찍을지는 [4_PROMPTS.md](4_PROMPTS.md)에 있다.
2. **에이전트 실행 화면** · 대시보드에서 "현재 상태 즉시 진단"을 누른 화면. 12/23 노트북 화면에서는 이 기능이 꺼져 있었다.

## 공식 실험 기록 (`logs/exp/`, 실물)

| 폴더 | 내용 |
|---|---|
| `demo_full_6slot_final` | 최종 전체 공정 1회. 도킹 2.24 mm / 0.05°, 실패 없음 |
| `demo_full_6slot` | 전체 공정 1회. 도킹 1.49 mm / 1.21° |
| `demo_ng_clips` | NG 3종 분리: 608ZZ, 606ZZ, 표면 불량 607ZZ |
| `imp1_dock_comp` | 정상 1건과 NG 3종, 두봇 위치 보정 후 반납 |
