# 05. Gate별 통합 체크리스트(DoD), Plan B 및 실물 안전 수칙

> **확정 일자**: 2026-12-11 (`DEC-011` · `DEC-012` 감사 반영)  
> **목적**: 초단기 16일(12/9~12/24) 일정에서 단계별 완료 기준(DoD), 지연 시 비상 축소선(Plan B), 실물 안전 및 하드웨어 동결 수칙을 고정한다.

---

## 1. Gate 1 ~ Gate 4 통과 기준 (Definition of Done)

각 Gate의 모든 체크 항목이 충족되어야 다음 단계로 진입한다.

### Gate 1 — 인터페이스 동결 및 기구 출력 착수 (`12/11` 밤)
- [ ] **인터페이스 동결**: `bearing_interfaces` 패키지 내 `.srv`/`.action` 파일 및 공용 `config.yaml` 커밋 (`main` 반영)
- [ ] **환경 고정 확인**: 양쪽 PC(및 RPi)에서 `Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic 11.10.2` 빌드 확인
- [ ] **Onshape 설계 & Meter `.stl` Export**:
  - 6구 포켓형 트레이 (2~3개 출력 착수 — SO-101/Dobot 기본 그리퍼 치수에 맞춘 포켓 간격 및 트레이 파지부 반영, **커스텀 핑거 팁 미사용**)
  - TurtleBot3 상단 적재 가이드/데크 (1~2개 출력 착수)
  - 더미 베어링 (15~25개 순차 출력)
- [ ] **기준점 위치 확정**: 작업대 고정 캘리브레이션 마커(비간섭 코너) 위치, AMR 도킹 가이드 후면 벽 수직/45° 마커·정렬 가이드 위치 지정

### Gate 2 — 시뮬레이션 1차 Baseline 완주 (`12/15`)
- [ ] **Gazebo Classic 11 구동**: 작업대(**정지형** 공급 벨트 기준)·SO-101·Dobot·TurtleBot3 스폰 및 ROS 2 제어 연동 (`<collision>` 단순화, 임시 Attach/Detach 적용)
- [ ] **End-to-End 1사이클 완주**: 비전(또는 Mock) → SO-101 6구 적재(2-Slot 교대, IK/FK) → `TRAY_FULL` → **TurtleBot3 4단계 도킹(`DOCKED`)** → Dobot 상차(`TRAY_LOADED`) → `MOVING_NEXT` → 빈 트레이 복귀까지 끊김 없이 완주
- [ ] **예외/복구 검증**: `ERROR` → `RECOVERING` → 정상 복귀(`recovery_ms`, `fail_code`) 동작 확인
- [ ] **자동 로깅 검증**: `runs.csv`(15개 컬럼, `CYCLE`/`BATCH` 분리)와 `events.jsonl` 자동 생성 및 `exp_tag="baseline_sim"` 데이터 확보
- [ ] **Feature Freeze**: 이 시점 이후 **시뮬레이션 전용 신규 기능 추가 금지** (실물 전환 및 MES 연동에 집중)

### Gate 3 — 실물 단품 동작 및 경량 MES 연동 준비 (`12/20`)
- [ ] **실물 검수**: `608ZZ`(10~15개), 소형 비교 규격(5~10개), NG 테스트 샘플(2~3개 분리 표기), 3D 출력 트레이·상단 가이드 검수 완료
- [ ] **작업대 세팅 및 동결**: 상단 카메라(`Z_cam=+540mm`), 조명(디퓨저), 고정 캘리브레이션 마커, 정지형 공급 벨트, 도킹 가이드 후면 수직/45° 마커·정렬 가이드 고정
- [ ] **단품 동작 확인**:
  - 파트 A (Jetson + 컨베이어 RPi): 컨베이어 `Modbus :5020 reg[0..1]` 4-Phase 정지 공급, `D435i`+YOLO 규격/결함 판별, SO-101 정지형 픽 & 6구 IK/FK 적재 실물 티칭 확인
  - 파트 B (별도 RPi + TB3 RPi + 노트북): **Dobot** 순수 Python 시리얼 상차/복귀, Waffle Pi **4단계 도킹 루프(`twist_mux`)** 및 `DOCKED` 판정, 별도 RPi 상태 머신·Edge 로거 실물 전환 확인
- [ ] **경량 MES & 관제·진단 AI 에이전트 MVP 연동 (노트북 IT Level 3)**: `FastAPI(단일 서버) + PostgreSQL(Docker) + Vue.js`에서 `runs.csv`/`events.jsonl` Store-and-Forward 멱등 적재(노트북 DB 중단 후 재기동 복구 포함), Work Order 발행, 실시간 관제, AI 에이전트 3줄 원인 진단(API 장애 시 비블로킹·폴백 확인) 검증

### Gate 4 — 실물 통합, 개선 전후 증명 및 국소 비교 확정 (`12/23`)
- [ ] **`baseline_real` 확보**: `mode="real"` 상태에서 정지형 기준 1차 실물 기준선 측정 완료 (`logs/exp/`)
- [ ] **개선 실험(`imp1` 등) 비교 확보**: 한 번에 한 변수(트레이/가이드 `jig_ver`, 조명/캘리브레이션, AMR 정차 가이드 등)만 변경해 전후 정량 지표(`total_ms`, `handover_wait_ms`, `place_err_mm`, `dock_pos_err_mm`, `dock_yaw_err_deg`, `recovery_ms`, `fail_code`) 비교 데이터 확보 및 **MES 전후 비교 리포트·AI 에이전트 배치 요약** 검증
- [ ] **Physical AI 국소 비교 트랙 (3순위)**: `baseline_real` vs `imp1` 확보 후 여유 시 SO-101 정지형 Pick 구간 비교 데이터(`pai_pick_static`) 확보 *(정속 이동 픽 `pai_pick_moving`은 16일 범위 밖 Future Work 분리)*
- [ ] **코드·기구 수정 동결**: `12/24`은 일체의 코드·기구 수정을 금지하고 전후 비교 요약표, 로그 검증, `DECISION_LOG`/`EXPERIMENT_WORKLOG` 기반 발표·포트폴리오 정리만 수행

---

## 2. 일정 지연 시 비상 축소 기준 (Plan B — 1순위 생존선 방어)

최우선 원칙(**1순위: 끊기지 않는 상태 전이와 로그 파이프라인 완결 → 2순위: Baseline 대비 개선 전후 정량 증명 → 3순위: 부가 완성도**)에 따라 지연 발생 시 아래 기준으로 즉시 축소한다.

| 지연/리스크 상황 | 비상 축소(Plan B) 대응 기준 | 사수해야 할 핵심 지표 |
| :--- | :--- | :--- |
| **비전 조명 난반사로 스크래치(`NG`) 검출 흔들림** | 조명·디퓨저 위치를 고정한 뒤, **규격 판별(`608ZZ` vs 소형)**을 최우선 사수. 스크래치 NG는 분리 샘플 테스트에서 `VIS_GLARE_FAIL`과 실제 검출률을 정직하게 기록·분석하는 데 집중 | `part_type` 분류 정확도, `glare_pixel_ratio`, `VIS_GLARE_FAIL` |
| **실물 AMR 자율 도킹 정밀도가 기준 초과 반복** | 소프트웨어 마커 보정 튜닝에 과도하게 묶이지 않고, **물리 정렬 가이드**로 정차 오차를 흡수해 `DOCKED` → 핸드오버 흐름을 확보하고 전후(`baseline_real` vs `imp*`) 도킹 오차 개선을 정량 증명 | `dock_pos_err_mm`, `dock_yaw_err_deg`, `DOCK_TOL_EXCEED` |
| **실물 2-Slot Dobot 핸드오버가 불안정할 때** | `ERROR` → `RECOVERING` 단계에서 수동 정렬/보조 개입 후 정상 복귀(`recovery_ms` 자동 기록) 흐름을 활용해 **전체 상태 머신과 `runs.csv`/`events.jsonl` 파이프라인 완결**을 최우선 사수 | `total_ms`, `handover_wait_ms`, `recovery_ms`, `fail_code` |
| **시뮬레이션 STL/물리 접촉 문제로 Gate 2 지연** | 커스텀 STL 대신 단순 `<box>`/`<cylinder>` 프리미티브와 임시 Attach/Detach로 먼저 Gate 2를 통과하고, STL 시각 메쉬만 후속 교체 | 상태 전이 완결, `runs.csv` 스키마 검증 |
| **경량 MES(Vue.js) / AI 에이전트 개발 지연** | 현장 OT 제어와 물리 분리되어 있으므로 **PostgreSQL(Docker) 멱등 적재 + FastAPI 전후 비교 표 API + 배치 후 CLI 요약 스크립트**만 우선 확보하고, API 장애 시 Rule-based 요약으로 폴백 | `runs.csv`·`events.jsonl` SSOT 정합성, 전후 지표 비교표 |
| **Jetson Orin Nano(ARM64) 환경 세팅 지연** | **1일 하드 타임박스(`12/16 18:00`)** 적용. 기한 내 JetPack 6 + D435i RSUSB + CUDA YOLO 미통과 시 코드 수정 없이 `bearing_workcell`만 **노트북으로 즉시 폴백(4-노드 전환)** | 정지형 검사·적재 파이프라인 및 `baseline_real` 확보 |
| **Physical AI (`pai_pick_static`) 트랙 지연** | `baseline_real` vs `imp1` 전후 증명을 최우선 완결한 뒤 `12/22~23` 여유 시에만 정지형 픽 비교(`pai_pick_static`) 수행 *(정속 이동 픽 `pai_pick_moving` 및 손목 카메라는 16일 범위 밖 Future Work로 확정 분리)* | `baseline_real` vs `imp*` 전후 비교, `JIG_GRASP_FAIL`·`step_ms` 비교 기록 |

---

## 2.5 필수 검증 체크리스트 (Mock E2E · 장애 주입 · 5-노드 네트워크)

1. **Mock 모드 선행 검증 (`12/12` — Gazebo 전 로직 완결)**:
   - `mode="mock"` 상태에서 6구 2-Slot 교대 + `WAIT_AVAILABLE_SLOT` + Dobot/TB3 핸드오버 + `runs.csv`(15컬럼)·`events.jsonl` 생성 통과.
2. **장애 주입 테스트 (Gate 3 통과 필수)**:
   - 5종 `fail_code`(`VIS_GLARE_FAIL`, `JIG_GRASP_FAIL`, `CAL_MARKER_MISS`, `DOCK_TOL_EXCEED`, `COM_TIMEOUT`) 각각 강제 주입 → `ERROR → RECOVERING` 정상 복귀 및 `recovery_ms` 기록 확인.
   - **IT/OT 단절 복구 검증**: 배치 진행 중 ①노트북 PostgreSQL 컨테이너 `docker stop` → ③RPi OT 셀 무중단 지속 확인 → `docker start` 후 `log_shipper` 재동기화 시 `runs`/`events` 행 수 `runs.csv`/`events.jsonl`과 100% 일치(유실 0 · 중복 0) 확인.
   - **AI 에이전트 장애 폴백 검증**: `GMS_API_KEY=""` 상태에서 `/api/agent/diagnose` 호출 → `5000ms` 이내 Rule-based 3줄 요약 반환 및 OT 루프 지연 0ms 확인.
3. **5-노드 네트워크 · DDS · 시간 동기화 체크**:
   - 전 노드 고정 IP(`192.168.50.10/20/30/40/50`), `ROS_DOMAIN_ID=42`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` + `cyclonedds.xml` 유니캐스트 통일.
   - ③ 별도 RPi를 OT 내부 Fallback `chrony` 서버(`local stratum 10` + `fake-hwclock` 또는 DS3231 RTC)로 구성해 ① 노트북 OFF 재부팅 시에도 ②·④·⑤ 시각 동기화(`year >= 2026`) 유지.

---

## 3. 실물 통합(`12/16~12/23`) 안전 및 하드웨어 동결 수칙

1. **하드웨어 동결 구역 (Do-Not-Touch)**
   * `12/16~12/20` 세팅 완료 후 **상단 카메라, 조명 디퓨저, 작업대 고정 캘리브레이션 마커, 도킹 가이드 후면 수직/45° 마커**는 임의로 움직이지 않는다.
   * 불가피하게 위치가 틀어졌을 경우 즉시 상대방에게 알리고 재캘리브레이션 후 `EXPERIMENT_WORKLOG.md`에 기록한다.
2. **이중 로봇 암(SO-101 · Dobot) 충돌 방지 및 안전 수칙**
   * 작업대에 SO-101 작업 반경과 Dobot 핸드오버 반경을 마스킹 테이프로 표시해 간섭 구역을 시각화한다.
   * 실물 로봇 구동 전 반드시 **E-Stop(비상 정지) 위치 확인 및 구두 콜아웃**을 실시한다.
   * 모든 실물 로봇 속도·가속도 상한은 `config.yaml` 값을 준수하며, 첫 테스트는 저속 모드로 검증한다.
3. **장비 점유 스케줄링**
   * 실물 장비 세트가 1대이므로 `12/16~12/23` 기간에는 `비전/암 티칭(A)` · `AMR/RPi 연동(B)` · `통합 실험(공동)` 시간대를 노션 대시보드에 짧게 공유해 대기 시간을 줄인다.
