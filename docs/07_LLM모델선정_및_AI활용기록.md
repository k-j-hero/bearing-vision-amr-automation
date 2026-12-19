# 07. LLM 모델 선정 방법론 및 AI 활용 기록장

> **확정 일자**: 2026-12-11  
> **목적**: ① 경량 MES **관제·진단 AI 에이전트(Read-Only Tool-Calling, 제어 개입 `0%`)**의 **SSAFY GMS 프록시 기준 용도별 모델 선정 방법론**을 명문화하고, ② 프로젝트 전 과정(시작 전 → 진행 중 → 마무리)의 **AI 활용 프롬프트·결과 및 전후 비교**를 발표·포트폴리오용으로 누적 기록한다.

---

## 1. 관제·진단 AI 에이전트 모델 선정 방법론 (SSAFY GMS 프록시 기준)

### 1.1 핵심 원칙 — Read-Only Tool-Calling & 용도별 최적 모델 분리 전략
우리 **관제·진단 AI 에이전트**는 단순 텍스트 요약이 아니라 허용된 읽기 전용 도구 4종(`get_recent_events`, `query_metrics_compare`, `get_recovery_sop`, `query_runs_summary`)을 자율 조합 호출하며, 호출 빈도와 요구 품질이 다른 **두 가지 워크로드**로 나뉜다. 모든 요청에 단일 고비용 모델을 쓰지 않고, 실제 `events.jsonl`·`runs.csv` 샘플 케이스로 후보 모델을 정량 비교해 용도별 최적 2개 모델(`.env` `LLM_MODEL_TRACK_A` / `LLM_MODEL_TRACK_B`)을 선정한다.

* **제어 비개입 & 폴백 가드레일**: 어떤 모델이든 읽기 전용 도구만 허용되며 응답 타임아웃(`5000ms`) 또는 API 오류 발생 시 즉시 **Rule-based 템플릿 요약**으로 폴백해, 현장 OT(별도 RPi·Jetson·컨베이어·TB3)에는 `0%` 영향을 준다.

| 워크로드 | 호출 특성 | 최우선 선정 기준 |
| :--- | :--- | :--- |
| **트랙 A: 이상 원인 3줄 진단 & 복구 가이드**<br>(`POST /api/agent/diagnose`) | `fail_code` 발생 시 즉시 호출 (실시간성 중요, Tool 호출 1~2회) | **빠른 응답 속도(`latency`) · Tool 호출 정확도 · 3줄 형식 준수 · 낮은 크레딧** |
| **트랙 B: MES 자연어 로그 조회 & 배치 실험 리포트**<br>(`POST /api/agent/query`, `/report`) | 배치 종료 후 또는 관리자 질의 시 간헐 호출 (정확한 수치 인용 중요) | **수치 환각(Hallucination) `0%` · 다중 Tool 조합 및 전후 비교 해석 정밀도** |

---

### 1.2 후보 모델 및 평가 설계 (SSAFY GMS 프록시)

* **후보 모델군 (SSAFY GMS 제공 기준 — 트랙별 집중 3종, 최종 2개 모델 분리 채택)**:
  * **트랙 A (경량/고속군 → `LLM_MODEL_TRACK_A`)**: `gpt-4.1-nano`, `gpt-4o-mini`, `gemini-2.5-flash-lite`
  * **트랙 B (정밀/분석군 → `LLM_MODEL_TRACK_B`)**: `gpt-4o-mini`, `gpt-4.1-mini`, `gemini-2.5-flash` *(GMS 프로바이더별 Base URL `GMS_BASE_URL` / `GMS_GEMINI_BASE_URL` 가용성 사전 확인 후 확정)*
* **평가 데이터셋 (자동 벤치마크 스크립트 — Gate 2 `baseline_sim` 직후 구축)**:
  * **트랙 A 테스트 케이스 (`6건` — `fail_code`별 1건 + 복합 장애 1건)**: 각 장애 직전 `events.jsonl` `15줄` 타임라인 입력 (`window_events=15`)
  * **트랙 B 테스트 케이스 (`4건`)**: `exp_tag`별 평균 지표 비교, 최대 도킹 오차 run 추적, `Baseline` vs `imp1` 개선율(%) 계산 및 배치 요약 생성
* **정량 평가 지표**:
  1. **정확도 / 수치 일치율 (%)**: 실제 `runs.csv`/`events.jsonl` 원본 수치와 `fail_code` 근본 원인을 환각 없이 정확히 지목한 비율
  2. **형식 준수율 (%)**: 트랙 A의 경우 3줄 이내(원인/근거/작업자 조치) JSON/텍스트 스키마 준수 여부
  3. **평균 응답 시간 (`ms`)**: `timeouts_ms.llm_agent (5000ms)` 이내 안정 응답 여부
  4. **크레딧 비용 (`Credit / 100 calls`)**: SSAFY GMS 크레딧 효율

### 1.3 모델 비교 평가 결과표 (Gate 3 실측 후 기입)

#### 트랙 A — 이상 원인 3줄 진단 (`POST /api/agent/diagnose`)
| 후보 모델 | 원인·Tool 정확도 (%) | 3줄 형식 준수 (%) | 평균 응답시간 (ms) | 크레딧 (C) | 비고 / 채택 여부 |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `gpt-4.1-nano` | *TBD* | *TBD* | *TBD* | *TBD* | |
| `gpt-4o-mini` | *TBD* | *TBD* | *TBD* | *TBD* | |
| `gemini-2.5-flash-lite` | *TBD* | *TBD* | *TBD* | *TBD* | |

#### 트랙 B — 자연어 로그 조회 & 배치 리포트 (`POST /api/agent/query`, `/report`)
| 후보 모델 | 수치 무환각률 (%) | 인사이트/요약 품질 (5점) | 평균 응답시간 (ms) | 크레딧 (C) | 비고 / 채택 여부 |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `gpt-4o-mini` | *TBD* | *TBD* | *TBD* | *TBD* | |
| `gpt-4.1-mini` | *TBD* | *TBD* | *TBD* | *TBD* | |
| `gemini-2.5-flash` | *TBD* | *TBD* | *TBD* | *TBD* | |

* **최종 채택 결론 *(Gate 3 실측 완료 후 작성)***:
  * 트랙 A 채택 모델: `TBD` (사유: ...)
  * 트랙 B 채택 모델: `TBD` (사유: ...)

---

## 2. AI 활용 (프롬프트 · 결과 · 전후 비교) 누적 기록장

최종 발표의 *"AI 활용 — 프롬프트 및 결과 / AI 사용 전후 비교"* 슬라이드를 위해 **시작 전 · 진행 중 · 마무리** 단계별로 핵심 AI 협업 사례를 Append-Only로 누적 기록한다.

### 기록 템플릿 (Append-Only)
```markdown
### [단계: 시작 전 / 진행 중 / 마무리] [YYYY-MM-DD] [담당: A/B/공동] 제목
- **사용 에이전트**: Antigravity / Codex
- **프롬프트 요약**: 무엇을 어떤 제약 조건으로 요청했는가?
- **결과 요약**: 도출된 코드·설계·트러블슈팅 결과 (구체적 파일/수치)
- **Before → After (전후 비교)**: AI 활용 전 문제점/초안 vs 활용 후 개선 결과
- **캡처/증빙 경로**: (발표 슬라이드용 스크린샷 경로 또는 커밋 해시)
```

---

### [단계: 시작 전] [2026-12-10 ~ 2026-12-11] [담당: 공동(A/B)] 2인 병렬 개발 SSOT 체계 구축, 4계층 고도화 및 PR 자동 검증 도입
- **사용 에이전트**: Antigravity (파트 B) · Codex (파트 A) 공용 헌법 수립
- **프롬프트 요약**:
  1. 16일 초단기 2인 팀이 이기종 AI 에이전트(Antigravity·Codex)로 병렬 개발할 때 코드 충돌·인터페이스 드리프트·로그 오염을 막는 WBS, 아키텍처, 인터페이스, PR 가드레일을 수립해 줘.
  2. 경량 MES(`FastAPI + PostgreSQL + Vue.js`), 관제·진단 AI 에이전트(제어 개입 `0%`), SO-101 하이브리드 제어, ISA-95 5-노드 IT/OT 분리, Waffle Pi Z-높이 기구 정합 및 3축 원점 감사를 실시해 치명 결함 10건을 코딩 전 전부 해소해 줘.
- **결과 요약**:
  - 루트 `AGENTS.md` 및 `docs/00~07` 완전 통합(기존 노션 PDF 5종 이관, 충돌 제거)
  - `DEC-001`~`DEC-011` 의사결정 근거 기록 및 `.github/workflows/pr_guard.yml`(한글 경로·소유권·가중치·LF/BOM·Gazebo Classic 11 자동 검사) 구축
  - ROS 2 `bearing_interfaces` 동결 패키지 생성, Modbus 분리 맵(`:5020`/`:5021`), PostgreSQL 파티션+`DEFAULT` DDL, HTTP `log_shipper`/`workorder_bridge`, Waffle Pi 3D Z-높이(`180/200mm`) 확정 완료
- **Before → After (전후 비교)**:
  - **Before**: 바이너리 노션 PDF 5종에 흩어진 초안, 로봇 역할·그리퍼 충돌, DB 장애 복구/실공정 지속가능성 미고려, 에이전트별 임의 구현 위험 존재
  - **After**: 단일 텍스트 SSOT(`AGENTS.md` + `docs/00~07`)와 자동화된 `pr_guard` 경계 검사를 확보해 두 에이전트가 동일한 계약(`runs.csv` 15컬럼, `fail_code` 6종, `bearing_interfaces`)으로 병렬 구현 가능
- **캡처/증빙 경로**: 커밋 `4c2ae36`, `f6f6cc5`, `3a9d029` 및 `docs/logs/DECISION_LOG.md`

### [단계: 시작 전] [2026-12-11] [담당: 공동(A/B)] WBS 착수 전 87개 인터페이스·72개 기능 명세 수립 및 3축 원점 교차 감사 (`DEC-012`)
- **사용 에이전트**: Antigravity (3개 병렬 Read-Only 감사 에이전트: ICD/SSOT · ROS 2/하드웨어 장애모드 · MES/DB/WBS 준비도)
- **프롬프트 요약**:
  - 모든 REST/SSE API, ROS 2 Service/Action/Topic/TF2, Modbus, DB, AI Tool, 하드웨어 인터페이스를 완전 정의하고 구현 기능을 전수 리스팅한 뒤, 실물/Gazebo 구동 및 보고서·WBS 전환 관점에서 원점 검증해 줘.
- **결과 요약**:
  - `docs/08_전체_인터페이스_및_기능정의서.md` 확정 (87개 인터페이스 ↔ 72개 기능 고아 0건 매핑)
  - 3D/2D 좌표 재설계(마커 비간섭 코너 분리, SO-101 도달 `≤219.5mm`, Dobot `+Y` L자 컷아웃, `Z_cam=+540mm` + `solvePnP` 광선-평면 교차), Modbus 4-Phase(`reg[1]=3 DONE`), STD 4.2 복귀 도킹 실패 경로 분리, `twist_mux`, `/workcell/verify_place`, `/cell/operator_cmd`, `TOOL-04(query_runs_summary)`, `log_shipper` 멀티파일 커서·DLQ 반영
- **Before → After (전후 비교)**:
  - **Before**: ArUco 마커가 Dobot 베이스 아래 중첩, `ng_zone`이 SO-101 도달 한계(`240mm`) 밖 `403mm`, `Z_cam=400mm` RGB 시야 잘림·시차 오차 `~26mm`, 복귀 도킹 실패 시 Dobot 오출동 가능성, `TOOL-01~03`만으로 Track B 질의 환각 위험 존재
  - **After**: 모든 물리 기하·동시성·통신·DB 집계·AI Tool 결함을 코딩 전 전량 제거하고 `config.yaml`과 `docs/00~08`을 100% 단일 진실로 동기화
- **캡처/증빙 경로**: `docs/08_전체_인터페이스_및_기능정의서.md` 및 `docs/logs/DECISION_LOG.md` (`DEC-012`)

---

*(※ 이후 **진행 중(기능 구현 · 트러블슈팅 · 안전 복구 · UI 개선)** 및 **마무리(전체 코드 기준 문서/로직 정리)** 사례는 작업 완료 시 이 아래에 계속 추가한다.)*

### [단계: 진행 중] [2026-12-17] [담당: 파트 B] 경량 MES 풀 스택 구축, HMI UX 고도화 및 E-Stop 이중 적재 방지 인터록 (`DEC-045`~`047`)
- **사용 에이전트**: Antigravity (파트 B)
- **프롬프트 요약**:
  - IT/OT 완전 분리 원칙을 지키면서 `FastAPI + Docker PG16 + Vue 3` 경량 MES 풀 스택과 `log_shipper`/`mes_bridge`를 구현하고, 실사용 UX 관점에서 대시보드를 재설계하며, E-Stop 복구 이후 `ON_AMR` 슬롯 잔류 및 이중 적재 위험을 원천 차단해 줘.
- **결과 요약**:
  - `mes_app/` 전체(PG16 Range 파티션 DDL, `ON CONFLICT` 멱등 적재, SSE `state_snapshot`/`alert_fail_code`/`db_updated`, Read-Only AI Tool 4종 + Rule-based 폴백)와 2-트랙 E2E 스텝퍼·2D SVG 셀 맵·Poka-Yoke 운전 잠금 UI 구현
  - E-Stop 이후 `IN_TRANSIT_SLOT_STATES` 점유 시 신규 상차 차단 인터록과 `RESET_SLOT` / `RESUME_RETURN` 2-트랙 복구 경로 구현 (`test_mes_backend_unit.py` · `test_mes_pg_integration.py` 통과)
- **Before → After (전후 비교)**:
  - **Before**: Edge CSV/JSONL 로그만 로컬에 남고 실시간 관제·전후 비교 시각화 부재; E-Stop 해제 후 재시작 시 `SLOT_B`가 `ON_AMR`로 고착돼 1-슬롯 축소 및 TB3 이중 적재 충돌 위험 존재
  - **After**: Event-driven SSE(~250ms 반영) + PG16 0유실/0중복 영속화 + `RESET_SLOT`/`RESUME_RETURN` 명시적 안전 복구 완결
- **캡처/증빙 경로**: 커밋 `8b6bc8b`, `docs/logs/DECISION_LOG.md` (`DEC-045~047`), `docs/logs/EXPERIMENT_WORKLOG.md`

### [단계: 진행 중] [2026-12-18 ~ 2026-12-19] [담당: 파트 B] Dobot 흡착컵 `.dae` Gazebo E2E 시뮬레이션 · 실물 안전 결함 보완 & Pre-Real 패키지 (`DEC-048`)
- **사용 에이전트**: Antigravity (파트 B)
- **프롬프트 요약**:
  - Dobot 엔드이펙터를 진공 흡착컵(`.dae` 3D 메쉬 · FOV 회피 홈 포즈 · L자 작업대) + Waffle Pi 통합 Gazebo E2E로 확장하고, 월요일 실물 투입 전 코드 결함(Z 좌표계, `pydobotplus` API, 도킹 블라인드 전진, 카메라 `calibration_yaml`, 5-노드 DDS/`udev`/`chrony`)을 전수 보완해 줘.
- **결과 요약**:
  - `dobot_adapter.py`: `PyDobotPlusTransport` 로컬 Z(`table_height_abs=180mm`) 자동 변환·안전 범위 가드 및 실제 `pydobotplus 0.1.2` 시그니처(`home()`, `suck()`, `_set_queued_cmd_stop_exec()`) 수정, `dobot_teach.yaml` + `dobot_teach_cli.py`(`F-B14`) 구현
  - `precision_dock_core.py` · `aruco_dock_detector_node.py` · `tb3_cam_calibrate.py`: 마커 미검출 시 블라인드 전진 제거(정지 후 즉시 중단), `target_dx_m=0.16` 동기화, `calibration_yaml` fallback + 체커보드 캘리브 CLI(`F-B15a`) 구현
  - `config/network/`(`cyclonedds.xml`, `99-bearing-ot.rules`, `chrony_rpi_master.conf`), `tb3_nav2_real.launch.py`, `gazebo_logistics_cell.launch.py` Full E2E 옵션(`enable_orchestrator`) 구축
- **Before → After (전후 비교)**:
  - **Before**: 실물 Dobot `move_to()`에 바닥 Z(`210~270mm`) 전달·없는 메서드 호출(`AttributeError`) 위험, 마커 유실 시 벽면 블라인드 전진(`0.04 m/s`), `target_dx_m` 불일치(`0.30` vs `0.16`), 5-노드 배포 설정 부재
  - **After**: `bearing_logistics` 단위 테스트 **45/45 통과**, Gazebo E2E(`PrecisionDock` + `Dobot` 흡착컵) 1배치 완주 검증 및 월요일 실물 즉시 브링업 패키지 완비
- **캡처/증빙 경로**: `bearing_ws/src/bearing_logistics/`, `docs/logs/EXPERIMENT_WORKLOG.md`
