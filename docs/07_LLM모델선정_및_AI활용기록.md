# 07. LLM 모델 선정 방법론 및 AI 활용 기록장

> **확정 일자**: 2026-12-11  
> **목적**: ① 경량 MES **관제·진단 AI 에이전트(Read-Only Tool-Calling, 제어 개입 `0%`)**의 **SSAFY GMS 프록시 기준 용도별 모델 선정 방법론**을 명문화하고, ② 프로젝트 전 과정(시작 전 → 진행 중 → 마무리)의 **AI 활용 프롬프트·결과 및 전후 비교**를 발표·포트폴리오용으로 누적 기록한다.

---

## 1. 관제·진단 AI 에이전트 모델 선정 방법론 (SSAFY GMS 프록시 기준)

### 1.1 핵심 원칙 — 하이브리드 파이프라인(Single-Shot JSON + ReAct) & 용도별 모델 분리
우리 **관제·진단 AI 에이전트**는 단순 자유 응답이 아니라 DB·OT 인메모리 원천 데이터(`Time Capsule` 링 버퍼 + `incident_resolutions` Living KB + 4구역 `Attention Score` + `Loss Pareto`)만을 근거로 동작하며, **워크로드 특성에 맞춰 파이프라인과 모델을 이원화**한다.

1. **파이프라인 최적화 (Single-Shot Grounded JSON vs ReAct Tool-Calling)**:
   * **Single-Shot Grounded JSON (`diagnose`, `health-brief`, `report`)**: 요청 시점에 서버가 DB/링버퍼 근거를 이미 정확히 조립할 수 있으므로 LLM Tool-Calling 왕복(2~3 RTT)을 제거하고 단일 JSON 스키마 호출(`responseMimeType: application/json` / `json_object`)로 지연을 `~1.5~2.9s`로 단축한다.
   * **ReAct Tool-Calling (`query`)**: 사용자 자연어 질의는 의도가 가변적이므로 읽기 전용 도구 5종(`get_recent_events`, `query_metrics_compare`, `get_recovery_sop`, `query_runs_summary`, `get_cell_health_brief`) 자율 조합 루프를 유지한다.
2. **제어 비개입 & 폴백 가드레일**: 모든 경로는 읽기 전용(`0%` OT 제어)이며, 응답 타임아웃(`5000ms`) 또는 API 오류 시 즉시 **Rule-based 요약**으로 폴백한다.

| 워크로드 | 호출 파이프라인 | 최우선 선정 기준 |
| :--- | :--- | :--- |
| **트랙 A: `diagnose`** (`POST /api/agent/diagnose`) | Single-Shot Grounded JSON (`Time Capsule` + `Living KB` + SOP) | **초저지연(`<2000ms`) · JSON 스키마 100% · 원인 무환각 · 최저 크레딧** |
| **트랙 B: `health-brief` · `report` · `query`** | `health-brief`/`report`: Single-Shot JSON·MD / `query`: ReAct 5-Tool | **수치 무환각 100% · 전 케이스 `5000ms` SLA 준수 · 장기 운영 크레딧 가성비** |

---

### 1.2 시니어 AI 에이전트 엔지니어 5축 평가 기준 (Senior Rubric & Hard Gates)

SSAFY GMS 총 할당 크레딧(`30,000 Credit`) 한도와 운영 타임아웃(`AGENT_TIMEOUT_MS=5000ms`)을 동시 만족하기 위해 가중 점수(`100점`) + **통과 필수 조건(Hard Gate)**을 수립했다 (`mes_app/backend/scripts/benchmark_llm.py`).

* **가중치 (100점 만점)**:
  1. **수치 무환각 / 원인 정확도 (`30%`)**: 원본 DB/OT 수치(`dock_pos_err_mm`, `attention_scores`, `fail_code` 등)를 창작 없이 정확히 인용한 비율
  2. **엄격한 JSON/형식 준수 (`20%`)**: `summary_lines`/`brief_lines`/`top_priority_zone` 등 UI 바인딩 스키마 100% 준수율
  3. **SLA 대비 응답 속도 (`20%`)**: Track A `<2000ms`, Track B Single-Shot `<3500ms` / ReAct `<5000ms`
  4. **크레딧 가성비 (`20%`)**: GMS 공시 1회당 과금 크레딧(`1 C` = 100점 ~ `30 C` = 10점, `100회 기준 소비량` 산출)
  5. **맥락/도구 활용도 (`10%`)**: `Time Capsule` 인과 bullet 생성률(A) · ReAct Tool 호출 적정성(B)
* **Hard Gate (미충족 시 1순위 탈락)**: `live_ok = 100%` AND `schema_pct >= 95%` AND **운영 타임아웃 상한(`max_ms <= 5000ms`) 전 케이스 준수**

### 1.3 모델 비교 평가 결과표 (2026-12-19 SSAFY GMS v2 시니어 루브릭 실측)

#### [참고] v1 초기 벤치마크 (ReAct 전용 구조 · Single-Shot 분리 전)
* Single-Shot 분리 전에는 Track B Tool-Calling 왕복으로 `gpt-4o-mini`(`5435.2ms`)·`gpt-4.1-mini`(`5414.8ms`)가 `5s` SLA를 초과해 고비용 모델 `gemini-2.5-flash`(`30 C`, `2098.5ms`)만 통과했다. 이를 **Single-Shot + ReAct 하이브리드**로 개편한 뒤 저비용 신규군(`gemini-3.1-flash-lite`, `gpt-5.4-nano`)까지 포함해 재평가했다.

#### 트랙 A — `diagnose` Single-Shot JSON (5모델 × 6케이스, Hard Gate: `max/avg < 5s`, `100% live`)
| 후보 모델 | 1회 비용 (`100회`) | Live | 원인 정확도 | JSON 스키마 | 평균 응답시간 | Hard Gate | **시니어 종합점수** | 비고 / 채택 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **`gemini-2.5-flash-lite`** | **`1 C` (`100 C`)** | **`6/6`** | **`100.0%`** | **`100.0%`** | **`1620.8ms`** | **PASS** | **`95.9`** | **속도·비용 모두 압도적 1위 → 최종 채택** |
| `gemini-3.1-flash-lite` | `4 C` (`400 C`) | `6/6` | `100.0%` | `100.0%` | `2147.2ms` | PASS | `90.4` | 2위 (Track A 용도 대비 비용 4배) |
| `gpt-4.1-mini` | `4 C` (`400 C`) | `6/6` | `100.0%` | `100.0%` | `3028.2ms` | PASS | `84.5` | 안정적이나 Gemini 대비 ~1.9배 지연 |
| `gpt-5.4-nano` | `4 C` (`400 C`) | `6/6` | `100.0%` | `100.0%` | `3187.5ms` | PASS | `83.4` | 지연 `3.19s`·비용 4배 |
| `gpt-4o-mini` | `2 C` (`200 C`) | `6/6` | `100.0%` | `100.0%` | `3565.0ms` | PASS | `82.3` | 비용 우수하나 `2.5-flash-lite` 대비 2.2배 지연 |

#### 트랙 B — `health-brief` · `report` (Single-Shot) + `query` (ReAct) (5모델 × 5케이스, Hard Gate: `max_ms <= 5000ms`)
| 후보 모델 | 1회 비용 (`100회`) | Live | 수치 일치율 | 스키마 | 5s SLA 준수 (`max_ms`) | Single/ReAct 평균 | Hard Gate | **시니어 종합점수** | 비고 / 채택 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **`gemini-3.1-flash-lite`** | **`4 C` (`400 C`)** | **`5/5`** | **`100.0%`** | **`100.0%`** | **`100%` (`2965ms`)** | `2468 / 1873ms` | **PASS** | **`96.6`** | **1위: `2.5-flash` 대비 비용 86.7% 절감(7.5배) + 전건 3s 내 완료 → 최종 재선정** |
| `gemini-2.5-flash` *(기존)* | `30 C` (`3000 C`) | `5/5` | `100.0%` | `100.0%` | `100%` (`3704ms`) | `2294 / 1331ms` | PASS | `81.0` | 최고속이나 `30 C` 과금(`30,000 C` 기준 1,000회 상한)으로 가성비 열위 |
| `gpt-4o-mini` | `2 C` (`200 C`) | `5/5` | `100.0%` | `100.0%` | `80%` (`8948ms`) | `5709 / 2289ms` | **FAIL** | `91.9` | `report` 마크다운 생성 `8.95s`로 운영 `5s` 타임아웃 초과 |
| `gemini-2.5-flash-lite` | `1 C` (`100 C`) | `4/5` | `80.0%` | `80.0%` | `80%` (`5006ms`) | `3012 / 2054ms` | **FAIL** | `82.6` | 복합 JSON/툴 1건 누락·`5s` 경계 초과 |
| `gpt-4.1-mini` | `4 C` (`400 C`) | `4/5` | `80.0%` | `80.0%` | `60%` (`15577ms`) | `7545 / 3720ms` | **FAIL** | `76.4` | `report` 최대 `15.6s`로 타임아웃 실패 |

* **최종 모델 재선정 결론 *(2026-12-19 아키텍처 + 시니어 루브릭 확정)***:
  * **Track A (`LLM_MODEL_TRACK_A`)**: **`gemini-2.5-flash-lite`** (`1 C`, `1620.8ms`, 루브릭 **`95.9점`**) 유지
  * **Track B (`LLM_MODEL_TRACK_B`)**: `gemini-2.5-flash` (`30 C`) → **`gemini-3.1-flash-lite`** (`4 C`, `2230.0ms`, `max 2965ms < 5s`, 루브릭 **`96.6점`**)로 재선정. 파이프라인을 Single-Shot JSON + ReAct로 분리한 덕분에 **`100%` `5000ms` SLA와 무환각을 유지하면서도 Track B API 크레딧 소모를 `3,000 C → 400 C`(100회 기준 `-86.7%`)로 절감**했다. (`gpt-5.4-nano` 4C 별도 확인 시에도 `report=12.8s`로 SLA 초과 확인.)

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

### [단계: 진행 중] [2026-12-19] [담당: 파트 B] SSAFY GMS 실측 벤치마크 & 현장형 Read-Only 관제 에이전트 4종 고도화 (`DEC-050`)
- **사용 에이전트**: Antigravity (파트 B)
- **프롬프트 요약**:
  - SSAFY GMS 실 카탈로그·가이드 기준으로 OpenAI + Gemini 멀티프로바이더 에이전트를 구현·실측해 최적 2모델을 확정하고, 실제 생산 현장에서 설비/생산기술 엔지니어가 바로 활용할 수 있는 Read-Only 관제 서비스로 고도화해 줘.
- **결과 요약**:
  - Gemini `v1beta :generateContent` (`x-goog-api-key`) Tool-Calling 구현 후 `benchmark_llm.py` 실측으로 `gemini-2.5-flash-lite`(Track A, `1478.3ms`) · `gemini-2.5-flash`(Track B, `2098.5ms`) 확정
  - 선제 병목·드리프트 진단(`POST /api/agent/health-brief` · `get_cell_health_brief`), 진단 시 실시간 `interrupted_slots`/`recurring_count` 연동, Vue UI `GMS Live`·Tool·DB 근거 뷰어·프리셋 질문 4종·리포트 `.md` 내보내기 구현 및 전 엔드포인트 라이브 검증(`fallback=False`) 완료
- **Before → After (전후 비교)**:
  - **Before**: OpenAI Bearer 클라이언트 단일 지원으로 Gemini 호출 불가(`fallback=True`), `gpt-4o-mini`/`4.1-mini` Track B `~5.4s`로 SLA(`5s`) 초과, UI에 호출 근거/선제 병목 분석 부재
  - **After**: Track A/B 모두 `~1.5~2.6s` 내 `5000ms` SLA 충족(`100%` 무환각), 사후 장애 대응뿐 아니라 2-Slot 대기·도킹 드리프트 선제 브리핑까지 완비
- **캡처/증빙 경로**: `mes_app/`, `docs/07_LLM모델선정_및_AI활용기록.md` 1.3절, `docs/logs/DECISION_LOG.md` (`DEC-050`)

### [단계: 진행 중] [2026-12-19] [담당: 파트 B] 상용 MES 코파일럿 수준 현장형 4대 AI 고도화 및 시니어 5축 루브릭 기반 모델 재선정 (`DEC-051`)
- **사용 에이전트**: Antigravity (파트 B)
- **프롬프트 요약**:
  - Siemens Senseye·InOrbit·Tulip·MS Factory Operations Agent 상용 레퍼런스를 참고해 4구역 Attention Score·Time Capsule·Living KB·Loss Pareto & SOP 개정 리포트 파이프라인을 구현하고, 에이전트 개발 시니어 관점의 품질/가성비 평가 기준으로 Track A/B 모델을 재선정해 줘.
- **결과 요약**:
  - `analytics.py`/`schema.py`/`telemetry.py`/`main.py`/`agent.py`/`cycle_fsm.py`/`App.vue`: 4구역 Attention Score(`0~100`), PG+링버퍼 결합 Time Capsule, `incident_resolutions` Living KB(복구 배너 액션 태그 연동), Loss Pareto + SOP 개정 권고 리포트, **Single-Shot Grounded JSON(`diagnose`/`health-brief`/`report`) + ReAct(`query`)** 이원화 완성
  - `benchmark_llm.py` 시니어 5축 루브릭 실측: Track A `gemini-2.5-flash-lite` (`1 C`, `95.9점`) 유지, Track B `gemini-3.1-flash-lite` (`4 C`, `max 2965ms < 5s`, **`96.6점`**) 재선정으로 `gemini-2.5-flash` (`30 C`, `81.0점`) 대비 **비용 86.7% 절감** 달성
- **Before → After (전후 비교)**:
  - **Before**: 4개 엔드포인트 모두 다중 Tool-Calling 왕복 구조, 복구 조치 이력·SOP 개정 누적 DB 부재, Track B가 고비용(`30 C`) `gemini-2.5-flash`에 의존
  - **After**: Single-Shot JSON 전환으로 구조화 응답 + 4구역 히트맵/Time Capsule/Living KB/Pareto 완비 및 Track B 크레딧 **7.5배 절감(`30 C → 4 C`)**
- **캡처/증빙 경로**: `mes_app/`, `docs/07_LLM모델선정_및_AI활용기록.md` 1.2~1.3절, `docs/logs/DECISION_LOG.md` (`DEC-051`)

### [단계: 완료] [2026-12-23] [담당: 파트 B] 5-노드 실물 최종 통합 · 커플드 도킹 보정 · UDP 텔레메트리 · 발표 자산 확보
- **사용 에이전트**: Antigravity (파트 B)
- **프롬프트 요약**:
  - `HANDOFF_20261223.md` 절차에 따라 SO-101 `NG_ZONE` 티칭·상공 검증, TB3→Dobot 강체 주차 오차 보정 및 커플드 워터마크 재보정, 파트 A 대시보드용 비블로킹 UDP JSON 텔레메트리(5종), `6/6` 만재 원테이크·`NG_ZONE` 3종·`NO_PART` 발표 영상 촬영 및 공식 `logs/exp/` 박제를 완수해 줘.
- **결과 요약**:
  - `so101_ng_router.py`/`so101_run_pocket.py`/`so101_teach_real.json`: `NG_ZONE` 실물 티칭(`wrist_roll=2013` 유지) + 상공 검증 `0.42mm` + 양방향 엔코더 인터록(`Dobot Y<=-140mm` · `SO-101 pan<=1120`) 전건 통과
  - `dobot_dock_comp.py`/`precision_dock_core.py`/`dobot_teach_real.yaml`/`today_imp1_20261222.py`: PnP yaw 레버암 노이즈 진폭을 잡기 위해 `lever_gain=0.0` 및 커플드 워터마크(`[12.51, 210.50, 131.43] ↔ [198.69mm, -3.10mm, -1.19°]`) 확정
  - `demo_full_6slot_final`(`int5_20261223_095135`): `6/6` 만재 원테이크 완주(`dock_pos_err_mm=2.24mm, dock_yaw_err_deg=0.05°, 252,306ms, fail_code=NONE`)
  - `demo_ng_clips`: 동적 2D 비전 오프셋(`dx=-6.74~-8.18mm`)으로 `608ZZ`(`od=22.19mm`, `0.68/1.00mm`) · `606ZZ`(`od=17.25mm`, `0.78/0.31mm`) · `607ZZ NG`(`p_defect=1.0000`, `1.26/0.81mm`) + `NO_PART` 0회 구동 완주
  - Read-Only MES AI 진단(`/api/agent/diagnose` `CAL_MARKER_MISS`) 라이브 GMS 응답(3줄 진단 + 타임라인 + Living KB 과거 사례 힌트) 확인
- **Before → After (전후 비교)**:
  - **Before**: `NG_ZONE` 고정 `CONV_PICK`으로 편위 정지 시 `~9mm` 파지 미스, `lever_gain=1.0`으로 PnP 노이즈 증폭, `demo_baseline` 도킹 오차 `8.60mm / 2.51°`, `LiveState.snapshot()` `"running"` 누락으로 MES 복귀 버튼 비활성화
  - **After**: 동적 2D 보정 `NG_ZONE` 3/3 픽 `0.68~1.26mm` · 투하 `0.31~1.00mm`, `demo_full_6slot_final` 도킹 **`2.24mm / 0.05°`** (`-74% / -98%`), `tb3` 상대 `odom` 포함 5종 UDP JSON 중계 완비
- **캡처/증빙 경로**: `logs/exp/imp1_dock_comp/`, `logs/exp/demo_full_6slot/`, `logs/exp/demo_full_6slot_final/`, `logs/exp/demo_ng_clips/`, `docs/logs/EXPERIMENT_WORKLOG.md`, `docs/05_Gate별_통합체크리스트.md`
