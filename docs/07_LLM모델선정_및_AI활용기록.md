# 07. LLM 모델 선정 방법론 및 AI 활용 기록장

> **확정 일자**: 2026-12-11  
> **목적**: ① 경량 MES **관제·진단 AI 에이전트(Read-Only Tool-Calling, 제어 개입 `0%`)**의 **SSAFY GMS 프록시 기준 용도별 모델 선정 방법론**을 명문화하고, ② 프로젝트 전 과정(시작 전 → 진행 중 → 마무리)의 **AI 활용 프롬프트·결과 및 전후 비교**를 발표·포트폴리오용으로 누적 기록한다.

---

## 1. 관제·진단 AI 에이전트 모델 선정 방법론 (SSAFY GMS 프록시 기준)

### 1.1 핵심 원칙 — Read-Only Tool-Calling & 용도별 최적 모델 분리 전략
우리 **관제·진단 AI 에이전트**는 단순 텍스트 요약이 아니라 허용된 읽기 전용 도구(`get_recent_events`, `query_metrics_compare`, `get_recovery_sop`)를 자율 조합 호출하며, 호출 빈도와 요구 품질이 다른 **두 가지 워크로드**로 나뉜다. 모든 요청에 단일 고비용 모델을 쓰지 않고, 실제 `events.jsonl`·`runs.csv` 샘플 케이스로 후보 모델을 정량 비교해 용도별 최적 모델을 선정한다.

* **제어 비개입 & 폴백 가드레일**: 어떤 모델이든 읽기 전용 도구만 허용되며 응답 타임아웃(`5000ms`) 또는 API 오류 발생 시 즉시 **Rule-based 템플릿 요약**으로 폴백해, 현장 OT(별도 RPi·Jetson·컨베이어·TB3)에는 `0%` 영향을 준다.

| 워크로드 | 호출 특성 | 최우선 선정 기준 |
| :--- | :--- | :--- |
| **트랙 A: 이상 원인 3줄 진단 & 복구 가이드**<br>(`POST /api/agent/diagnose`) | `fail_code` 발생 시 즉시 호출 (실시간성 중요, Tool 호출 1~2회) | **빠른 응답 속도(`latency`) · Tool 호출 정확도 · 3줄 형식 준수 · 낮은 크레딧** |
| **트랙 B: MES 자연어 로그 조회 & 배치 실험 리포트**<br>(`POST /api/agent/query`, `/report`) | 배치 종료 후 또는 관리자 질의 시 간헐 호출 (정확한 수치 인용 중요) | **수치 환각(Hallucination) `0%` · 다중 Tool 조합 및 전후 비교 해석 정밀도** |

---

### 1.2 후보 모델 및 평가 설계 (SSAFY GMS 프록시)

* **후보 모델군 (SSAFY GMS 제공 기준)**:
  * **경량/고속군 (트랙 A 중심)**: `gpt-4.1-nano`, `gpt-4o-mini`, `gpt-5-nano`, `gemini-2.5-flash-lite`
  * **정밀/분석군 (트랙 B 중심)**: `gpt-4o-mini`, `gpt-4.1-mini`, `gemini-2.5-flash`, `claude-haiku` *(실제 GMS 가용 모델 리스트 확인 후 확정)*
* **평가 데이터셋 (실제 로그 기반 고정 벤치마크 — Gate 2 `baseline_sim` 직후 구축)**:
  * **트랙 A 테스트 케이스 (`6종 × 2케이스 = 12건`)**: `VIS_GLARE_FAIL`, `JIG_GRASP_FAIL`, `CAL_MARKER_MISS`, `DOCK_TOL_EXCEED`, `COM_TIMEOUT` 및 복합 연쇄 장애 직전 `events.jsonl` 10줄 타임라인 입력
  * **트랙 B 테스트 케이스 (`8건`)**: `exp_tag`별 평균 `total_ms`·`handover_wait_ms` 비교, 최대 `dock_pos_err_mm` 원인 run 추적, `Baseline` vs `imp1` 개선율(%) 계산 및 1페이지 리포트 초안 생성
* **정량 평가 지표**:
  1. **정확도 / 수치 일치율 (%)**: 실제 `runs.csv`/`events.jsonl` 원본 수치와 `fail_code` 근본 원인을 환각 없이 정확히 지목한 비율
  2. **형식 준수율 (%)**: 트랙 A의 경우 3줄 이내(원인/근거/작업자 조치) JSON/텍스트 스키마 준수 여부
  3. **평균 응답 시간 (`ms`)**: `timeouts_ms.llm_copilot (5000ms)` 이내 안정 응답 여부
  4. **크레딧 비용 (`Credit / 100 calls`)**: SSAFY GMS 크레딧 효율

### 1.3 모델 비교 평가 결과표 (Gate 3 실측 후 기입)

#### 트랙 A — 이상 원인 3줄 진단 (`POST /api/agent/diagnose`)
| 후보 모델 | 원인·Tool 정확도 (%) | 3줄 형식 준수 (%) | 평균 응답시간 (s) | 크레딧 (C) | 비고 / 채택 여부 |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `gpt-4.1-nano` | *TBD* | *TBD* | *TBD* | *TBD* | |
| `gpt-4o-mini` | *TBD* | *TBD* | *TBD* | *TBD* | |
| `gemini-2.5-flash-lite` | *TBD* | *TBD* | *TBD* | *TBD* | |
| `gpt-4.1-mini` | *TBD* | *TBD* | *TBD* | *TBD* | |

#### 트랙 B — 자연어 로그 조회 & 배치 리포트 (`POST /api/agent/query`, `/report`)
| 후보 모델 | 수치 무환각률 (%) | 인사이트/요약 품질 (5점) | 평균 응답시간 (s) | 크레딧 (C) | 비고 / 채택 여부 |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `gpt-4o-mini` | *TBD* | *TBD* | *TBD* | *TBD* | |
| `gpt-4.1-mini` | *TBD* | *TBD* | *TBD* | *TBD* | |
| `gemini-2.5-flash` | *TBD* | *TBD* | *TBD* | *TBD* | |
| `claude-haiku` | *TBD* | *TBD* | *TBD* | *TBD* | |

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
  2. 경량 MES(`FastAPI + PostgreSQL + Vue.js`), 제어 개입 `0%` LLM 코파일럿, SO-101 하이브리드 제어(Place IK/FK · Pick만 Physical AI 국소 비교), AMR 4단계 도킹, 실공정 지속가능성(Edge Store-and-Forward + PostgreSQL 멱등 복구)을 기존 스펙과 충돌 없이 반영하고 Gate 1 문서화를 완료해 줘.
- **결과 요약**:
  - 루트 `AGENTS.md` 및 `docs/00~07` 완전 통합(기존 노션 PDF 5종 이관, 충돌 제거)
  - `DEC-001`~`DEC-009` 의사결정 근거 기록 및 `.github/workflows/pr_guard.yml`(소유권 경계·금지 파일·LF 줄바꿈·Gazebo Classic 11 호환성 자동 검사) 구축
  - ROS 2 `.srv`/`.action` 4종, Modbus TCP 레지스터/코일 맵, PostgreSQL 파티셔닝·멱등 적재 DDL, FastAPI REST/SSE 계약, `config.yaml` 전체 키 선동결 완료
- **Before → After (전후 비교)**:
  - **Before**: 바이너리 노션 PDF 5종에 흩어진 초안, 로봇 역할·그리퍼 충돌, DB 장애 복구/실공정 지속가능성 미고려, 에이전트별 임의 구현 위험 존재
  - **After**: 단일 텍스트 SSOT(`AGENTS.md` + `docs/00~07`)와 자동화된 `pr_guard` 경계 검사를 확보해 두 에이전트가 동일한 계약(`runs.csv` 15컬럼, `fail_code` 6종, `bearing_interfaces`)으로 병렬 구현 가능
- **캡처/증빙 경로**: 커밋 `4c2ae36`, `f6f6cc5` 및 `docs/logs/DECISION_LOG.md`

---

*(※ 이후 **진행 중(기능 구현 · 트러블슈팅 · 안전 복구 · UI 개선)** 및 **마무리(전체 코드 기준 문서/로직 정리)** 사례는 작업 완료 시 이 아래에 계속 추가한다.)*
