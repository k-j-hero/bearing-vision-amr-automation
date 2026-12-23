# 07. AI 에이전트 · LLM 모델 선정 · 독립 비전 평가 — As-Built (`2026-12-23`)

> **원본 문서**: [`docs/07_LLM모델선정_및_AI활용기록.md`](../07_LLM모델선정_및_AI활용기록.md)  
> **범위**: 프로젝트에서 **실제로 구현·검증된 AI 2축** — ① Read-Only 관제·진단 AI 에이전트(`mes_app/`) ② 비전 결함 분류 딥러닝(`[독립 비전 평가]`). *(Physical AI 로봇 행동 정책 `pai_pick_static`은 미구현 → Future Work.)*

---

## 1. Read-Only 관제·진단 AI 에이전트 (`mes_app/backend/app/agent.py`, `analytics.py`)

- **프레임워크**: LangChain 미사용 — **순수 Python** (`httpx` + `asyncio` + `AsyncOpenAI` + SQLAlchemy `read_only_session()`).
- **파이프라인 이원화 (`DEC-051`)**:
  - **Single-Shot Grounded JSON/MD** (`/diagnose`, `/health-brief`, `/report`): Python이 PG16·메모리 링버퍼(`deque(maxlen=30)`)에서 팩트를 선추출해 JSON으로 고정 후 LLM **1회 호출** (`temperature=0.1`).
  - **ReAct Read-Only Tool-Calling** (`/query`, `API-14`): 최대 **3바퀴** 루프 (`for _ in range(3):`), `"thought"` 토큰 필터링, 원천 Tool JSON 동시 반환.
- **읽기 전용 도구 5종 (DB 쓰기·로봇 제어 `0건`)**: `get_recent_events`, `query_metrics_compare`, `get_recovery_sop`, `query_runs_summary`, `get_cell_health_brief`.
- **4대 순수 Python/SQL 분석 모듈 (`analytics.py`)**:
  1. `compute_attention_scores` (`vision_light`, `so101_place`, `dobot_slot`, `tb3_docking`, `≥70 ALERT` / `≥40 WATCH` / `<40 NORMAL`)
  2. `compute_loss_pareto` (4개 손실 버킷 + `config_hint`)
  3. `extract_time_capsule` (PG `events` 최근 12건 + `TelemetryHub deque(30)` T-30초 결합)
  4. `query_living_kb` (`incident_resolutions` 과거 조치·SOP 초안 최근 3건)
- **5겹 안전장치**: ① `read_only_session()` ② `20 req/min` Rate Limit ③ `temperature=0.1` ④ `asyncio.wait_for(5s)` + `thought` 제거 ⑤ 오류/타임아웃/키 미설정 시 **`10~30ms` Rule-based 폴백**.

### SSAFY GMS 모델 선정 & SLA 실측 (`15/15 PASS`, `SLA ≤ 5,000ms`, `fallback=0`)
| 엔드포인트 / 트랙 | 최종 채택 모델 | 5축 루브릭 / 비용 | 실측 지연 (`min / p50 / max`) |
| :--- | :--- | :---: | :---: |
| **Track A: `diagnose`** | **`gemini-2.5-flash-lite`** | **`95.9점` / `1 C`** | 캐시 `p50=2~3ms`, 콜드 `max=1,870~2,331ms` |
| **Track B: `health-brief`** | **`gemini-3.1-flash-lite`** | **`96.6점` / `4 C`** *(구 `2.5-flash 30 C` 대비 **-86.7%**)* | `1,628 / 2,450 / 3,982ms` |
| **Track B: `query` (`API-14`)** | **`gemini-3.1-flash-lite`** | *(원천 JSON 동시 공개)* | `3,285 / 3,401 / 3,673ms` |
| **Track B: `report` (`API-15`)** | **`gemini-3.1-flash-lite`** | *(Pareto + Living KB SOP)* | `3,136 / 3,477 / 4,238ms` |

*(각주: Take 4 실물 시연 자체가 `fail_code=NONE` 무장애 완주였으므로 AI 진단은 시드 장애 시나리오 + PG16 원장 기준으로 검증함. AI 도입 전후 작업자 복구 시간 A/B 실험은 미실시.)*

---

## 2. 독립 비전 평가 여정 (`[독립 비전 평가]`, `eval_unseen n=200` → `eval_stopzone n=120`)

1. **역할 분리 (`DEC-065~067`)**: `OpenCV` 기하 치수(`od_mm`, 정지존 `u≈982` 고정) + `YOLOv8s-cls` 2분류(`tight_crop_for_yolo()` 필수 — `wide crop n=56`에서는 `v3 64.3%`, `v1 37.5%`로 급락).
2. **전구간 `n=200` & 라벨 자체 복구**: `manifest_original.csv` 보존 → 확률 분포로 순서 반전 감지·정정(`manifest_relabeled.csv`). `ROC-AUC`: `v1 0.9433 → v2 0.9540 → v3 0.9618`.
3. **오탐 원인 규명 (`OK_05`)**: 정상 오탐 14건 중 **`OK_05`가 `7/10` 집중** → 좌측 끝단(`u=297~330`) 원근 효과(`u<420`: `78.0%, FP=8` vs 중앙 `92.9%, FP=0`).
4. **정지존(`u=982`, `n=120`, `glare max=0.33%`) & `4-Fold GroupKFold` 결과**:

| 단계 / 모델 | Accuracy | F1 | Precision | **FPR** | **ROC-AUC** | 핵심 판정 |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `v3` 전구간 (`n=200`, `t=0.35`) | `88.0%` | `85.4%` | `83.3%` | `11.7%` | **`0.9618`** | `OK_05 7/10` 포함 |
| **`v3` 정지존 (`n=120`, `t=0.35`)** | `90.8%` | `87.9%` | **`93.0%`** | **`4.2%`** | `0.9485` | **`OK_05 7/10→0/6`** |
| **`v2` 정지존 (`n=120`, `t=0.35`)** | `92.5%` | `90.7%` | `89.8%` | `6.9%` | `0.9444` | 개체 `20/20`, `2/3` `97.5%(FP=0)` |
| **`v2+v3` ZS 앙상블 (`t=0.35`)** | `92.5%` | `90.5%` | `91.5%` | `5.6%` | **`0.9525` ★** | **최고 AUC (미학습 Zero-Shot)** |
| `v4` 전체 재학습 (`90장/fold`) | `88.3%` | `85.1%` | `87.0%` | `8.3%` | `0.9178` | 과적합 → **기각** |
| `PatchCore` (`v3` 백본, 정상만) | `90.8%` | `87.1%` | `100.0%` | `0.0%` | `0.9097` | 픽셀 XAI 히트맵 |
| `Blend v2+v3+MultiArch` (OOF) | **`95.8%`** | **`94.5%`** | `100.0%` | `0.0%` | `0.9465` | `TP=43, FP=0, TN=72, FN=5` |

- **진짜 병목**: `v3 FN 8건` 중 **절반(4건)이 `NG_02` 1개 개체 뒷면** → 단일 탑뷰 RGB 한계 → **동축/암시야 링 조명 + 양면 촬영 + 개체 `100~200개` 확장**이 해법.
