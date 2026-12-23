# 3. 장애 진단 AI 에이전트 (생성형 AI)

**한 줄 설명** · 설비가 멈추면 기록을 읽어 원인, 영향, 조치를 세 줄로 알려 준다. SSAFY GMS의 Gemini 모델을 쓴다.

**제어 개입 0%** · 조회 도구만 쓸 수 있다. 로봇을 움직이거나 OK/NG를 바꾸지 못한다. 응답이 5초를 넘거나 실패하면 미리 정한 규칙으로 답한다.

## 기능과 프롬프트

| 기능 | 프롬프트의 핵심 | 캡처 |
|---|---|---|
| 장애 진단 | "제공된 JSON 사실만 근거로 답하라. 수치/원인 창작 및 제어 명령 금지" | [prompt_agent_diagnose.png](captures/prompt_agent_diagnose.png) |
| 자연어 질의 | "수치 창작은 절대 금지한다. … 도구를 직접 호출(Tool Calling)해 근거를 조회한 뒤" | [prompt_agent_query.png](captures/prompt_agent_query.png) |
| 개선 리포트 | "제공된 JSON 수치만 사용해 … ① 핵심 KPI 변화, ② 시간 손실 Pareto 병목, ③ … 개정 권고" | [prompt_agent_report.png](captures/prompt_agent_report.png) |
| 라인 상태 요약 | "제공된 attention_scores …, loss_pareto, precision 수치만 근거로 답하라" | [prompt_agent_health.png](captures/prompt_agent_health.png) |

없는 숫자를 지어내지 않도록 세 가지를 했다. 데이터베이스 값을 JSON으로 함께 주고, 프롬프트로 창작을 금지하고, 답의 형식을 고정했다.

![장애 진단 프롬프트](captures/prompt_agent_diagnose.png)
![조회 도구 정의](captures/code_agent_tools.png)

12/23에 `CAL_MARKER_MISS` 장애로 실제 GMS 응답을 확인했다. 세 줄 진단, 시간 순서, 과거 사례가 함께 나왔다. 출처: `docs/07` 12/23 항목. 화면 캡처는 아직 없다.

## 모델 선택 (12/19 GMS 실측)

| 용도 | 채택 모델 | 비용 | 응답 | 정확도 |
|---|---|---|---|---|
| 장애 진단 (트랙 A) | `gemini-2.5-flash-lite` | 1 크레딧 | 평균 1.62초 | 6/6 |
| 요약·리포트·질의 (트랙 B) | `gemini-3.1-flash-lite` | 4 크레딧 | 최대 2.97초 | 5/5 |

- 트랙 B는 `gemini-2.5-flash`(30 크레딧)에서 바꿔 비용을 86.7% 줄였다.
- `gpt-4o-mini`는 점수가 높았지만 리포트가 8.95초 걸려 5초 제한에서 탈락했다.
- 시험은 모델마다 5~6건이다.

## 출처

- 코드: `mes_app/backend/app/agent.py`, 비교 프로그램 `mes_app/backend/scripts/benchmark_llm.py`
- 수치: `docs/07_LLM모델선정_및_AI활용기록.md` 1.3절
- 결정 근거: `docs/logs/DECISION_LOG.md` DEC-051
