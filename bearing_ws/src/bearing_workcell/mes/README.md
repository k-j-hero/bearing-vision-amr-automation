# 베어링 공정 MES

FastAPI가 PostgreSQL의 검사·이벤트 기록을 집계하고, 대시보드가 결과와 근거 로그 행을 표시한다. 파트 B 중앙 로거에서 닫힌 로그 파일 한 쌍을 가져오는 조회용 서비스다. 로거와 로봇은 MES 서버의 응답을 기다릴 필요가 없다.

## 데이터와 API 흐름

| 단계 | 입력과 처리 | 출력 |
| --- | --- | --- |
| 1. 현장 기록 | 파트 A의 검사·피킹 결과와 상태 이벤트를 파트 B 중앙 로거가 수신한다. | 팀 명세의 `runs.csv` 15열과 `events.jsonl`. 실험 태그와 시뮬레이션·실물 모드를 보존한다. |
| 2. 실험 가져오기 | 종료된 파일 쌍을 `python -m mes.store import`로 읽는다. 동일 소스 이름으로 다시 가져오면 하나의 트랜잭션으로 갱신한다. | PostgreSQL의 요약·이벤트 테이블, 원본 행 번호, 두 파일의 SHA-256 기반 리비전. |
| 3. 대시보드 | `GET /api/sources`로 소스를 고르고 `GET /api/overview`에 소스·환경·실험 태그·실행 ID를 전달한다. | 공정별 건수, 평균 작업·대기 시간 및 관측 수. |
| 4. 질문 | `POST /api/ask`가 데이터 리비전을 확인하고 Redis에 같은 조건의 답이 있는지 본다. 처음 보는 명확한 질문은 규칙으로, 공정 관련 자유 표현은 설정한 LLM으로 지표를 고른다. | 지표 목록. LLM에는 질문과 지표 정의만 전달한다. |
| 5. 답변 | 서버가 허용된 지표를 고정 SQL 집계와 연결하고 수치·단위·표본 수를 문장에 넣는다. | `answer`, `evidence`, `method`, `cache`, `scope`, `revision`, `timings_ms`. 표본 근거는 파일명·행 번호·실행 ID로 확인한다. |

LLM을 부르는 단계는 4단계 한 번이다. 예를 들어 “어느 설비 앞에서 줄을 서고 어느 설비는 제때 끝나?”에는 한국어 예시를 포함한 시스템 프롬프트와 사용자 질문을 보내고, `{"metrics":["bottleneck","healthy"]}` 형식의 응답을 받는다. 허용 지표·실험한 프롬프트와 모델 출력 검증은 [agent.py](agent.py)에 있다. 단순 건수나 평균에는 모델 호출이 필요 없고, 수집하지 않은 온도나 예측 질문에는 자료의 한계를 답한다.

## 로컬 데모

아래는 팀의 Ubuntu 환경에서 쓸 수 있는 명령이다. 작업 위치는 `bearing_ws/src/bearing_workcell`이고 Docker Compose, Python 3.10 이상을 사용한다. 이미 운영하는 PostgreSQL과 Redis가 있다면 두 서비스의 접속 정보만 지정해도 된다.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r mes/requirements.txt
export MES_PG_PASSWORD="$(python -c 'import secrets; print(secrets.token_hex(24))')"
docker compose -f mes/compose.yaml --profile cache up -d --wait
export MES_DATABASE_URL="postgresql://mes:${MES_PG_PASSWORD}@127.0.0.1:55432/bearing_mes"
export MES_REDIS_URL=redis://127.0.0.1:56379/0
demo_parent="$(mktemp -d)"
python -m mes.demo "$demo_parent/logs"
python -m mes.store import --source demo --runs "$demo_parent/logs/runs.csv" --events "$demo_parent/logs/events.jsonl"
```

생성한 암호는 로컬 비밀 저장소에 보관하고 기존 DB 볼륨으로 재시작할 때 같은 값을 사용한다. Redis 없이 실행할 때는 Compose 명령의 `--profile cache`와 `MES_REDIS_URL` 설정을 생략한다.

LLM을 사용할 때는 OpenAI 호환 Chat Completions와 JSON 스키마 출력을 지원하는 모델 서버를 지정한다. 다음 값은 이 PC의 로컬 모델 서버 예시다. 다른 PC에서는 접근 가능한 URL과 실제 로드된 모델 식별자를 넣는다.

```bash
export MES_LLM_BASE_URL=http://127.0.0.1:18767/v1
export MES_LLM_MODEL=bearing-router
export MES_PROMPT_VARIANT=examples
python -m uvicorn mes.api:app --host 127.0.0.1 --port 18771
```

[대시보드](http://127.0.0.1:18771)에서 실험 태그를 바꾸거나 [API 문서](http://127.0.0.1:18771/docs)에서 요청을 실행한다. 실제 실험에는 별도 소스 이름과 해당 실험의 완료된 로그를 사용한다. 수정 중인 CSV·JSONL 파일 두 개를 동시에 읽는 일관성은 중앙 로거가 파일 쌍을 닫은 시점에 보장된다.

## 병목 실험

[데모 생성기](demo.py)는 베어링 30개를 1.2초 간격으로 비전 검사대와 피킹 로봇에 차례로 투입한다. 각 설비는 선입선출로 한 번에 하나를 처리한다. 피킹 작업 시간은 1.75초로 고정하고 검사 시간만 바꾼다. `meta.queue_wait_ms`는 해당 단계의 시작 시각에서 대기열 진입 시각을 뺀 값이다. 팀 JSONL의 선택적 `meta`에 넣는 방식이며 실장비 로거에 이 값이 있으리라고 가정하지 않는다.

| 실험 태그 | 검사 시간 | 검사 앞 평균 대기 | 피킹 앞 평균 대기 | 병목 후보 |
| --- | ---: | ---: | ---: | --- |
| `baseline_sim` | 140 ms | 0 ms | 7,975 ms | 피킹 |
| `dev_test` | 2,400 ms | 17,400 ms | 0 ms | 검사 |

두 조건 모두 후보 설비에서 30건 중 29건이 기다렸다. 대기 정보가 없는 로그는 가장 오래 걸린 관측 단계까지만 표시한다. 정상 완료 건수의 분모는 명시적인 완료 이벤트다. 시도한 전체 횟수는 시작·실패·종료 기록을 서로 연결할 수 있을 때 따로 검증해야 한다. 데모의 OK 판정과 작업 시간은 합성 입력이며 실제 불량률과 로봇 성능 측정에는 사용할 수 없다.

## 속도와 정확도 비교

`route`는 같은 질문에서 모델·프롬프트가 고른 지표 집합을 정답과 대조한다. `api`는 DB·라우팅·답변 생성을 포함한 HTTP 왕복 시간, 실제 라우팅 방법, 캐시 적중 여부를 기록한다. 모델 품질은 캐시가 없는 요청으로 비교하고, 반복 조회 성능은 첫 요청과 후속 요청을 분리한다.

```bash
python -m mes.benchmark --output /tmp/mes-route.json route --models bearing-router
python -m mes.benchmark --output /tmp/mes-latency.json --repeat 4 api --url http://127.0.0.1:18771 --source demo --exp-tag baseline_sim
```

Redis 키에는 데이터 리비전, 조회 범위, 질문, 모델, 프롬프트가 들어간다. 새 로그를 가져오면 이전 답이 재사용되지 않는다. Redis 접속이 끊기면 PostgreSQL을 조회한다. Redis는 원본 로그나 모델의 추론 엔진으로 사용하지 않는다.
