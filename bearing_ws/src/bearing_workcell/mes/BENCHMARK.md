# MES 질문 라우팅과 응답 시간

2026-12-11 Windows 개발 PC의 LM Studio CPU 런타임에서 한국어 질문을 시험했다. 두 모델 모두 Q4_K_M GGUF를 사용했다. 지표 선택은 예상한 지표의 집합과 정확히 일치해야 정답으로 집계했다. SQL 계산값 시험과 분리한 점수다.

## 모델과 프롬프트 선택

각 조합에서 예열 후 개발 질문 8개를 한 번씩 호출했다. 아래 시간은 모델이 질문에서 조회 지표를 선택해 JSON을 반환하기까지의 지연이다. 이 시험은 키워드 규칙·DB 조회·Redis를 거치지 않는다.

| CPU 모델 | 프롬프트 | 지표 일치 | 중앙값 | p95 |
|---|---|---:|---:|---:|
| DeepSeek R1 Distill Qwen 7B | compact | 0/8 | 2,851 ms | 3,442 ms |
| DeepSeek R1 Distill Qwen 7B | examples | 4/8 | 1,894 ms | 2,860 ms |
| DeepSeek R1 Distill Qwen 7B | menu | 0/8 | 1,616 ms | 1,966 ms |
| Qwen2.5 0.5B Instruct | compact | 0/8 | 400 ms | 493 ms |
| Qwen2.5 0.5B Instruct | examples | 2/8 | 320 ms | 393 ms |
| Qwen2.5 0.5B Instruct | menu | 0/8 | 258 ms | 337 ms |

`compact`는 영문 지시로 지표 목록을 선택한다. `examples`는 한국어 공정 용어와 복합 질문 예시를 제공한다. `menu`는 한국어 설명에 따라 단일 도구를 선택한다. 세 프롬프트와 출력 제약은 [agent.py](agent.py)에 있다. 이 장비에서는 `bearing-router`(7B)와 `examples`를 선택했다. 알려진 질문은 규칙으로 계산하고 자유 표현만 모델에 맡긴다. 모델은 SQL, 수치, 최종 답변을 작성하지 않는다.

## 측정 방법

FastAPI에 HTTP로 질문을 보내 PostgreSQL 소스 `demo`의 `sim/baseline_sim` FIFO 시연 데이터를 조회했다. 응답 시간은 HTTP 요청부터 완전한 JSON 수신까지다. 모델은 이미 메모리에 올라와 있었다. 캐시 미스에는 데이터 버전 조회, 필요시 모델과 집계 쿼리, 답변 렌더링이 포함된다. 히트도 PostgreSQL에서 소스 버전을 확인한다. 스트리밍·최초 글자 시간은 측정하지 않았다. 적은 표본에서 p95는 가장 느린 관측값 근처이므로 운영 지연 보장으로 쓰기 어렵다.

측정기는 Intel Core Ultra 7 265K, LM Studio 0.3.15, Python 3.11.9, FastAPI 0.167.0, Uvicorn 0.56.0, psycopg 3.3.10, redis-py 8.2.0을 사용했다. PostgreSQL 서버는 16.16, Redis 서버는 7.0.15였다. 팀 배포용 requirements는 Python 3.10 호환 버전을 고정하며 이 표의 측정 환경과 구분한다.

## API 결과

| 질문군과 실제 캐시 동작 | 표본 | 지표 일치 | HTTP 중앙값 | HTTP p95 |
|---|---:|---:|---:|---:|
| 개발 질문 최초 조회, 미스 | 11 | 11/11 | 38.53 ms | 2,183.61 ms |
| 같은 개발 질문을 세 번씩 재조회, 히트 | 33 | 33/33 | 11.02 ms | 32.79 ms |
| 최초 별도 평가 질문, 수정 전(v3), 미스 | 8 | 4/8 | 36.45 ms | 2,698.61 ms |
| 같은 8문항을 회귀 시험으로 재평가(v4), 미스 | 8 | 7/8 | 43.04 ms | 1,820.54 ms |
| 최종 독립 질문, 사전에 고정한 v4에서 한 번, 미스 | 10 | 6/10 | 30.84 ms | 2,785.80 ms |

예를 들어 “어느 설비 앞에서 줄을 서고 어느 설비는 제때 끝나?”라는 질문의 최초 응답에는 LLM 호출이 포함되어 2,183.61 ms가 걸렸다. 같은 소스 버전과 조건으로 재조회한 세 번은 각각 31.93, 10.04, 10.57 ms였다. Redis에 없는 새로운 질문은 모델을 사용하는 경우 초 단위 대기가 남는다. 최초 조회 전체의 중앙값에는 규칙만으로 처리한 질문도 포함한다.

정확도는 [질문별 실제 선택과 응답 시간](benchmark_samples.csv)을 기준으로 계산했다. 키워드·모델이 모두 사용된 최종 독립 10문항에서 간접적인 처리 횟수, NG 비율, 작업 대기 질문 3건은 지원하지 않는 질문으로 분류했다. 설비 예산 질문 1건은 공정 지표로 잘못 분류했다. 제한된 메뉴나 확인된 질문 예시로 시연하고, 자유 표현에는 선택한 지표와 근거를 함께 표시할 필요가 있다. 테스트는 실험자가 정한 범주의 소표본이며 실제 작업자의 모든 표현에 대한 성능은 검증하지 않았다.

실행 중 수집한 원본 JSON은 해당 PC의 `%LOCALAPPDATA%\bearing-mes-runtime\benchmark-results`에 있다. 개발 질문의 한 표현은 최초 모델 평가에서 실패한 후 규칙을 보완했다. 개발 질문과 이전 평가를 재사용한 점수는 새 표현의 정확도로 해석할 수 없다.

## 재현

프로젝트의 `bearing_ws/src/bearing_workcell`에서 다음 명령을 실행한다. HTTP 시험은 설명서에 따라 소스, PostgreSQL, Redis, 모델, FastAPI를 기동한 뒤 진행한다. 캐시 미스·히트는 실제 응답의 `cache` 상태로 분류한다. 재실험에 독립된 캐시가 필요하면 전용 Redis DB를 사용한다.

```powershell
python -m mes.benchmark --output route.json route --models bearing-router bearing-mes-qwen05
python -m mes.benchmark --output api.json --repeat 4 api --url http://127.0.0.1:18771
python -m mes.benchmark --output blind.json api --url http://127.0.0.1:18771 --cases mes/benchmark_blind.json
python -m unittest mes.test_agent
```

소형 후보 모델은 [Qwen 공식 0.5B-Instruct GGUF](https://huggingface.co/Qwen/Qwen2.5-0.5B-Instruct-GGUF/tree/9217f5db79a29953eb74d5343926648285ec7e67)의 `qwen2.5-0.5b-instruct-q4_k_m.gguf`다. 두 번째 모델 식별자는 `lms load qwen2.5-0.5b-instruct --gpu off --context-length 1024 --identifier bearing-mes-qwen05`로 만들 수 있다.
