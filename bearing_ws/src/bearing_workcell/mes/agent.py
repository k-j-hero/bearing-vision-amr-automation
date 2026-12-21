"""Select read-only MES metrics; render numerical claims from a single database snapshot."""
from __future__ import annotations

from functools import lru_cache
import hashlib
import json
import os
import re
from time import perf_counter
from urllib.error import URLError
from urllib.request import Request, urlopen


METRICS = ("bottleneck", "healthy", "quality", "failures", "summary", "unsupported")
PROMPTS = {
    "compact": (
        "Classify a Korean MES question. Return metrics JSON only. bottleneck=slow stage, queue; "
        "healthy=stage completions; quality=OK/NG; failures=recorded fail codes; summary=counts. "
        "Select each requested metric. For other topics select only unsupported."
    ),
    "examples": (
        "한국어 공정 질문에서 요청한 지표만 metrics로 선택한다. 숫자나 SQL은 쓰지 않는다. "
        "병목·대기·느림=bottleneck, 잘 진행·완료=healthy, 양품·불량 판정=quality, "
        "오류 코드·실패 건수=failures, 실행 현황·사이클 수=summary. "
        "예: 어디가 밀리고 어디는 원활해? → bottleneck, healthy. "
        "예: 기기 온도나 앞으로의 불량률 예측 → unsupported. "
        "측정하지 않은 항목과 무관한 질문은 unsupported만 반환한다."
    ),
    "menu": (
        "작업자의 질문에 답할 조회 도구 하나를 골라라. 대기·정체·속도가 느린 구간은 queue, "
        "공정이 원활하게 완료되는지는 completion, 둘 다 물으면 flow_review. "
        "검사 판정과 양품/불량 개수는 qc, 작업 실패 사유 코드는 fault, "
        "처리한 건수 및 요약은 totals. 로그에 없는 질문은 unavailable."
    ),
}
KEYWORDS = {
    "bottleneck": ("병목", "정체", "막히", "막힌", "밀리", "밀려", "밀렸", "대기", "느린", "느려", "느렸", "지연", "오래", "bottleneck"),
    "healthy": ("원활", "잘 진행", "잘 되", "잘되", "순조", "성공", "정상 완료", "healthy"),
    "quality": ("양품", "불량", "품질", "판정", "정상품", "quality"),
    "failures": ("고장", "오류", "실패", "fail_code", "timeout", "에러", "failures"),
    "summary": ("요약", "현황", "사이클 수", "몇 사이클", "배치 수", "몇 건", "overview", "summary"),
}
UNAVAILABLE = re.compile(
    r"오늘|어제|내일|이번\s*(?:주|달|월)|지난\s*(?:주|달|월|\d+)|최근\s*\d+|"
    r"\d{4}[-./년]\s*\d|\d+월\s*\d+일|작업자|전기료|전력|온도|습도|진동|토크|"
    r"매출|원가|가격|비용|예측|날씨|실시간|현재\s*(?:장비|로봇|위치)|시간대별|규격별|"
    r"최대\s*대기열\s*(?:길이|크기)|대기열\s*(?:길이|크기)|"
    r"60[678]\s*ZZ|today|yesterday|forecast|temperature|operator",
    re.IGNORECASE,
)
PROCESS_TERMS = re.compile(r"공정|부품|설비|검사|베어링|피킹|파지|도킹|정체|라인|정상품|폐기품|사이클|배치|단계|이벤트|기록|로그|cycle|station|machine", re.I)
STAGE_TERMS = re.compile(r"공정|설비|검사|피킹|파지|도킹|로봇|작업대|라인|단계|station|cycle|inspect|pick|handov", re.I)
EXPLICIT_CONGESTION = re.compile(r"병목|혼잡|정체|bottleneck", re.I)
RECORD_COUNT = re.compile(r"(?:작업|실험|검사|공정|수집)\s*(?:기록|로그).{0,16}(?:얼마나|몇\s*건|건수)")
SCHEMA = {
    "type": "object",
    "properties": {"metrics": {"type": "array", "items": {"type": "string", "enum": list(METRICS)}}},
    "required": ["metrics"],
    "additionalProperties": False,
}
MENU = {"queue": ["bottleneck"], "completion": ["healthy"], "flow_review": ["bottleneck", "healthy"],
        "qc": ["quality"], "fault": ["failures"], "totals": ["summary"], "unavailable": ["unsupported"]}
MENU_SCHEMA = {"type": "object", "properties": {"tool": {"type": "string", "enum": list(MENU)}},
               "required": ["tool"], "additionalProperties": False}
CACHE_FORMAT = 4


def _keywords(question):
    text = question.casefold()
    topics = [topic for topic, words in KEYWORDS.items() if any(word in text for word in words)]
    if not topics and RECORD_COUNT.search(text):
        return ["summary"]
    # "불량 몇 건" asks for quality counts, not a second general production summary.
    if len(topics) > 1 and "summary" in topics and "몇 건" in text and not re.search(r"요약|현황|사이클 수|배치 수", text):
        topics.remove("summary")
    return topics or ["unsupported"]


def _model_route(question, base, model, variant):
    body = {
        "model": model,
        "messages": [{"role": "system", "content": PROMPTS[variant]}, {"role": "user", "content": question}],
        "temperature": 0,
        "max_tokens": 64,
        "response_format": {"type": "json_schema", "json_schema": {
            "name": "mes_query", "strict": True, "schema": MENU_SCHEMA if variant == "menu" else SCHEMA}},
    }
    headers = {"Content-Type": "application/json"}
    if token := os.getenv("MES_LLM_API_KEY"):
        headers["Authorization"] = f"Bearer {token}"
    request = Request(base.rstrip("/") + "/chat/completions", data=json.dumps(body).encode(), headers=headers)
    with urlopen(request, timeout=float(os.getenv("MES_LLM_TIMEOUT", "12"))) as response:
        message = json.loads(response.read(128_000))["choices"][0]["message"]["content"]
    plan = json.loads(message)
    if variant == "menu":
        return MENU[plan["tool"]]
    metrics = plan["metrics"]
    if not isinstance(metrics, list) or not 1 <= len(metrics) <= len(METRICS):
        raise ValueError("invalid metric plan")
    if any(not isinstance(metric, str) or metric not in METRICS for metric in metrics):
        raise ValueError("unknown metric")
    if "unsupported" in metrics and len(metrics) > 1:
        raise ValueError("ambiguous metric plan")
    return [metric for metric in METRICS if metric in metrics]


def _basis(metric, text, refs=()):
    return {"metric": metric, "text": text, "refs": list(dict.fromkeys(refs))}


def _scope_conflict(question, scope):
    mode = scope.get("mode")
    if mode == "sim" and re.search(r"실물|실기기|실장비|(?<![a-z0-9_])real(?![a-z0-9_])", question, re.IGNORECASE):
        return True
    if mode == "real" and re.search(r"시뮬|(?<![a-z0-9_])sim(?![a-z0-9_])", question, re.IGNORECASE):
        return True
    tags = re.findall(r"(?<![a-z0-9_])(?:dev_test|baseline_(?:sim|real)|imp\d+_[a-z0-9_]+)(?![a-z0-9_])",
                      question, re.IGNORECASE)
    run_ids = re.findall(r"(?:run_id\s*[:=]\s*|(?<![a-z0-9_])(?=fifo-))([a-z0-9_][a-z0-9_-]*)",
                         question, re.IGNORECASE)
    return any(tag != scope.get("exp_tag") for tag in tags) or any(r != scope.get("run_id") for r in run_ids)


def _needs_stage_context(metrics, question):
    # An unqualified duration (for example a door being open) is not a process stage.
    return ("bottleneck" in metrics and not STAGE_TERMS.search(question)
            and not EXPLICIT_CONGESTION.search(question))


def _stage(row):
    return f"{row['state']}/{row['event']}"


def _bottleneck(stages):
    finished = [r for r in stages if r["event"].endswith(("_DONE", "_COMPLETED", "_SUCCESS"))]
    timed = [r for r in finished if r["timed_samples"]]
    waited = [r for r in timed if r["wait_samples"] and r["wait_samples"] == r["samples"]]
    if len(waited) >= 2 and len(waited) == len(finished):
        peak = max(r["mean_queue_wait_ms"] for r in waited)
        leaders = [r for r in waited if r["mean_queue_wait_ms"] == peak]
        if peak > 0 and len(leaders) == 1:
            leader = leaders[0]
            other = max((r for r in waited if r is not leader), key=lambda r: r["mean_queue_wait_ms"])
            text = (f"대기 기록을 비교한 {len(waited)}개 완료 단계 중 병목 후보는 {_stage(leader)}입니다. "
                    f"진입 전 평균 대기 {peak:g} ms ({leader['wait_samples']}건), "
                    f"두 번째로 큰 값은 {_stage(other)}의 {other['mean_queue_wait_ms']:g} ms입니다. "
                    "이 값은 관측된 대기열을 설명하며 지연의 원인을 확정하지 않습니다.")
            return _basis("bottleneck", text, [*leader["positive_wait_refs"], *other["wait_refs"]])
    if timed:
        leader = max(timed, key=lambda r: r["mean_step_ms"])
        return _basis("bottleneck", f"기록된 완료 단계 중 {_stage(leader)}의 평균 소요 시간이 "
                      f"{leader['mean_step_ms']:g} ms ({leader['timed_samples']}건)로 최장값입니다. "
                      "비교할 대기 자료가 부족하거나 양의 단독 최댓값이 없어 병목을 특정할 수 없습니다.",
                      leader["refs"])
    return _basis("bottleneck", "완료 단계의 소요 시간과 비교 가능한 대기 기록이 없어 병목을 특정할 수 없습니다.")


def _render(metric, facts):
    if metric == "bottleneck":
        if len(facts["mode_tags"]) > 1:
            return _basis(metric, "실험 조건이 섞여 있습니다. 실험 태그 하나를 선택하면 같은 조건에서 단계별 대기를 비교할 수 있습니다.")
        return _bottleneck(facts["stages"])
    if metric == "healthy":
        rows = [r for r in facts["stages"] if r["completed_samples"]]
        if not rows:
            return _basis(metric, "실패 코드가 NONE인 명시적 완료 이벤트가 없어 원활한 단계를 판정할 수 없습니다.")
        text = "기록된 완료 이벤트 중 실패 코드 NONE인 건수는 " + ", ".join(
            f"{_stage(r)} {r['completed_samples']}/{r['samples']}건" for r in rows) + ". 시작 후 미완료된 시도는 이 분모에 포함되지 않습니다."
    elif metric == "quality":
        rows = facts["quality_counts"]
        if not rows:
            return _basis(metric, "선택 범위에 OK/NG 판정이 있는 CYCLE 기록이 없습니다.")
        counts = {r["verdict"]: r["samples"] for r in rows}
        ok, ng = counts.get("OK", 0), counts.get("NG", 0)
        text = f"판정이 있는 CYCLE {ok+ng}건 중 OK {ok}건, NG {ng}건입니다. 불량률은 {100*ng/(ok+ng):.1f}%입니다."
    elif metric == "failures":
        rows = facts["failure_counts"]
        if not rows:
            if not facts["record_count"]:
                return _basis(metric, "실패 코드를 집계할 완료 요약 기록이 없습니다.")
            refs = [ref for r in facts["run_counts"] for ref in r["refs"]]
            return _basis(metric, f"선택한 요약 기록 {facts['record_count']}건에서 보고된 실패 코드는 0건입니다.", refs)
        text = "종료된 사이클·배치 요약에 기록된 실패는 " + ", ".join(f"{r['fail_code']} {r['samples']}건" for r in rows) + "입니다."
    else:
        rows = facts["run_counts"]
        groups = ", ".join(f"{r['record_type']} {r['samples']}건" for r in rows)
        text = f"선택한 범위에서 요약 {facts['record_count']}건, 이벤트 {facts['event_count']}건을 조회했습니다."
        if groups:
            text += f" 요약 기록의 구성은 {groups}입니다."
    return _basis(metric, text, [ref for row in rows for ref in row["refs"]])


@lru_cache(maxsize=4)
def _redis(url):
    import redis
    from redis.backoff import NoBackoff
    from redis.retry import Retry
    return redis.Redis.from_url(url, socket_timeout=0.15, socket_connect_timeout=0.15,
                                retry=Retry(NoBackoff(), 0), decode_responses=True)


def _cache_key(scope, version, question, model, base, variant):
    context = [CACHE_FORMAT, scope, version, question.strip(), model, base, PROMPTS[variant]]
    raw = json.dumps(context, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode()
    return "bearing-mes:answer:" + hashlib.sha256(raw).hexdigest()


def _cache_error():
    try:
        from redis.exceptions import RedisError
    except ImportError:
        return (ImportError, ValueError, OSError)
    return (RedisError, ImportError, ValueError, OSError)


def answer(question, *, scope, version, load_facts):
    start = perf_counter()
    elapsed = lambda since: round((perf_counter() - since) * 1000, 2)
    base = os.getenv("MES_LLM_BASE_URL", "").strip()
    model = os.getenv("MES_LLM_MODEL", "").strip()
    variant = os.getenv("MES_PROMPT_VARIANT", "examples")
    key = _cache_key(scope, version, question, model, base, variant)
    cache_url = os.getenv("MES_REDIS_URL")
    cache_status = "disabled"
    if cache_url:
        try:
            cached = _redis(cache_url).get(key)
            if cached:
                result = json.loads(cached)
                return {**result, "cache": "hit", "timings_ms": {"route": 0, "facts": 0, "total": elapsed(start)}}
            cache_status = "miss"
        except _cache_error():
            cache_status = "unavailable"

    stage = perf_counter()
    method = "rules"
    if UNAVAILABLE.search(question) or _scope_conflict(question, scope):
        metrics = ["unsupported"]
        method = "scope_guard"
    elif (metrics := _keywords(question)) != ["unsupported"]:
        if _needs_stage_context(metrics, question):
            metrics = ["unsupported"]
            method = "scope_guard"
        else:
            method = "rules"
    elif model and base and PROCESS_TERMS.search(question):
        try:
            metrics = _model_route(question, base, model, variant)
            method = "llm"
            if _needs_stage_context(metrics, question):
                metrics = ["unsupported"]
                method = "scope_guard"
        except (ValueError, TypeError, KeyError, IndexError, URLError, OSError):
            metrics = ["unsupported"]
            method = "rules_after_model_error"
    else:
        metrics = ["unsupported"]
    route_ms = elapsed(stage)
    stage = perf_counter()
    if metrics == ["unsupported"]:
        evidence = []
        reply = "선택한 로그로 답할 수 있는 항목은 단계 대기·완료, 판정, 실패 코드와 실행 요약입니다. 요청한 항목은 확인할 수 없습니다."
    else:
        facts = load_facts()
        if not facts["record_count"] and not facts["event_count"]:
            evidence = []
            reply = "선택한 조건에 해당하는 검사·이벤트 기록이 없습니다."
        else:
            evidence = [_render(metric, facts) for metric in metrics]
            reply = " ".join(item["text"] for item in evidence)
            if "폐기" in question and "quality" in metrics:
                reply += " 실제 폐기 여부는 검사 판정만으로 확인할 수 없습니다."
    facts_ms = elapsed(stage)
    result = {"answer": reply, "metrics": metrics, "evidence": evidence, "method": method,
              "scope": scope, "version": version, "model": model if method == "llm" else None, "prompt": variant}
    if cache_status == "miss" and method != "rules_after_model_error":
        try:
            _redis(cache_url).setex(key, 3600, json.dumps(result, ensure_ascii=False))
        except _cache_error():
            cache_status = "unavailable"
    return {**result, "cache": cache_status, "timings_ms": {"route": route_ms, "facts": facts_ms, "total": elapsed(start)}}
