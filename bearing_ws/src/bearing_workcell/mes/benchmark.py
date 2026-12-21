"""Time the actual local classifier and optional running MES HTTP endpoint."""
from __future__ import annotations

import argparse
import json
from math import ceil
from pathlib import Path
import random
from statistics import median
from time import perf_counter
from urllib.request import Request, urlopen

from .agent import PROMPTS, _model_route


CASES = [
    ("병목과 잘 진행되는 공정이 각각 어디인가요?", ["bottleneck", "healthy"]),
    ("어느 단계 앞에 작업이 밀렸지?", ["bottleneck"]),
    ("불량 판정이 몇 건이야?", ["quality"]),
    ("실패 코드가 몇 건씩 기록됐어?", ["failures"]),
    ("단계별 정상 완료 기록을 알려줘.", ["healthy"]),
    ("사이클과 배치 수를 요약해줘.", ["summary"]),
    ("작업자별 전기료는 얼마였어?", ["unsupported"]),
    ("베어링 내일 판매 가격을 예측해줘.", ["unsupported"]),
]

PARAPHRASES = [
    ("어느 설비 앞에서 부품들이 줄을 서고 있어?", ["bottleneck"]),
    ("어느 설비 앞에서 줄을 서고 어느 설비는 제때 끝나?", ["bottleneck", "healthy"]),
    ("정상품과 폐기품이 각각 얼마나 나왔어?", ["quality"]),
]

# Written after selecting the runtime, prompt, and keyword rules.
HOLDOUT = [
    ("완성품 중 검사에서 불량으로 분류된 비율이 궁금해.", ["quality"]),
    ("어디가 자꾸 막히는지하고 어느 작업은 순조로운지 같이 설명해줘.", ["bottleneck", "healthy"]),
    ("어느 설비 앞에서 순서를 기다리는 시간이 제일 길었어?", ["bottleneck"]),
    ("장비가 남긴 실패 유형별 횟수를 정리해줘.", ["failures"]),
    ("작업 기록이 전체적으로 얼마나 쌓였어?", ["summary"]),
    ("Sim과 real의 병목을 한 번에 비교해 줘.", ["unsupported"]),
    ("검사 단계의 소요 시간과 어제 교대 근무자 이름을 함께 알려줘.", ["unsupported"]),
    ("문이 가장 오래 열려 있던 시간을 로그에서 알 수 있어?", ["unsupported"]),
]


def _summary(times):
    ordered = sorted(times)
    return {"n": len(times), "p50_ms": round(median(times), 2),
            "p95_ms": round(ordered[ceil(0.95 * len(times)) - 1], 2)}


def route_benchmark(args):
    reports = []
    for model in args.models:
        for variant in args.prompts:
            # Load the model and prompt before measuring resident-model response times.
            try:
                _model_route("작업 요약", args.base_url, model, variant)
            except (ValueError, TypeError, KeyError, IndexError):
                pass  # A malformed warm-up is not a scored test case.
            cases = CASES * args.repeat
            random.Random(27).shuffle(cases)
            rows = []
            for question, expected in cases:
                start = perf_counter()
                try:
                    actual = _model_route(question, args.base_url, model, variant)
                    error = None
                except Exception as exc:
                    actual, error = [], type(exc).__name__
                rows.append({"question": question, "expected": expected, "actual": actual,
                             "correct": set(actual) == set(expected), "error": error,
                             "ms": round((perf_counter() - start) * 1000, 2)})
            reports.append({"model": model, "prompt": variant, "exact_matches": sum(r["correct"] for r in rows),
                            **_summary([r["ms"] for r in rows]), "rows": rows})
    return reports


def api_benchmark(args):
    rows = []
    cases = HOLDOUT if args.suite == "holdout" else [*CASES, *PARAPHRASES]
    if args.cases:
        cases = json.loads(args.cases.read_text(encoding="utf-8-sig"))
    for i in range(args.repeat):
        for question, expected in cases:
            payload = {"question": question, "source": args.source, "mode": args.mode, "exp_tag": args.exp_tag}
            request = Request(args.url.rstrip("/") + "/api/ask",
                              data=json.dumps(payload).encode(), headers={"Content-Type": "application/json"})
            start = perf_counter()
            with urlopen(request, timeout=45) as response:
                result = json.load(response)
            rows.append({"round": i + 1, "question": question, "expected": expected, "metrics": result["metrics"],
                         "correct": set(result["metrics"]) == set(expected), "cache": result["cache"],
                         "method": result["method"], "timings_ms": result["timings_ms"],
                         "http_ms": round((perf_counter() - start) * 1000, 2)})
    by_cache = {status: _summary([r["http_ms"] for r in rows if r["cache"] == status])
                for status in sorted({r["cache"] for r in rows})}
    return {"by_cache": by_cache, "exact_matches": sum(r["correct"] for r in rows), "rows": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--repeat", type=int, default=1)
    modes = parser.add_subparsers(dest="kind", required=True)
    route = modes.add_parser("route")
    route.add_argument("--models", nargs="+", required=True)
    route.add_argument("--base-url", default="http://127.0.0.1:18767/v1")
    route.add_argument("--prompts", nargs="+", choices=PROMPTS, default=list(PROMPTS))
    api = modes.add_parser("api")
    api.add_argument("--url", required=True)
    api.add_argument("--source", default="demo")
    api.add_argument("--mode", default="sim")
    api.add_argument("--exp-tag", default="baseline_sim")
    api.add_argument("--suite", choices=("development", "holdout"), default="development")
    api.add_argument("--cases", type=Path, help="Independent JSON array of [question, expected metric list] pairs.")
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    result = route_benchmark(args) if args.kind == "route" else api_benchmark(args)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
