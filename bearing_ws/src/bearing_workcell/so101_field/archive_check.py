"""Historical evidence only. The two archive photos are not occupancy references."""

import csv

from so101 import GUARD, POCKETS, ROOT, converted, load, margins


def historical(r):
    def rows(name):
        with (ROOT / "centered" / name).open(encoding="utf-8-sig") as f:
            return list(csv.DictReader(f))

    design, fit, reg = map(rows, ["design_routes.csv", "routes.csv", "registration.csv"])
    for p in POCKETS:
        wrist = margins(converted(p))[3]
        if wrist < GUARD:
            r.block("history.wrist." + p, f"이전 손목 환산 여유 {wrist}틱. 이전값 직접 사용 불가")
        if not any(x["pocket"] == p and x["geometry_pass"] == "True" for x in design):
            r.block("history.design." + p, "설계 좌표에서 통과 경로 없음")
    r.put(
        "history.fit",
        "INFO",
        {
            "max_fit_residual_mm": max(float(x["fit_residual_mm"]) for x in reg),
            "min_fall_gap_mm": min(float(x["fall_gap"]) for x in fit),
            "drop_mm": [fn(float(x["drop_mm"]) for x in fit) for fn in (min, max)],
            "hardware": sorted({x["hardware"] for x in fit}),
        },
    )
    import cv2 as cv
    import numpy as np

    from live_vision import find, patch

    a, b = [cv.imread(str(ROOT / "data" / (k + ".jpg")), 0) for k in ("anchor", "check")]
    cfg = load(ROOT / "cell.template.json")
    for key in ["marker", "base", "A", "B"]:
        good = []
        for xy in cfg["regions"][key]:
            t = patch(a, xy, 11)
            score, d = find(b, t, xy)
            if score >= cfg["match_min"]:
                good.append(d - find(a, t, xy)[1])
        if len(good) < 3:
            r.block("history.camera." + key, "유효 특징점 3개 미만")
            continue
        shift = np.median(good, axis=0)
        r.put(
            "history.features." + key,
            "INFO",
            {"count": len(good), "shift_px": shift.round(3).tolist()},
        )
        if key == "marker" and np.linalg.norm(shift) > cfg["stable_px"]:
            r.block(
                "history.camera.marker",
                f"두 사진 기준점 변화 {np.linalg.norm(shift):.3f}px, 기준 {cfg['stable_px']}px",
            )
    scores = {p: find(b, patch(a, xy, 16), xy)[0] for p, xy in cfg["regions"]["pockets"].items()}
    r.put("history.photo_match", "INFO", {k: round(v, 4) for k, v in scores.items()})
    for p, score in scores.items():
        if score < cfg["match_min"]:
            r.block(
                "history.camera." + p,
                f"보관 사진 간 일치도 {score:.3f}, 기준 {cfg['match_min']}. 점유 판정용 사진 아님",
            )
