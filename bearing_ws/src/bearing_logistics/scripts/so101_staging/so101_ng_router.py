#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Pure-Python NG_ZONE routing, taught-pose lookup, and LEFT90 safety helpers for SO-101.

Zero hardware/ROS/SSH imports so this module can be unit-tested anywhere and shared
between Jetson staging scripts (so101_run_pocket.py) and host orchestrators.

Contracts (AGENTS.md §5.1, §5.4 & docs/03):
  - NO_PART: part_type="UNKNOWN", verdict="NONE", fail_code="NONE" -> skip pick/place.
  - Fault: fail_code != "NONE" (must be one of frozen 6 codes) -> abort, no drop.
  - Target OK: verdict="OK" and part_type == target_part_type -> SLOT_A/B pocket 0..5.
  - NG / size mismatch / wrong part_type: target_slot="NG_ZONE", pocket_idx=-1,
    verdict="NG", fail_code="NONE" (slot counter untouched!).
  - DEC-068 safe standby: SO-101 LEFT90 [1024, 1750, 2250, 3050, 1056, 2280],
    verified by encoder readback pan <= 1120 before Dobot may enter the corridor.
"""

from __future__ import annotations

from typing import Any, Mapping, Sequence

FAIL_CODES = frozenset(
    {
        "NONE",
        "VIS_GLARE_FAIL",
        "JIG_GRASP_FAIL",
        "CAL_MARKER_MISS",
        "DOCK_TOL_EXCEED",
        "COM_TIMEOUT",
    }
)

SO101_LEFT90_STANDBY_TICKS: list[int] = [1024, 1750, 2250, 3050, 1056, 2280]
SO101_LEFT90_PAN_MAX_TICK: int = 1120
DOBOT_RIGHT90_MAX_Y_MM: float = -140.0

NG_POSE_KEY_PAIRS: tuple[tuple[str, str], ...] = (
    ("NG_APPROACH", "NG_ZONE"),
    ("NG_ZONE_APPROACH", "NG_ZONE_PLACE"),
)

NG_TARGET_ALIASES = frozenset({"NG", "NG_ZONE"})


def is_ng_target(name: str) -> bool:
    """Return True if CLI pocket/target refers to the NG drop zone."""
    return str(name).strip().upper() in NG_TARGET_ALIASES


def normalize_target_name(name: str) -> str:
    """Normalize 'NG' -> 'NG_ZONE', otherwise uppercase stripped pocket name."""
    up = str(name).strip().upper()
    return "NG_ZONE" if up in NG_TARGET_ALIASES else up


def parse_slot_pocket(pocket_key: str) -> tuple[str, int]:
    """Parse 'SLOT_A_P0' -> ('SLOT_A', 0), 'NG_ZONE' -> ('NG_ZONE', -1)."""
    key = normalize_target_name(pocket_key)
    if key == "NG_ZONE":
        return "NG_ZONE", -1
    if "_P" not in key:
        raise ValueError(f"Invalid pocket key: {pocket_key!r}")
    slot, idx_s = key.rsplit("_P", 1)
    if slot not in ("SLOT_A", "SLOT_B") or not idx_s.isdigit():
        raise ValueError(f"Invalid slot/pocket key: {pocket_key!r}")
    idx = int(idx_s)
    if not (0 <= idx <= 5):
        raise ValueError(f"Pocket index out of range (0..5): {pocket_key!r}")
    return slot, idx


def route_inspect_target(
    part_type: str,
    verdict: str,
    fail_code: str = "NONE",
    target_part_type: str = "607ZZ",
    ok_pocket: str = "SLOT_A_P0",
) -> dict[str, Any]:
    """Decide SO-101 drop target from /cell/inspect fields (mirrors cycle_fsm.py)."""
    pt = str(part_type or "UNKNOWN").strip().upper()
    vd = str(verdict or "NONE").strip().upper()
    fc = str(fail_code or "NONE").strip().upper()
    target_pt = str(target_part_type or "607ZZ").strip().upper()

    if fc not in FAIL_CODES:
        raise ValueError(f"Unsupported fail_code {fc!r}; must be one of {sorted(FAIL_CODES)}")

    # 1) Empty belt (DEC-012 NO_PART) -> skip pick/place & do not log CYCLE row
    if pt == "UNKNOWN" and vd == "NONE" and fc == "NONE":
        return {
            "action": "SKIP_NO_PART",
            "part_type": pt,
            "target_slot": "",
            "pocket_idx": -1,
            "pocket_key": None,
            "log_verdict": "NONE",
            "fail_code": "NONE",
            "consume_slot": False,
        }

    # 2) Inspection fault -> abort cycle without moving SO-101
    if fc != "NONE":
        return {
            "action": "ABORT_FAULT",
            "part_type": pt,
            "target_slot": "",
            "pocket_idx": -1,
            "pocket_key": None,
            "log_verdict": "NG",
            "fail_code": fc,
            "consume_slot": False,
        }

    # 3) Matching target OK bearing -> place into assigned tray pocket
    if vd == "OK" and pt == target_pt:
        slot, idx = parse_slot_pocket(ok_pocket)
        if slot == "NG_ZONE":
            raise ValueError("ok_pocket must be SLOT_A_P0..P5 or SLOT_B_P0..P5 for OK routing")
        return {
            "action": "PLACE_OK",
            "part_type": pt,
            "target_slot": slot,
            "pocket_idx": idx,
            "pocket_key": f"{slot}_P{idx}",
            "log_verdict": "OK",
            "fail_code": "NONE",
            "consume_slot": True,
        }

    # 4) Surface defect NG, size mismatch (e.g. 606ZZ/608ZZ), or unexpected verdict -> NG_ZONE
    return {
        "action": "PLACE_NG",
        "part_type": pt,
        "target_slot": "NG_ZONE",
        "pocket_idx": -1,
        "pocket_key": "NG_ZONE",
        "log_verdict": "NG",
        "fail_code": "NONE",
        "consume_slot": False,
    }


def resolve_ng_poses(
    ik_poses: Mapping[str, Sequence[int]],
    teach_poses: Mapping[str, Sequence[int]] | None = None,
) -> tuple[list[int], list[int], str]:
    """Resolve taught (NG_APPROACH, NG_ZONE) poses with zero guessing.

    Search order:
      1. ik_poses: NG_APPROACH/NG_ZONE or NG_ZONE_APPROACH/NG_ZONE_PLACE
      2. teach_poses: NG_APPROACH/NG_ZONE or NG_ZONE_APPROACH/NG_ZONE_PLACE

    Raises KeyError with explicit teaching instructions if no pair is found.
    """
    sources: list[tuple[str, Mapping[str, Sequence[int]]]] = [("ik_json", ik_poses)]
    if teach_poses is not None:
        sources.append(("teach_json", teach_poses))

    for src_name, mapping in sources:
        for app_key, place_key in NG_POSE_KEY_PAIRS:
            if app_key in mapping and place_key in mapping:
                app = [int(v) for v in mapping[app_key]]
                plc = [int(v) for v in mapping[place_key]]
                if len(app) != 6 or len(plc) != 6:
                    raise ValueError(
                        f"{src_name} NG poses ({app_key}/{place_key}) must have 6 servo ticks each"
                    )
                return app, plc, f"{src_name}:{app_key}/{place_key}"

    raise KeyError(
        "NG_ZONE 티칭 좌표가 없습니다. 실물 파손 방지를 위해 임의 이동을 차단했습니다. "
        "so101_jog_teach.py로 'NG_APPROACH'(상공 대기) 및 'NG_ZONE'(투하 위치)을 먼저 저장한 뒤 "
        "--hover-only --park-left90으로 상공 확인 후 실행하세요."
    )


def check_so101_left90_safe(
    pos: Sequence[int | None] | None,
    max_pan_tick: int = SO101_LEFT90_PAN_MAX_TICK,
) -> bool:
    """Return True only if servo readback confirms SO-101 is parked at LEFT90 (pan <= max_pan_tick)."""
    if pos is None or len(pos) < 1 or pos[0] is None:
        return False
    return int(pos[0]) <= int(max_pan_tick)


def check_dobot_right90_safe(
    y_mm: float | None,
    max_y_mm: float = DOBOT_RIGHT90_MAX_Y_MM,
) -> bool:
    """Return True only if Dobot readback confirms it is parked at RIGHT90 (Y <= max_y_mm)."""
    if y_mm is None:
        return False
    return float(y_mm) <= float(max_y_mm)
