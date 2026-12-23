"""Unit tests for SO-101 NG_ZONE routing, taught-pose guard, and LEFT90 standby check."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

STAGING_DIR = Path(__file__).resolve().parents[1] / "scripts" / "so101_staging"
if str(STAGING_DIR) not in sys.path:
    sys.path.insert(0, str(STAGING_DIR))

from so101_ng_router import (  # noqa: E402
    DOBOT_RIGHT90_MAX_Y_MM,
    SO101_LEFT90_PAN_MAX_TICK,
    SO101_LEFT90_STANDBY_TICKS,
    check_dobot_right90_safe,
    check_so101_left90_safe,
    is_ng_target,
    normalize_target_name,
    parse_slot_pocket,
    resolve_ng_poses,
    route_inspect_target,
)


def test_route_target_ok_goes_to_slot() -> None:
    r = route_inspect_target("607ZZ", "OK", "NONE", target_part_type="607ZZ", ok_pocket="SLOT_B_P3")
    assert r["action"] == "PLACE_OK"
    assert r["target_slot"] == "SLOT_B"
    assert r["pocket_idx"] == 3
    assert r["pocket_key"] == "SLOT_B_P3"
    assert r["log_verdict"] == "OK"
    assert r["fail_code"] == "NONE"
    assert r["consume_slot"] is True


def test_route_surface_defect_ng_goes_to_ng_zone_without_slot_count() -> None:
    r = route_inspect_target("607ZZ", "NG", "NONE", target_part_type="607ZZ", ok_pocket="SLOT_A_P0")
    assert r["action"] == "PLACE_NG"
    assert r["target_slot"] == "NG_ZONE"
    assert r["pocket_idx"] == -1
    assert r["pocket_key"] == "NG_ZONE"
    assert r["log_verdict"] == "NG"
    assert r["fail_code"] == "NONE"
    assert r["consume_slot"] is False


@pytest.mark.parametrize("wrong_part", ["606ZZ", "608ZZ", "DUMMY_608"])
def test_route_wrong_size_goes_to_ng_zone(wrong_part: str) -> None:
    r = route_inspect_target(wrong_part, "OK", "NONE", target_part_type="607ZZ", ok_pocket="SLOT_A_P2")
    assert r["action"] == "PLACE_NG"
    assert r["target_slot"] == "NG_ZONE"
    assert r["pocket_idx"] == -1
    assert r["log_verdict"] == "NG"
    assert r["fail_code"] == "NONE"
    assert r["consume_slot"] is False


def test_route_no_part_skips_motion_and_slot() -> None:
    r = route_inspect_target("UNKNOWN", "NONE", "NONE", target_part_type="607ZZ")
    assert r["action"] == "SKIP_NO_PART"
    assert r["pocket_key"] is None
    assert r["consume_slot"] is False


def test_route_fault_aborts_without_drop() -> None:
    r = route_inspect_target("UNKNOWN", "NG", "VIS_GLARE_FAIL", target_part_type="607ZZ")
    assert r["action"] == "ABORT_FAULT"
    assert r["fail_code"] == "VIS_GLARE_FAIL"
    assert r["consume_slot"] is False


def test_route_rejects_unknown_fail_code() -> None:
    with pytest.raises(ValueError):
        route_inspect_target("607ZZ", "NG", "CUSTOM_BAD_CODE")


def test_ng_aliases_and_pocket_parsing() -> None:
    assert is_ng_target("ng") is True
    assert is_ng_target("NG_ZONE") is True
    assert is_ng_target("SLOT_A_P0") is False
    assert normalize_target_name("ng") == "NG_ZONE"
    assert parse_slot_pocket("NG") == ("NG_ZONE", -1)
    assert parse_slot_pocket("SLOT_A_P5") == ("SLOT_A", 5)


def test_resolve_ng_poses_prefers_ik_then_teach_and_blocks_missing() -> None:
    app = [900, 1900, 2200, 2900, 1200, 2200]
    plc = [900, 2050, 2350, 2800, 1200, 2200]
    with pytest.raises(KeyError, match="NG_ZONE"):
        resolve_ng_poses({}, {})

    a1, p1, src1 = resolve_ng_poses({}, {"NG_APPROACH": app, "NG_ZONE": plc})
    assert (a1, p1, src1) == (app, plc, "teach_json:NG_APPROACH/NG_ZONE")

    a2, p2, src2 = resolve_ng_poses({"NG_ZONE_APPROACH": app, "NG_ZONE_PLACE": plc}, {"NG_APPROACH": plc, "NG_ZONE": app})
    assert (a2, p2, src2) == (app, plc, "ik_json:NG_ZONE_APPROACH/NG_ZONE_PLACE")


def test_left90_standby_guard() -> None:
    assert check_so101_left90_safe(SO101_LEFT90_STANDBY_TICKS) is True
    assert check_so101_left90_safe([SO101_LEFT90_PAN_MAX_TICK, 0, 0, 0, 0, 0]) is True
    assert check_so101_left90_safe([SO101_LEFT90_PAN_MAX_TICK + 1, 0, 0, 0, 0, 0]) is False
    assert check_so101_left90_safe([None, 0, 0, 0, 0, 0]) is False
    assert check_so101_left90_safe(None) is False


def test_dobot_right90_standby_guard() -> None:
    assert check_dobot_right90_safe(-180.0) is True
    assert check_dobot_right90_safe(DOBOT_RIGHT90_MAX_Y_MM) is True
    assert check_dobot_right90_safe(DOBOT_RIGHT90_MAX_Y_MM + 0.1) is False
    assert check_dobot_right90_safe(50.0) is False
    assert check_dobot_right90_safe(None) is False
