"""Unit tests for 6-state SlotManager (F-B02) and CorridorMutex (F-B03)."""

from __future__ import annotations

import pytest

from bearing_logistics_py.slot_mutex import CorridorMutex, SlotManager, SlotState


def test_two_slot_alternating_and_wait_available_slot_timing() -> None:
    now = [100.0]
    mgr = SlotManager(tray_capacity=2, monotonic_fn=lambda: now[0])

    # Fill SLOT_A (2 pockets) -> FULL_WAIT
    assert mgr.acquire_loading_target() == ("SLOT_A", 0)
    assert mgr.complete_pocket_load("SLOT_A") == (1, False)
    assert mgr.acquire_loading_target() == ("SLOT_A", 1)
    assert mgr.complete_pocket_load("SLOT_A") == (2, True)
    assert mgr.get_slot_state("SLOT_A") == SlotState.FULL_WAIT

    # Seamlessly switches to SLOT_B without waiting
    assert mgr.acquire_loading_target() == ("SLOT_B", 0)
    assert mgr.consume_handover_wait_ms() == 0
    assert mgr.complete_pocket_load("SLOT_B") == (1, False)
    assert mgr.acquire_loading_target() == ("SLOT_B", 1)
    assert mgr.complete_pocket_load("SLOT_B") == (2, True)
    assert mgr.get_slot_state("SLOT_B") == SlotState.FULL_WAIT

    # Both slots FULL_WAIT -> WAIT_AVAILABLE_SLOT starts timer
    assert mgr.acquire_loading_target() is None
    assert mgr.is_waiting_for_slot() is True

    # Complete SLOT_A full handover lifecycle after 1.25s
    assert mgr.claim_full_slot_for_handover() == "SLOT_A"
    assert mgr.get_slot_state("SLOT_A") == SlotState.HANDOVER_LOCKED
    mgr.mark_loaded_on_amr("SLOT_A")
    assert mgr.get_slot_state("SLOT_A") == SlotState.ON_AMR
    mgr.begin_return_to_slot("SLOT_A")
    assert mgr.get_slot_state("SLOT_A") == SlotState.RETURNING_LOCKED
    now[0] += 1.25
    mgr.complete_return_to_slot("SLOT_A")
    assert mgr.get_slot_state("SLOT_A") == SlotState.READY_EMPTY

    # SLOT_A is now available again and handover_wait_ms == 1250
    assert mgr.acquire_loading_target() == ("SLOT_A", 0)
    assert mgr.consume_handover_wait_ms() == 1250


def test_illegal_slot_transitions_raise_value_error() -> None:
    mgr = SlotManager(tray_capacity=6)
    with pytest.raises(ValueError):
        mgr.mark_loaded_on_amr("SLOT_A")
    with pytest.raises(ValueError):
        mgr.complete_pocket_load("SLOT_A")


def test_corridor_mutex_skips_ng_zone_and_releases_on_exception() -> None:
    corridor = CorridorMutex()

    # NG_ZONE is outside Dobot workspace -> no lock acquired
    with corridor.acquire("SO101", "NG_ZONE") as locked:
        assert locked is False
        assert corridor.locked_by is None

    # SLOT_A acquires lock and always releases even on exception
    with pytest.raises(RuntimeError):
        with corridor.acquire("SO101", "SLOT_A") as locked:
            assert locked is True
            assert corridor.locked_by == "SO101"
            raise RuntimeError("simulated grasp failure")
    assert corridor.locked_by is None


def test_double_load_interlock_and_operator_slot_reset() -> None:
    mgr = SlotManager(tray_capacity=1)

    # Fill SLOT_A and load onto AMR
    assert mgr.acquire_loading_target() == ("SLOT_A", 0)
    assert mgr.complete_pocket_load("SLOT_A") == (1, True)
    assert mgr.claim_full_slot_for_handover() == "SLOT_A"
    mgr.mark_loaded_on_amr("SLOT_A")
    assert mgr.in_transit_slots() == {"SLOT_A": SlotState.ON_AMR}
    assert mgr.find_on_amr_slot() == "SLOT_A"

    # Fill SLOT_B -> FULL_WAIT, but claim must be blocked while SLOT_A is ON_AMR!
    assert mgr.acquire_loading_target() == ("SLOT_B", 0)
    assert mgr.complete_pocket_load("SLOT_B") == (1, True)
    assert mgr.claim_full_slot_for_handover() is None

    # Operator manual reset clears SLOT_A back to READY_EMPTY and unblocks SLOT_B handover
    prev = mgr.operator_reset_slot("SLOT_A")
    assert prev == SlotState.ON_AMR
    assert mgr.get_slot_state("SLOT_A") == SlotState.READY_EMPTY
    assert mgr.in_transit_slots() == {}
    assert mgr.claim_full_slot_for_handover() == "SLOT_B"

    # While SLOT_B is HANDOVER_LOCKED, find_on_amr_slot returns None
    assert mgr.find_on_amr_slot() is None

