"""6-state Slot Ownership FSM (F-B02) and overhead Corridor Mutex (F-B03)."""

from __future__ import annotations

import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass
from enum import Enum
from typing import Callable, Dict, Iterator, Optional, Tuple


class SlotState(str, Enum):
    """Official 6-state Slot Ownership FSM (DEC-011 / DEC-012 unified enum)."""

    READY_EMPTY = "READY_EMPTY"
    LOADING = "LOADING"
    FULL_WAIT = "FULL_WAIT"
    HANDOVER_LOCKED = "HANDOVER_LOCKED"
    ON_AMR = "ON_AMR"
    RETURNING_LOCKED = "RETURNING_LOCKED"


SLOT_STATES = tuple(s.value for s in SlotState)
SLOT_NAMES = ("SLOT_A", "SLOT_B")
CORRIDOR_SLOTS = frozenset(SLOT_NAMES)
IN_TRANSIT_SLOT_STATES = frozenset(
    {SlotState.HANDOVER_LOCKED, SlotState.ON_AMR, SlotState.RETURNING_LOCKED}
)

ALLOWED_SLOT_TRANSITIONS: Dict[SlotState, frozenset[SlotState]] = {
    SlotState.READY_EMPTY: frozenset({SlotState.LOADING}),
    SlotState.LOADING: frozenset({SlotState.FULL_WAIT, SlotState.READY_EMPTY}),
    SlotState.FULL_WAIT: frozenset({SlotState.HANDOVER_LOCKED}),
    SlotState.HANDOVER_LOCKED: frozenset({SlotState.ON_AMR, SlotState.FULL_WAIT}),
    SlotState.ON_AMR: frozenset({SlotState.RETURNING_LOCKED}),
    SlotState.RETURNING_LOCKED: frozenset({SlotState.READY_EMPTY, SlotState.ON_AMR}),
}


@dataclass
class SlotRecord:
    name: str
    capacity: int
    state: SlotState = SlotState.READY_EMPTY
    count: int = 0

    def transition(self, next_state: SlotState) -> None:
        if next_state == self.state:
            return
        allowed = ALLOWED_SLOT_TRANSITIONS[self.state]
        if next_state not in allowed:
            raise ValueError(
                f"Illegal slot transition on {self.name}: {self.state.value} -> {next_state.value}"
            )
        self.state = next_state


class SlotManager:
    """Single-owner manager for SLOT_A and SLOT_B 6-state FSM and WAIT_AVAILABLE_SLOT timing."""

    def __init__(
        self,
        tray_capacity: int = 6,
        monotonic_fn: Optional[Callable[[], float]] = None,
    ) -> None:
        if not 1 <= tray_capacity <= 6:
            raise ValueError(f"tray_capacity must be 1..6, got {tray_capacity}")
        self._lock = threading.RLock()
        self._monotonic = monotonic_fn or time.monotonic
        self._capacity = tray_capacity
        self._slots: Dict[str, SlotRecord] = {
            name: SlotRecord(name=name, capacity=tray_capacity) for name in SLOT_NAMES
        }
        self._active_loading_slot: Optional[str] = None
        self._wait_started_at: Optional[float] = None

    @property
    def tray_capacity(self) -> int:
        with self._lock:
            return self._capacity

    def set_tray_capacity(self, capacity: int) -> None:
        """Update tray capacity when neither slot is actively loading."""
        if not 1 <= capacity <= 6:
            raise ValueError(f"tray_capacity must be 1..6, got {capacity}")
        with self._lock:
            for slot in self._slots.values():
                if slot.count >= capacity and slot.state == SlotState.LOADING:
                    raise ValueError(
                        f"Cannot shrink capacity to {capacity} while {slot.name} has {slot.count} items"
                    )
            self._capacity = capacity
            for slot in self._slots.values():
                slot.capacity = capacity

    def acquire_loading_target(self) -> Optional[Tuple[str, int]]:
        """Return (slot_name, next_pocket_idx) or None if both slots are unavailable.

        When returning None, starts the WAIT_AVAILABLE_SLOT timer to measure handover_wait_ms.
        """
        with self._lock:
            # 1. Continue filling an already-LOADING slot if it still has space
            if self._active_loading_slot is not None:
                active = self._slots[self._active_loading_slot]
                if active.state == SlotState.LOADING and active.count < active.capacity:
                    return active.name, active.count
                self._active_loading_slot = None

            for name in SLOT_NAMES:
                slot = self._slots[name]
                if slot.state == SlotState.LOADING and slot.count < slot.capacity:
                    self._active_loading_slot = name
                    return name, slot.count

            # 2. Switch seamlessly to a READY_EMPTY slot
            for name in SLOT_NAMES:
                slot = self._slots[name]
                if slot.state == SlotState.READY_EMPTY:
                    slot.transition(SlotState.LOADING)
                    slot.count = 0
                    self._active_loading_slot = name
                    return name, 0

            # 3. Both slots occupied (FULL_WAIT / HANDOVER_LOCKED / ON_AMR / RETURNING_LOCKED)
            if self._wait_started_at is None:
                self._wait_started_at = self._monotonic()
            return None

    def is_waiting_for_slot(self) -> bool:
        with self._lock:
            return self._wait_started_at is not None

    def consume_handover_wait_ms(self) -> int:
        """Return accumulated WAIT_AVAILABLE_SLOT duration (ms) and clear the timer."""
        with self._lock:
            if self._wait_started_at is None:
                return 0
            elapsed_ms = int(round((self._monotonic() - self._wait_started_at) * 1000.0))
            self._wait_started_at = None
            return max(0, elapsed_ms)

    def complete_pocket_load(self, slot_name: str) -> Tuple[int, bool]:
        """Increment count after SO-101 confirms OK placement. Returns (new_count, became_full)."""
        with self._lock:
            slot = self._get_slot(slot_name)
            if slot.state != SlotState.LOADING:
                raise ValueError(
                    f"Cannot complete pocket load on {slot_name} in state {slot.state.value}"
                )
            if slot.count >= slot.capacity:
                raise ValueError(f"Slot {slot_name} already at capacity {slot.capacity}")
            slot.count += 1
            became_full = slot.count >= slot.capacity
            if became_full:
                slot.transition(SlotState.FULL_WAIT)
                if self._active_loading_slot == slot_name:
                    self._active_loading_slot = None
            return slot.count, became_full

    def claim_full_slot_for_handover(self) -> Optional[str]:
        """Claim a FULL_WAIT slot for Dobot LOAD_TO_AMR only if no tray is currently in transit."""
        with self._lock:
            if any(self._slots[n].state in IN_TRANSIT_SLOT_STATES for n in SLOT_NAMES):
                return None
            for name in SLOT_NAMES:
                slot = self._slots[name]
                if slot.state == SlotState.FULL_WAIT:
                    slot.transition(SlotState.HANDOVER_LOCKED)
                    return name
            return None

    def in_transit_slots(self) -> Dict[str, SlotState]:
        """Return slots whose trays are currently engaged with Dobot or TB3 AMR."""
        with self._lock:
            return {
                name: self._slots[name].state
                for name in SLOT_NAMES
                if self._slots[name].state in IN_TRANSIT_SLOT_STATES
            }

    def find_on_amr_slot(self, slot_name: Optional[str] = None) -> Optional[str]:
        """Find an ON_AMR slot eligible for TB3 return resume (blocked if Dobot is mid-handover)."""
        with self._lock:
            if any(
                self._slots[n].state in (SlotState.HANDOVER_LOCKED, SlotState.RETURNING_LOCKED)
                for n in SLOT_NAMES
            ):
                return None
            if slot_name:
                slot = self._get_slot(slot_name)
                return slot_name if slot.state == SlotState.ON_AMR else None
            for name in SLOT_NAMES:
                if self._slots[name].state == SlotState.ON_AMR:
                    return name
            return None

    def operator_reset_slot(self, slot_name: str) -> SlotState:
        """Explicit operator manual recovery: force a cleared tray slot back to READY_EMPTY (count=0)."""
        with self._lock:
            slot = self._get_slot(slot_name)
            prev_state = slot.state
            slot.state = SlotState.READY_EMPTY
            slot.count = 0
            if self._active_loading_slot == slot_name:
                self._active_loading_slot = None
            return prev_state

    def mark_loaded_on_amr(self, slot_name: str) -> None:
        """Transition HANDOVER_LOCKED -> ON_AMR after Dobot finishes LOAD_TO_AMR."""
        with self._lock:
            self._get_slot(slot_name).transition(SlotState.ON_AMR)

    def rollback_handover_to_full_wait(self, slot_name: str) -> None:
        """Safe rollback on LOAD_ERROR so Batch FSM can retry loading."""
        with self._lock:
            self._get_slot(slot_name).transition(SlotState.FULL_WAIT)

    def begin_return_to_slot(self, slot_name: str) -> None:
        """Transition ON_AMR -> RETURNING_LOCKED when Waffle Pi completes RETURN_DOCKED."""
        with self._lock:
            self._get_slot(slot_name).transition(SlotState.RETURNING_LOCKED)

    def rollback_return_to_on_amr(self, slot_name: str) -> None:
        """Safe rollback on RETURN_HANDOVER_ERROR so Dobot can retry return."""
        with self._lock:
            self._get_slot(slot_name).transition(SlotState.ON_AMR)

    def complete_return_to_slot(self, slot_name: str) -> None:
        """Transition RETURNING_LOCKED -> READY_EMPTY and zero out count."""
        with self._lock:
            slot = self._get_slot(slot_name)
            slot.transition(SlotState.READY_EMPTY)
            slot.count = 0

    def get_slot_state(self, slot_name: str) -> SlotState:
        with self._lock:
            return self._get_slot(slot_name).state

    def snapshot(self) -> Dict[str, Dict[str, object]]:
        """Serialize slot states matching API-08/API-09 SSE schema."""
        with self._lock:
            return {
                name: {
                    "fsm": slot.state.value,
                    "count": slot.count,
                    "capacity": slot.capacity,
                }
                for name, slot in self._slots.items()
            }

    def _get_slot(self, slot_name: str) -> SlotRecord:
        if slot_name not in self._slots:
            raise ValueError(f"Unknown slot '{slot_name}'. Expected SLOT_A or SLOT_B")
        return self._slots[slot_name]


class CorridorMutex:
    """Overhead tray-corridor mutex preventing SO-101 & Dobot aerial collisions (F-B03).

    Per DEC-012, NG_ZONE is outside Dobot's workspace and never acquires the corridor lock.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._meta_lock = threading.Lock()
        self._owner: Optional[str] = None

    @property
    def locked_by(self) -> Optional[str]:
        with self._meta_lock:
            return self._owner

    @contextmanager
    def acquire(
        self,
        actor: str,
        target_slot: str,
        timeout_s: float = 20.0,
    ) -> Iterator[bool]:
        """Acquire corridor lock for SLOT_A/SLOT_B; no-op for NG_ZONE."""
        if target_slot not in CORRIDOR_SLOTS:
            yield False
            return

        acquired = self._lock.acquire(timeout=timeout_s)
        if not acquired:
            raise TimeoutError(
                f"CorridorMutex timeout ({timeout_s}s) for actor={actor} on {target_slot}"
            )
        with self._meta_lock:
            self._owner = actor
        try:
            yield True
        finally:
            with self._meta_lock:
                self._owner = None
            self._lock.release()
