"""Central CYCLE FSM orchestrator (F-B01) with NO_PART handling & 3-tier fault isolation."""
# 베어링 물류 셀 전체를 지휘하는 중앙 상태머신(CycleOrchestrator)와 데이터 구조, 작업셀 인터페이스/목업(가짜 부품)이 들어있은 파일임.
# 빈 슬롯 확인 -> 컨베이어 이송 -> 비전 검사 -> 로봇 픽앤 플레이스 -> 카운터/슬롯 갱신 및 에러 격리
from __future__ import annotations

import threading # 스레드
import time # 시간
from abc import ABC, abstractmethod # 추상클래스
from dataclasses import dataclass, field # 데이터 구조체
from typing import Any, Callable, Dict, List, Optional # 타입 힌트

from .edge_logger import FAIL_CODES, EdgeLogger
from .modbus_client import ConveyorClientBase, ConveyorError
from .slot_mutex import CorridorMutex, SlotManager


@dataclass
# 여러 변수를 한데 묶는 데이터 그릇 클래스를 간단하게 만들어주는 문법
class InspectResult: # 비전 검사 결과를 담음
    part_type: str 
    verdict: str
    glare_pixel_ratio: float
    pick_x_m: float
    pick_y_m: float
    pick_z_m: float
    step_ms: int
    fail_code: str = "NONE"
    # 부품 종류, 양/불 판정, 빛 반사 비율, 집을 좌표, 소요시간, 에러 코드

    @property # 결과.is_no_part처럼 변수처럼 값을 읽을 수 있게 해주는 기능
    def is_no_part(self) -> bool:
        """DEC-012 NO_PART convention: UNKNOWN + NONE + fail_code==NONE."""
        return (
            self.part_type == "UNKNOWN"
            and self.verdict == "NONE"
            and self.fail_code == "NONE"
        )
        # 부품이 UNKNOWN 판정이 NONE 에러가 NONE일 때 부품 없음 이라고 판단.


@dataclass
class PickPlaceGoal:
    part_type: str
    verdict: str
    target_slot: str
    pocket_idx: int
    pick_x_m: float
    pick_y_m: float
    pick_z_m: float
    pick_mode: str = "DETERMINISTIC"
    # 로봇에게 주게될 집기/놓기 목표 지시서

@dataclass
class PickPlaceResult:
    success: bool
    place_err_mm: float
    step_ms: int
    fail_code: str = "NONE"
    # 로봇이 작업을 마친 뒤 돌려주는 결과 보고서

@dataclass
class WorkOrder:
    run_id: str
    target_part_type: str = "608ZZ"
    tray_capacity: int = 6
    exp_tag: str = "dev_test"
    jig_ver: str = "v0_raw"
    # 이번 샐행의 작업 지시서(실행 ID, 목표 베어링 품번 기본값 "608ZZ", 트레이 칸 수 기본값 6, 실험태그, 지그 버전

class WorkcellAdapterBase(ABC):
    """Transport adapter for Part A workcell (/cell/inspect Service & /cell/pick_place Action)."""
    """작업셀 어댑터 추상 클래스와 테스트용 목업"""
    # inspect, pick_place, cancel_active 세 메서드를 구현해야한다고 정해 둔 설계 규격서(인터페이스)
    @abstractmethod
    def inspect(self, timeout_ms: int) -> InspectResult:
        """Call /cell/inspect Service with timeout."""

    @abstractmethod
    def pick_place(
        self,
        goal: PickPlaceGoal,
        timeout_ms: int,
        on_feedback: Optional[Callable[[str, float], None]] = None,
        # 로봇이 움직이는 중간 단계에 (현재 단계 문자역, 진행률 실수)를 알려주는 콜백 함수를 선택적으로 받을 수 있다는 뜻
    ) -> PickPlaceResult:
        """Call /cell/pick_place Action with timeout and feedback callback."""

    @abstractmethod
    def cancel_active(self) -> None:
        """Cancel any in-flight /cell/pick_place goal immediately."""


class MockWorkcellAdapter(WorkcellAdapterBase):
    """Deterministic mock workcell adapter for Gate 2 Mock E2E & unit testing."""
    """실제 카메라/로봇 없이 테스트 할 수 있게 만든 가짜 어댑터"""
    def __init__(
        self,
        scripted_inspects: Optional[List[InspectResult]] = None,
        scripted_places: Optional[List[PickPlaceResult]] = None,
        step_delay_ms: int = 0,
    ) -> None:
        # 미리 정해둔 검사 결과 목록(scripted_inspects)과 놓기 결과 목록(scripted_places)를 하나씩 꺼내쓰도록 준비
        self._inspects = list(scripted_inspects) if scripted_inspects else []
        self._places = list(scripted_places) if scripted_places else []
        self._step_delay_s = max(0, int(step_delay_ms)) / 1000.0
        self.inspect_calls = 0
        self.pick_place_goals: List[PickPlaceGoal] = []
        self.cancelled = False
        self._cancel_event = threading.Event()

    def inspect(self, timeout_ms: int) -> InspectResult:
        del timeout_ms # 목업에서는 제한시간을 안 쓰므로 '의도적으로 안쓰는 변수'로 표시
        self._cancel_event.clear()
        self.inspect_calls += 1
        if self._step_delay_s > 0.0:
            self._cancel_event.wait(timeout=self._step_delay_s)
        # 호출 횟수를 1 늘림
        if self._inspects:
            return self._inspects.pop(0)
            # 미리 넣어둔 검사 결과가 있으면 맨 앞부터 꺼냄
        return InspectResult(
            part_type="608ZZ",
            verdict="OK",
            glare_pixel_ratio=0.04,
            pick_x_m=0.195,
            pick_y_m=-0.010,
            pick_z_m=0.067,
            step_ms=max(120, int(round(self._step_delay_s * 1000))),
            fail_code="NONE",
        )
        # 없으면 기본 정상 결과를 돌려줌

    def pick_place(
        self,
        goal: PickPlaceGoal,
        timeout_ms: int,
        on_feedback: Optional[Callable[[str, float], None]] = None,
    ) -> PickPlaceResult:
        del timeout_ms
        self._cancel_event.clear()
        self.pick_place_goals.append(goal)
        # 받은 목표를 기록함
        half_delay = self._step_delay_s * 0.5
        if half_delay > 0.0:
            self._cancel_event.wait(timeout=half_delay)
        if on_feedback is not None:
            for phase, ratio in (
                ("APPROACH_PICK", 0.25),
                ("GRASP", 0.50),
                ("MOVE_PLACE", 0.75),
                ("RELEASE", 1.00),
            ):
                if phase == "MOVE_PLACE" and half_delay > 0.0:
                    self._cancel_event.wait(timeout=half_delay)
                on_feedback(phase, ratio)
                # 위의 4개 과정 순서로 중간 진행 상황을 알려줌
        if half_delay > 0.0 and not self._cancel_event.is_set():
            self._cancel_event.wait(timeout=half_delay)
        if self._places:
            return self._places.pop(0)
        return PickPlaceResult(
            success=True,
            place_err_mm=1.2,
            step_ms=max(650, int(round(self._step_delay_s * 1000))),
            fail_code="NONE",
        )

    def cancel_active(self) -> None:
        self.cancelled = True
        self._cancel_event.set()
        # cancel_active()가 불리면 취소됨을 기록


class CycleOrchestrator:
    """Central CYCLE state machine (STD 4.1) running on Master RPi (③)."""
    """마스터 라즈베리 파이에서 전체 사이크을 조율하는 핵심 클래스임"""
    """설정(config), 로거(logger), 슬롯 매니저(slot_manager), 통로 락(corridor_mutex), 컨베이어(conveyor), 작업셀(workcell), 작업지시(work_order)"""
    def __init__(
        self,
        config: Dict[str, Any],
        logger: EdgeLogger,
        slot_manager: SlotManager,
        corridor_mutex: CorridorMutex,
        conveyor: ConveyorClientBase,
        workcell: WorkcellAdapterBase,
        work_order: WorkOrder,
        on_state_change: Optional[Callable[[Dict[str, Any]], None]] = None,
        on_global_estop: Optional[Callable[[bool], None]] = None,
        monotonic_fn: Optional[Callable[[], float]] = None,
    ) -> None:
        self._config = config
        self._logger = logger
        self._slots = slot_manager
        self._corridor = corridor_mutex
        self._conveyor = conveyor
        self._workcell = workcell
        self._work_order = work_order
        self._on_state_change = on_state_change
        self._on_global_estop = on_global_estop
        self._monotonic = monotonic_fn or time.monotonic

        self._state_lock = threading.RLock()
        self.cell_state: str = "IDLE"
        self.amr_state: str = "WAIT_TRAY"
        self.running: bool = False
        self.paused: bool = False
        self.batch_paused: bool = False
        self.estop_latched: bool = False
        self.last_fail_code: str = "NONE"
        self.fail_event_seq: int = 0
        # 같은 스레드가 여러 번 잠글 수 있는 재진입 가능 락으로, 상태 변수를 안전하게 보호함.

        self._empty_step_streak: int = 0
        self._error_started_at: Optional[float] = None
        self._counters_by_part: Dict[str, int] = {
            "608ZZ": 0,
            "606ZZ": 0,
            "607ZZ": 0,
            "DUMMY_608": 0,
        }
        self._ok_total: int = 0
        self._ng_total: int = 0
        self._batches_done: int = 0

        timeouts = config.get("timeouts_ms", {})
        self._inspect_timeout_ms = int(timeouts.get("inspect_service", 3000))
        self._pick_place_timeout_ms = int(timeouts.get("pick_place_action", 15000))
        self._max_empty_steps = int(config.get("conveyor", {}).get("max_empty_steps", 3))
        # 연속 빈 스텝 횟수(_empty_step_streak), 에러 시작 시각(_error_started_at), 
        # 품번별/양품/불량/배치 카운터, 그리고 config 딕셔너리에서 가져온 타임아웃(3000ms, 15000ms)과 
        # 최대 빈 스텝 허용치(기본 3)를 초기화

    def apply_work_order(self, order: WorkOrder) -> tuple[bool, str]:
        """Apply new Work Order only when cell is IDLE/WAIT_AVAILABLE_SLOT."""
        with self._state_lock:
            if self.cell_state not in ("IDLE", "WAIT_AVAILABLE_SLOT"):
                return False, f"Cannot apply work order while cell_state={self.cell_state}"
            try:
                self._slots.set_tray_capacity(order.tray_capacity)
                self._logger.update_work_order(
                    run_id=order.run_id,
                    exp_tag=order.exp_tag,
                    jig_ver=order.jig_ver,
                )
            except ValueError as exc:
                return False, str(exc)
            self._work_order = order
            self._logger.log_event(
                state=self.cell_state,
                event="WORK_ORDER_APPLIED",
                step_ms=0,
                fail_code="NONE",
                meta={
                    "target_part_type": order.target_part_type,
                    "tray_capacity": order.tray_capacity,
                },
            )
            self._emit_snapshot()
            return True, "Work order applied on RPi master"
            # 셀이 "IDLE"이거나 "WAIT_AVAILABLE_SLOT"일 때만 새 작업지시(WorkOrder)를 반영함. 작업 중에는 바꾸지 못하게 (False, 메시지)를 돌려줌.
            # 트레이 용량과 로거 정보를 갱신한 뒤 이벤트를 기록하고, 상태 스냅샷을 외부(_emit_snapshot())에 알림
    
    def handle_operator_cmd( # 작업자 명령
        self,
        command: str,
        target_fsm: str = "ALL",
        operator_note: str = "",
    ) -> tuple[bool, str]:
        """Handle OT-only /cell/operator_cmd lifecycle commands (ROS-SRV-04)."""
        cmd = command.upper().strip()
        target = (target_fsm or "ALL").upper().strip()
        with self._state_lock:
            if cmd == "START":
                if self.estop_latched:
                    return False, "E-Stop is latched. Send CLEAR_ESTOP before START."
                self.running = True
                if target in ("ALL", "CYCLE"):
                    self.paused = False
                if target in ("ALL", "BATCH"):
                    self.batch_paused = False
                self._empty_step_streak = 0
                self._logger.log_event(
                    state=self.cell_state,
                    event="OPERATOR_START",
                    meta={"target_fsm": target_fsm, "note": operator_note},
                )
                self._emit_snapshot()
                return True, "Cell started"
                # command.upper().strip(): 대문자로 바꾸고 앞뒤 공백을 없애서 "start " 같은 입력도 "START"로 통일합니다.
                # START: 비상정지(estop_latched)가 걸려 있지 않다면 running = True, paused = False로 바꾸고 빈 스텝 카운터를 0으로 초기화합니다.
            
            if cmd == "PAUSE":
                if target in ("ALL", "CYCLE"):
                    self.paused = True
                if target in ("ALL", "BATCH"):
                    self.batch_paused = True
                self._logger.log_event(
                    state=self.cell_state,
                    event="OPERATOR_PAUSE",
                    meta={"target_fsm": target_fsm, "note": operator_note},
                )
                self._emit_snapshot()
                return True, "Cell paused"

            if cmd == "RESUME":
                if self.estop_latched or self.cell_state == "ERROR":
                    return False, f"Cannot RESUME in state={self.cell_state}, estop={self.estop_latched}"
                if target in ("ALL", "CYCLE"):
                    self.paused = False
                if target in ("ALL", "BATCH"):
                    self.batch_paused = False
                self._empty_step_streak = 0
                self._logger.log_event(
                    state=self.cell_state,
                    event="OPERATOR_RESUME",
                    meta={"target_fsm": target_fsm, "note": operator_note},
                )
                self._emit_snapshot()
                return True, "Cell resumed"
                # 비상정지나 ERROR상태가 아닐 때만 paused = False로 풀어 재개
            if cmd == "ESTOP":
                self.trigger_global_estop(reason=operator_note or "OPERATOR_ESTOP")
                return True, "Global E-Stop triggered"
                # 전체 비상정지를 실행
            if cmd == "CLEAR_ESTOP":
                if not self.estop_latched:
                    return True, "E-Stop was already clear"
                self.estop_latched = False
                if self._on_global_estop is not None:
                    self._on_global_estop(False)
                self._logger.log_event(
                    state=self.cell_state,
                    event="ESTOP_CLEARED",
                    meta={"note": operator_note},
                )
                self._emit_snapshot()
                return True, "E-Stop cleared; send CONFIRM_RECOVERY or START"
                # 비상 정지 잠금을 풀고 콜백에 False를 알려 CONFIRM_RECOVERY or START 를 받음
            if cmd == "CONFIRM_RECOVERY":
                if self.estop_latched:
                    return False, "Clear E-Stop first via CLEAR_ESTOP"
                if self.cell_state not in ("ERROR", "RECOVERING"):
                    return False, f"Cell is not in ERROR/RECOVERING (current={self.cell_state})"
                recovery_ms = self._complete_recovery(note=operator_note)
                return True, f"Recovered to IDLE (recovery_ms={recovery_ms})"
                # 비상정지가 풀려있고 ERROR or RECOVERING상태일 때 복구 완료 처리하고 IDLE로 되돌림
            if cmd == "CONFIRM_UNLOAD":
                self._logger.log_event(
                    state=self.amr_state,
                    event="OPERATOR_CONFIRM_UNLOAD",
                    meta={"note": operator_note},
                )
                self._emit_snapshot()
                return True, "Unload confirmation logged"
                # 물류로봇 하역 확인 이벤트를 남김

            return False, f"Unknown operator command: {command}"

    def trigger_global_estop(self, reason: str = "GLOBAL_ESTOP") -> None:
        """Tier-3 Global E-Stop: halt conveyor, cancel SO-101 action, broadcast /cell/emergency_stop=True."""
        with self._state_lock:
            self.estop_latched = True
            self.running = False
            self._conveyor.emergency_stop()
            self._workcell.cancel_active()
            if self._on_global_estop is not None:
                self._on_global_estop(True)
            self._enter_error("COM_TIMEOUT", event="GLOBAL_ESTOP", meta={"reason": reason})
        # 가장 높은 단계의 비상정지임. 잠금(estop_latched = True)과 정지(running = False)를 걸고, 
        # 컨베이어 비상정지·로봇 동작 취소·외부 비상정지 알림(True)을 실행한 뒤 ERROR 상태로 진입
    def run_one_cycle(self, pick_mode: str = "DETERMINISTIC") -> str:
        """Execute a single deterministic STD 4.1 cycle step. Returns terminal outcome tag."""
        with self._state_lock:
            if self.estop_latched or self.paused or self.cell_state in ("ERROR", "RECOVERING"):
                return f"BLOCKED:{self.cell_state}"
        # 비상정지 중이거나, 일시정지 중이거나, ERROR/RECOVERING 상태면 사이클을 돌리지 않고 "BLOCKED:상태"를 반환
        
        # 1. Check slot availability BEFORE feeding conveyor (prevents empty-table placement)
        target = self._slots.acquire_loading_target()
        if target is None:
            if self.cell_state != "WAIT_AVAILABLE_SLOT":
                self._set_state("WAIT_AVAILABLE_SLOT", "WAIT_SLOT_ENTER")
            return "WAIT_AVAILABLE_SLOT"

        target_slot, pocket_idx = target
        handover_wait_ms = self._slots.consume_handover_wait_ms()
        if self.cell_state == "WAIT_AVAILABLE_SLOT":
            self._set_state(
                "IDLE",
                "WAIT_SLOT_EXIT",
                step_ms=handover_wait_ms,
                meta={"handover_wait_ms": handover_wait_ms, "target_slot": target_slot},
            )

        cycle_started = self._monotonic()
        # 컨베이어를 돌리기 전에 빈 트레이 슬롯·포켓이 있는지 먼저 확인합니다. 없으면 WAIT_AVAILABLE_SLOT 상태로 바꾸고 "WAIT_AVAILABLE_SLOT"을 반환
        # 자리가 있으면 target_slot(예: "SLOT_A")과 pocket_idx(예: 0)를 꺼내고, 그동안 기다린 시간(handover_wait_ms)을 가져온 뒤 WAIT_AVAILABLE_SLOT에서 IDLE로 복귀
        
        # 2. Conveyor 4-Phase stop-and-pick feed
        try:
            feed_ms = self._conveyor.step_feed()
            self._logger.log_event(
                state="IDLE",
                event="CONVEYOR_STEP_DONE",
                step_ms=feed_ms,
                meta={"target_slot": target_slot, "pocket_idx": pocket_idx},
            )
        except ConveyorError as exc:
            self._enter_error(exc.fail_code, event="CONVEYOR_ERROR", meta={"detail": str(exc)})
            return f"ERROR:{exc.fail_code}"
        # 컨베이어를 한 스텝 이송(step_feed()). ConveyorError가 발생하면 에러 상태로 들어가고 "ERROR:에러코드"를 반환.
        with self._state_lock:
            if self.estop_latched or self.cell_state in ("ERROR", "RECOVERING"):
                return f"BLOCKED:{self.cell_state}"
            
        # 3. Overhead Vision Inspect (/cell/inspect)
        self._set_state("INSPECT", "INSPECT_START")
        try:
            inspect_res = self._workcell.inspect(timeout_ms=self._inspect_timeout_ms)
        except TimeoutError as exc:
            self._enter_error("COM_TIMEOUT", event="INSPECT_TIMEOUT", meta={"detail": str(exc)})
            return "ERROR:COM_TIMEOUT"
            # 상태를 "INSPECT"로 바꾸고 비전 검사를 요청. 시간 초과(TimeoutError)가 나면 "COM_TIMEOUT" 에러로 처리.
        with self._state_lock:
            if self.estop_latched or self.cell_state in ("ERROR", "RECOVERING"):
                return f"BLOCKED:{self.cell_state}"
            
        # 3a. DEC-012 NO_PART (empty conveyor) rule: no PickPlace, no runs.csv pollution
        if inspect_res.is_no_part:
            self._empty_step_streak += 1
            self._logger.log_event(
                state="INSPECT",
                event="NO_PART_DETECTED",
                step_ms=inspect_res.step_ms,
                meta={"streak": self._empty_step_streak, "max_empty_steps": self._max_empty_steps},
            )
            self._set_state("IDLE", "NO_PART_RETURN_IDLE")
            if self._empty_step_streak >= self._max_empty_steps:
                self.paused = True
                self._logger.log_event(
                    state="IDLE",
                    event="NO_PART_WAIT",
                    meta={"streak": self._empty_step_streak},
                )
                self._emit_snapshot()
                return "NO_PART_WAIT"
            return "NO_PART_RETRY"

        self._empty_step_streak = 0
        # 컨베이어가 비어 있어(is_no_part == True) 부품이 없으면 집기 동작과 사이클 기록을 건너뛰고 IDLE로 돌아감.
        # 빈 스텝이 최대 허용 횟수(_max_empty_steps) 이상 쌓이면 자동으로 paused = True로 두고 "NO_PART_WAIT"을, 그 전까지는 "NO_PART_RETRY"를 반환합니다. 부품이 잡히면 연속 빈 스텝을 0으로 리셋


        # 3b. Cycle Local Fault (VIS_GLARE_FAIL / CAL_MARKER_MISS / COM_TIMEOUT) -> does NOT stop Dobot/TB3
        if inspect_res.fail_code != "NONE":
            fail_code = inspect_res.fail_code if inspect_res.fail_code in FAIL_CODES else "VIS_GLARE_FAIL"
            self._enter_error(
                fail_code,
                event="INSPECT_FAILED",
                step_ms=inspect_res.step_ms,
                meta={"glare_pixel_ratio": inspect_res.glare_pixel_ratio},
            )
            total_ms = self._elapsed_ms(cycle_started)
            self._logger.log_cycle(
                part_type=inspect_res.part_type or "UNKNOWN",
                verdict="NG",
                total_ms=total_ms,
                handover_wait_ms=handover_wait_ms,
                recovery_ms=0,
                place_err_mm=None,
                fail_code=fail_code,
            )
            return f"ERROR:{fail_code}"
        # 검사 자체에서 불량 판정이 아니라 에러 코드(fail_code != "NONE")가 떴을 때의 처리
        # 허용 목록(FAIL_CODES)에 없으면 "VIS_GLARE_FAIL"로 fallback 한 뒤 에러 진입, 사이클 로그 기록, "ERROR:에러코드" 반환을 수행
        
        self._logger.log_event(
            state="INSPECT",
            event="INSPECT_DONE",
            step_ms=inspect_res.step_ms,
            meta={
                "part_type": inspect_res.part_type,
                "verdict": inspect_res.verdict,
                "glare_pixel_ratio": inspect_res.glare_pixel_ratio,
                "pick_xyz": [inspect_res.pick_x_m, inspect_res.pick_y_m, inspect_res.pick_z_m],
            },
        )

        # 4. Route OK target part -> SLOT_A/B; NG or mismatched part_type -> NG_ZONE
        is_target_ok = (
            inspect_res.verdict == "OK"
            and inspect_res.part_type == self._work_order.target_part_type
        )
        effective_slot = target_slot if is_target_ok else "NG_ZONE"
        effective_pocket = pocket_idx if is_target_ok else -1
        place_state = "PLACE_OK" if is_target_ok else "PLACE_NG"
        # 검사 완료를 로그에 남긴 뒤, 판정이 "OK"이고 작업지시의 목표 품번(target_part_type)과 일치할 때만 is_target_ok를 True로 둠
        # 양품이면 할당받은 target_slot과 pocket_idx에 놓고(PLACE_OK), 불량이거나 다른 품번이면 "NG_ZONE"(pocket_idx = -1)으로 보냄(PLACE_NG).
        
        goal = PickPlaceGoal(
            part_type=inspect_res.part_type,
            verdict=inspect_res.verdict if is_target_ok else "NG",
            target_slot=effective_slot,
            pocket_idx=effective_pocket,
            pick_x_m=inspect_res.pick_x_m,
            pick_y_m=inspect_res.pick_y_m,
            pick_z_m=inspect_res.pick_z_m,
            pick_mode=pick_mode,
        )

        def _on_feedback(phase: str, ratio: float) -> None:
            if phase == "MOVE_PLACE" and self.cell_state == "PICK" and not self.estop_latched:
                self._set_state(place_state, "ACTION_MOVE_PLACE", meta={"progress": ratio})
        # PickPlaceGoal 객체를 만들고, 로봇 이동 중 "MOVE_PLACE" 단계에 들어가면 cell_state를 "PLACE_OK" 또는 "PLACE_NG"로 바꾸는 내부 피드백 함수 _on_feedback을 정의

        self._set_state("PICK", "PICK_PLACE_START", meta={"target_slot": effective_slot, "pocket_idx": effective_pocket})
        try:
            with self._corridor.acquire(
                actor="SO101",
                target_slot=effective_slot,
                timeout_s=self._pick_place_timeout_ms / 1000.0,
            ):
                place_res = self._workcell.pick_place(
                    goal=goal,
                    timeout_ms=self._pick_place_timeout_ms,
                    on_feedback=_on_feedback,
                )
        except TimeoutError as exc:
            self._enter_error("COM_TIMEOUT", event="PICK_PLACE_TIMEOUT", meta={"detail": str(exc)})
            self._logger.log_cycle(
                part_type=inspect_res.part_type,
                verdict="NG",
                total_ms=self._elapsed_ms(cycle_started),
                handover_wait_ms=handover_wait_ms,
                recovery_ms=0,
                place_err_mm=None,
                fail_code="COM_TIMEOUT",
            )
            return "ERROR:COM_TIMEOUT"
        # "PICK" 상태로 들어가며, "SO101" 로봇이 effective_slot 통로/영역의 락(_corridor.acquire)을 잡은 상태에서 pick_place를 실행
        # 타임아웃이 나면 "COM_TIMEOUT" 에러를 기록하고 종료
        with self._state_lock:
            if self.estop_latched or self.cell_state in ("ERROR", "RECOVERING"):
                return f"BLOCKED:{self.cell_state}"

        if not place_res.success or place_res.fail_code != "NONE":
            fail_code = place_res.fail_code if place_res.fail_code in FAIL_CODES and place_res.fail_code != "NONE" else "JIG_GRASP_FAIL"
            self._enter_error(
                fail_code,
                event="PICK_PLACE_FAILED",
                step_ms=place_res.step_ms,
                meta={"target_slot": effective_slot, "pocket_idx": effective_pocket},
            )
            self._logger.log_cycle(
                part_type=inspect_res.part_type,
                verdict="NG",
                total_ms=self._elapsed_ms(cycle_started),
                handover_wait_ms=handover_wait_ms,
                recovery_ms=0,
                place_err_mm=place_res.place_err_mm,
                fail_code=fail_code,
            )
            return f"ERROR:{fail_code}"
        # 픽앤플레이스가 실패(success=False)했거나 fail_code가 있으면 에러 코드(기본 "JIG_GRASP_FAIL")를 기록하고 "ERROR:에러코드"를 반환

        # 5. Update counters & Slot Ownership FSM
        with self._state_lock:
            if inspect_res.part_type in self._counters_by_part:
                self._counters_by_part[inspect_res.part_type] += 1
            if is_target_ok:
                self._ok_total += 1
            else:
                self._ng_total += 1

        became_full = False
        new_count = 0
        if is_target_ok:
            new_count, became_full = self._slots.complete_pocket_load(target_slot)

        total_ms = self._elapsed_ms(cycle_started)
        self._logger.log_cycle(
            part_type=inspect_res.part_type,
            verdict="OK" if is_target_ok else "NG",
            total_ms=total_ms,
            handover_wait_ms=handover_wait_ms,
            recovery_ms=0,
            place_err_mm=place_res.place_err_mm,
            fail_code="NONE",
        )

        if became_full:
            self._set_state(
                "TRAY_FULL_EVENT",
                "TRAY_FULL",
                step_ms=place_res.step_ms,
                meta={
                    "slot": target_slot,
                    "count": new_count,
                    "target_slot": effective_slot,
                    "pocket_idx": effective_pocket,
                    "place_err_mm": place_res.place_err_mm,
                },
            )
            self._set_state("IDLE", "CYCLE_COMPLETE_SWITCH_SLOT")
            return f"TRAY_FULL:{target_slot}"

        self._set_state(
            "IDLE",
            "CYCLE_COMPLETE",
            step_ms=place_res.step_ms,
            meta={
                "target_slot": effective_slot,
                "pocket_idx": effective_pocket,
                "place_err_mm": place_res.place_err_mm,
            },
        )
        return "CYCLE_OK" if is_target_ok else "CYCLE_NG"
        # 성공적으로 놓았으면 품번별 카운터와 _ok_total/_ng_total을 올리고, 양품(is_target_ok)인 경우 슬롯 적재 완료(complete_pocket_load)를 호출
        # 사이클 전체 소요 시간(total_ms)을 로그에 남기고, 트레이가 가득 찼으면(became_full) "TRAY_FULL_EVENT" → "IDLE"을 거쳐 "TRAY_FULL:슬롯명"을, 아니면 "IDLE"로 복귀하며 "CYCLE_OK" 또는 "CYCLE_NG"를 반환

    def state_snapshot(self) -> Dict[str, Any]:
        """Build state snapshot matching API-08/API-09 SSE schema."""
        with self._state_lock:
            return {
                "timestamp": self._logger.verify_ntp_clock().isoformat(timespec="milliseconds"),
                "run_id": self._work_order.run_id,
                "exp_tag": self._work_order.exp_tag,
                "mode": self._logger.mode,
                "cell_state": self.cell_state,
                "amr_state": self.amr_state,
                "slots": self._slots.snapshot(),
                "corridor_locked_by": self._corridor.locked_by,
                "counters": {
                    "by_part_type": dict(self._counters_by_part),
                    "ok_total": self._ok_total,
                    "ng_total": self._ng_total,
                    "batches_done": self._batches_done,
                },
                "amr_dock": {
                    "dock_pos_err_mm": None,
                    "dock_yaw_err_deg": None,
                    "retries_used": 0,
                },
                "last_fail_code": self.last_fail_code,
                "fail_event_seq": self.fail_event_seq,
                "running": self.running,
                "paused": self.paused,
                "batch_paused": self.batch_paused,
                "estop_latched": self.estop_latched,
            }
    # 외부 API나 대시보드에 보낼 현재 전체 상태 요약 딕셔너리를 만듬
    # 카운터는 원본이 밖에서 수정되지 않게 dict(self._counters_by_part)로 복사해서 넣음

    """앞에 밑줄(_)이 붙은 메서드는 클래스 내부에서만 쓰려고 만든 보조 함수"""
    def _set_state(
        self,
        next_state: str,
        event: str,
        step_ms: int = 0,
        fail_code: str = "NONE",
        meta: Optional[Dict[str, Any]] = None,
    ) -> None:
        with self._state_lock:
            self.cell_state = next_state
            self._logger.log_event(
                state=next_state,
                event=event,
                step_ms=step_ms,
                fail_code=fail_code,
                meta=meta,
            )
            self._emit_snapshot()
    # _set_state: 상태를 바꾸고 → 이벤트 로그를 남기고 → 스냅샷을 내보내는 3단 세트를 한 번에 처리
    
    def _enter_error(
        self,
        fail_code: str,
        event: str,
        step_ms: int = 0,
        meta: Optional[Dict[str, Any]] = None,
    ) -> None:
        with self._state_lock:
            self.last_fail_code = fail_code
            self.fail_event_seq += 1
            self._error_started_at = self._monotonic()
            self._set_state("ERROR", event, step_ms=step_ms, fail_code=fail_code, meta=meta)
    # _enter_error: 마지막 에러 코드와 에러 발생 순번(fail_event_seq)을 올리고, 에러 시작 시각을 기록한 뒤 "ERROR" 상태로 전환

    def _complete_recovery(self, note: str = "") -> int:
        with self._state_lock:
            resolved_fail_code = self.last_fail_code
            self._set_state(
                "RECOVERING",
                "RECOVERY_START",
                meta={"note": note, "resolved_fail_code": resolved_fail_code},
            )
            recovery_ms = 0
            if self._error_started_at is not None:
                recovery_ms = self._elapsed_ms(self._error_started_at)
                self._error_started_at = None
            self.last_fail_code = "NONE"
            self._set_state(
                "IDLE",
                "RECOVERY_DONE",
                step_ms=recovery_ms,
                meta={
                    "recovery_ms": recovery_ms,
                    "note": note,
                    "resolved_fail_code": resolved_fail_code,
                },
            )
            return recovery_ms
    # _complete_recovery: "RECOVERING"을 거쳐 에러가 난 뒤부터 지금까지 걸린 복구 시간(recovery_ms)을 계산하고, last_fail_code를 "NONE"으로 되돌린 뒤 "IDLE"로 복귀

    def _elapsed_ms(self, started: float) -> int:
        return max(0, int(round((self._monotonic() - started) * 1000.0)))
    # _elapsed_ms: 시작 시각(started)부터 현재까지의 경과 시간을 밀리초(ms) 정수로 환산하며, 음수가 되지 않게 max(0, ...)으로 감쌈

    def log_operator_slot_event(
        self,
        event: str,
        slot_name: str,
        prev_state: str,
        note: str = "",
    ) -> None:
        """Record an operator slot recovery/reset event and emit an updated snapshot."""
        with self._state_lock:
            self._logger.log_event(
                state=self.cell_state,
                event=event,
                step_ms=0,
                fail_code="NONE",
                meta={"slot": slot_name, "prev_state": prev_state, "note": note},
            )
            self._emit_snapshot()

    def _emit_snapshot(self) -> None:
        if self._on_state_change is not None:
            self._on_state_change(self.state_snapshot())
    # _emit_snapshot: 상태 변경 콜백(_on_state_change)이 등록되어 있으면 최신 스냅샷을 전달