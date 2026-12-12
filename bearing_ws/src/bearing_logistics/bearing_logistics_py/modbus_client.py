"""Modbus TCP 4-Phase Req/Ack conveyor client (MOD-01/MOD-02, DEC-012)."""

from __future__ import annotations

import time
from abc import ABC, abstractmethod
from typing import Callable, Optional

# Holding register addresses (Port 5020, Part A server)
REG_CMD = 0       # Write-only by Part B (0=STOP/IDLE, 1=STEP_REQ, 2=CONST_FUTURE)
REG_STATUS = 1    # Write-only by Part A (0=IDLE, 1=MOVING, 2=FAULT, 3=DONE)

CMD_STOP = 0
CMD_STEP_REQ = 1

STATUS_IDLE = 0
STATUS_MOVING = 1
STATUS_FAULT = 2
STATUS_DONE = 3


class ConveyorError(RuntimeError):
    """Base error for conveyor communication/execution."""

    fail_code: str = "COM_TIMEOUT"


class ConveyorTimeoutError(ConveyorError):
    fail_code: str = "COM_TIMEOUT"


class ConveyorFaultError(ConveyorError):
    fail_code: str = "JIG_GRASP_FAIL"


class ConveyorClientBase(ABC):
    """Mode-independent conveyor interface (real / sim / mock)."""

    @abstractmethod
    def reset_startup(self) -> None:
        """Reset reg[0]=0 on startup to eliminate crash-restart rising-edge deadlocks."""

    @abstractmethod
    def step_feed(self) -> int:
        """Execute one 4-Phase Req/Ack stop-and-pick feed step. Returns elapsed ms."""

    @abstractmethod
    def emergency_stop(self) -> None:
        """Immediately write reg[0]=0 to halt conveyor motion."""


class MockConveyorClient(ConveyorClientBase):
    """Deterministic mock conveyor supporting fault/timeout injection for unit & E2E tests."""

    def __init__(
        self,
        step_delay_ms: int = 10,
        inject_timeout: bool = False,
        inject_fault: bool = False,
    ) -> None:
        self.step_delay_ms = step_delay_ms
        self.inject_timeout = inject_timeout
        self.inject_fault = inject_fault
        self.reg_cmd = CMD_STOP
        self.reg_status = STATUS_IDLE
        self.step_count = 0
        self.stopped = False

    def reset_startup(self) -> None:
        self.reg_cmd = CMD_STOP
        self.reg_status = STATUS_IDLE
        self.stopped = False

    def step_feed(self) -> int:
        if self.inject_timeout:
            raise ConveyorTimeoutError("Mock conveyor timeout (COM_TIMEOUT)")
        if self.inject_fault:
            self.reg_status = STATUS_FAULT
            raise ConveyorFaultError("Mock conveyor FAULT (reg[1]==2)")

        # Exact 4-Phase Req/Ack state transitions: 0 -> 1(REQ) -> 1(MOVING) -> 3(DONE) -> 0(IDLE)
        self.reg_cmd = CMD_STOP
        self.reg_status = STATUS_IDLE
        self.reg_cmd = CMD_STEP_REQ
        self.reg_status = STATUS_MOVING
        if self.step_delay_ms > 0:
            time.sleep(self.step_delay_ms / 1000.0)
        self.reg_status = STATUS_DONE
        self.reg_cmd = CMD_STOP
        self.reg_status = STATUS_IDLE
        self.step_count += 1
        return self.step_delay_ms

    def emergency_stop(self) -> None:
        self.reg_cmd = CMD_STOP
        self.stopped = True


class ModbusTcpConveyorClient(ConveyorClientBase):
    """Production Modbus TCP client for Conveyor RPi (:5020, reg[0..1] 4-Phase Req/Ack)."""

    def __init__(
        self,
        host: str,
        port: int = 5020,
        unit_id: int = 1,
        io_timeout_ms: int = 1000,
        step_timeout_ms: int = 5000,
        poll_interval_ms: int = 50,
        monotonic_fn: Optional[Callable[[], float]] = None,
        client_factory: Optional[Callable[[str, int, float], object]] = None,
    ) -> None:
        self.host = host
        self.port = port
        self.unit_id = unit_id
        self.io_timeout_s = io_timeout_ms / 1000.0
        self.step_timeout_s = step_timeout_ms / 1000.0
        self.poll_interval_s = poll_interval_ms / 1000.0
        self._monotonic = monotonic_fn or time.monotonic
        self._client_factory = client_factory
        self._client: Optional[object] = None

    def _ensure_connected(self) -> object:
        if self._client is None:
            if self._client_factory is not None:
                self._client = self._client_factory(self.host, self.port, self.io_timeout_s)
            else:
                from pymodbus.client import ModbusTcpClient

                self._client = ModbusTcpClient(
                    host=self.host,
                    port=self.port,
                    timeout=self.io_timeout_s,
                )
        if not self._client.connected:
            if not self._client.connect():
                raise ConveyorTimeoutError(
                    f"Failed to connect to conveyor Modbus TCP {self.host}:{self.port}"
                )
        return self._client

    def _write_cmd(self, value: int) -> None:
        client = self._ensure_connected()
        resp = client.write_register(address=REG_CMD, value=value, slave=self.unit_id)
        if resp is None or resp.isError():
            raise ConveyorTimeoutError(f"Modbus write reg[0]={value} failed: {resp}")

    def _read_status(self) -> int:
        client = self._ensure_connected()
        resp = client.read_holding_registers(address=REG_STATUS, count=1, slave=self.unit_id)
        if resp is None or resp.isError() or not getattr(resp, "registers", None):
            raise ConveyorTimeoutError(f"Modbus read reg[1] failed: {resp}")
        return int(resp.registers[0])

    def _wait_for_status(self, target_status: int, deadline: float, phase_label: str) -> None:
        while True:
            status = self._read_status()
            if status == STATUS_FAULT:
                raise ConveyorFaultError(f"Conveyor reported FAULT (reg[1]=2) during {phase_label}")
            if status == target_status:
                return
            if self._monotonic() >= deadline:
                raise ConveyorTimeoutError(
                    f"Conveyor timeout waiting for reg[1]=={target_status} ({phase_label}, last={status})"
                )
            time.sleep(self.poll_interval_s)

    def reset_startup(self) -> None:
        """Phase 0: force reg[0]=0 and confirm reg[1]==0(IDLE) before stepping."""
        self._write_cmd(CMD_STOP)
        deadline = self._monotonic() + self.io_timeout_s
        self._wait_for_status(STATUS_IDLE, deadline, "startup_idle")

    def step_feed(self) -> int:
        """Execute 4-Phase Req/Ack:
        0) Ensure reg[0]=0 & reg[1]==0(IDLE)
        1) Write reg[0]=1(STEP_REQ)
        2) Wait for reg[1]==3(DONE) within conveyor_step timeout (5000ms)
        3) Write reg[0]=0(STOP) and confirm reg[1]==0(IDLE)
        """
        started = self._monotonic()
        self.reset_startup()

        self._write_cmd(CMD_STEP_REQ)
        step_deadline = self._monotonic() + self.step_timeout_s
        try:
            self._wait_for_status(STATUS_DONE, step_deadline, "step_done")
        finally:
            # Always release REQ so server can return to IDLE
            try:
                self._write_cmd(CMD_STOP)
            except Exception:
                pass

        idle_deadline = self._monotonic() + self.io_timeout_s
        self._wait_for_status(STATUS_IDLE, idle_deadline, "post_step_idle")
        return max(0, int(round((self._monotonic() - started) * 1000.0)))

    def emergency_stop(self) -> None:
        try:
            self._write_cmd(CMD_STOP)
        except Exception:
            pass

    def close(self) -> None:
        if self._client is not None:
            try:
                self._client.close()
            finally:
                self._client = None
