#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Conveyor Modbus TCP :5020 Server (4-Phase Req/Ack, reg[0..1]).

Contract (AGENTS.md §5.2):
  - reg[0] (Command, Master RPi B writes):
      0 = STOP / CLEAR ACK
      1 = STOP-AND-PICK 1-STEP FEED REQUEST
      2 = CONTINUOUS (reserved -> FAULT)
  - reg[1] (Feedback, Conveyor A writes):
      0 = IDLE, 1 = MOVING, 2 = FAULT, 3 = DONE (latched until reg[0] = 0!)
"""

from __future__ import annotations

import argparse
import os
import threading
import time

from conveyor_driver import ConveyorDriver, MockConveyorDriver, RealGpiodDriver, load_config

CMD_CLEAR = 0
CMD_STEP_FEED = 1
CMD_CONTINUOUS_RESERVED = 2

FB_IDLE = 0
FB_MOVING = 1
FB_FAULT = 2
FB_DONE = 3

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CFG = os.path.join(HERE, "conveyor_config.json")
DEFAULT_CALIB = os.path.join(HERE, "conveyor_calib.json")


class FourPhaseFSM:
    """Thread-safe 4-Phase Req/Ack controller independent of Modbus transport."""

    def __init__(self, driver: ConveyorDriver, step_feed_steps: int) -> None:
        self.driver = driver
        self.step_feed_steps = int(step_feed_steps)
        self.fb = FB_IDLE
        self._busy = False
        self._worker: threading.Thread | None = None

    def _run_feed(self) -> None:
        try:
            res = self.driver.move_one_step(self.step_feed_steps)
            if res.ok:
                print(f"[CONV] DONE {res.steps_done} steps in {res.elapsed_s:.3f}s", flush=True)
                self.fb = FB_DONE
            else:
                print(f"[CONV] FAULT reason={res.reason} done={res.steps_done}", flush=True)
                self.fb = FB_FAULT
        finally:
            self._busy = False

    def tick(self, cmd: int) -> int:
        if cmd == CMD_CLEAR:
            if self._busy:
                self.driver.stop()
            elif self.fb in (FB_DONE, FB_FAULT):
                self.fb = FB_IDLE
        elif cmd == CMD_STEP_FEED:
            if self.fb == FB_IDLE and not self._busy:
                self.fb = FB_MOVING
                self._busy = True
                self._worker = threading.Thread(target=self._run_feed, daemon=True)
                self._worker.start()
        elif cmd == CMD_CONTINUOUS_RESERVED:
            if self.fb == FB_IDLE:
                print("[CONV] CMD=2 (continuous) reserved -> FAULT", flush=True)
                self.fb = FB_FAULT
        return self.fb

    def shutdown(self) -> None:
        self.driver.stop()
        if self._worker and self._worker.is_alive():
            self._worker.join(timeout=2.0)
        self.driver.close()


def run_self_test(cfg: dict) -> int:
    print("=== 4-Phase Req/Ack Self-Test (MockDriver) ===")
    fsm = FourPhaseFSM(MockConveyorDriver(cfg), cfg["motion"]["step_feed_steps"])
    try:
        assert fsm.tick(CMD_CLEAR) == FB_IDLE
        assert fsm.tick(CMD_STEP_FEED) == FB_MOVING
        t0 = time.monotonic()
        while fsm.tick(CMD_STEP_FEED) == FB_MOVING and (time.monotonic() - t0) < 5.0:
            time.sleep(0.05)
        assert fsm.fb == FB_DONE
        assert fsm.tick(CMD_STEP_FEED) == FB_DONE
        assert fsm.tick(CMD_CLEAR) == FB_IDLE
        assert fsm.tick(CMD_CONTINUOUS_RESERVED) == FB_FAULT
        assert fsm.tick(CMD_CLEAR) == FB_IDLE
        print("SELF_TEST PASS: IDLE(0) -> MOVING(1) -> DONE(3, latched) -> IDLE(0) -> FAULT(2) -> IDLE(0)")
        return 0
    finally:
        fsm.shutdown()


def run_modbus_server(cfg: dict, use_mock: bool) -> int:
    from pymodbus.server import StartTcpServer
    from pymodbus.simulator import DataType, SimData, SimDevice

    driver: ConveyorDriver = MockConveyorDriver(cfg) if use_mock else RealGpiodDriver(cfg)
    fsm = FourPhaseFSM(driver, cfg["motion"]["step_feed_steps"])
    mcfg = cfg["modbus"]
    host, port = str(mcfg["host"]), int(mcfg["port"])
    cmd_idx, fb_idx = int(mcfg["reg_cmd_idx"]), int(mcfg["reg_fb_idx"])

    async def on_modbus_access(
        _fc: int,
        _start_addr: int,
        address: int,
        count: int,
        current_registers: list[int],
        set_values: list[int] | list[bool] | None,
    ):
        # Apply incoming write to our local copy so tick() sees the new CMD immediately
        if set_values is not None:
            for i, val in enumerate(set_values):
                target = address + i
                if 0 <= target < len(current_registers):
                    current_registers[target] = int(val)
        cmd = int(current_registers[cmd_idx])
        fb = fsm.tick(cmd)
        current_registers[fb_idx] = int(fb)
        return None

    device = SimDevice(
        id=0,  # respond to any unit id
        simdata=SimData(0, values=[0] * 10, datatype=DataType.REGISTERS),
        action=on_modbus_access,
    )
    print(f"[CONV] Modbus TCP listening on {host}:{port} (mock={use_mock}, steps={fsm.step_feed_steps}, reg[{cmd_idx}]=CMD, reg[{fb_idx}]=FB)", flush=True)
    try:
        StartTcpServer(context=device, address=(host, port))
    except KeyboardInterrupt:
        print("\n[CONV] Shutting down...", flush=True)
    finally:
        fsm.shutdown()
        print("[CONV] Closed cleanly.", flush=True)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="RP5 Conveyor Modbus TCP :5020 4-Phase server")
    ap.add_argument("--config", default=DEFAULT_CFG)
    ap.add_argument("--calib", default=DEFAULT_CALIB)
    ap.add_argument("--mock", action="store_true", help="Use MockConveyorDriver (no GPIO)")
    ap.add_argument("--self-test", action="store_true", help="Run 4-Phase FSM self-test and exit")
    args = ap.parse_args()

    cfg = load_config(args.config, args.calib)
    if args.self_test:
        return run_self_test(cfg)
    return run_modbus_server(cfg, use_mock=args.mock)


if __name__ == "__main__":
    raise SystemExit(main())
