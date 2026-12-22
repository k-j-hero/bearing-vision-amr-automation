"""Non-blocking, zero-dependency UDP JSON telemetry emitter (IT/OT safe).

Design principles:
  - Strictly one-way fire-and-forget UDP JSON (socket.sendto). If the receiver is
    offline, unreachable, or slow, control loops experience ZERO blocking and ZERO errors.
  - Zero stdout/stderr output so DEC-068 encoder interlock stdout checks stay pure.
  - Zero extra serial/camera polling: callers pass values they ALREADY read.
  - Disabled harmlessly when target is empty (default env: TELEMETRY_UDP_TARGET).

Packet schema (single source of truth for Part A dashboard / relay on .135:5102):
  - inspect : {"type":"inspect","ts":...,"part_type":...,"verdict":...,"od_mm":...,
               "p_defect":...,"glare":...,"fail_code":...,"img":...}
  - so101   : {"type":"so101","ts":...,"ticks":[6],"rad":[6]}
  - dobot   : {"type":"dobot","ts":...,"j_deg":[4],"xyz_mm":[3],"r_deg":...,"suction":bool}
  - conveyor: {"type":"conveyor","ts":...,"state":"IDLE|MOVING|DONE|FAULT","reg1":int,"target_mm":...}
  - tb3     : {"type":"tb3","ts":...,"state":...,"dx_mm":...,"dy_mm":...,"dyaw_deg":...}
"""

from __future__ import annotations

import json
import os
import socket
import time
from typing import Any, Sequence


def parse_udp_target(target: str | None) -> tuple[str, int] | None:
    """Parse 'host:port' string into (host, port), returning None if empty/invalid."""
    raw = str(target or "").strip()
    if not raw or ":" not in raw:
        return None
    host, port_s = raw.rsplit(":", 1)
    host = host.strip()
    try:
        port = int(port_s.strip())
    except ValueError:
        return None
    if not host or not (1 <= port <= 65535):
        return None
    return host, port


class UdpTelemetryEmitter:
    """Fire-and-forget non-blocking UDP JSON sender."""

    def __init__(self, target: str | None = None) -> None:
        raw = os.environ.get("TELEMETRY_UDP_TARGET", "") if target is None else target
        self._addr = parse_udp_target(raw)
        self._sock: socket.socket | None = None
        if self._addr is not None:
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.setblocking(False)
                self._sock = sock
            except Exception:
                self._sock = None

    @property
    def enabled(self) -> bool:
        return self._sock is not None and self._addr is not None

    def send(self, msg_type: str, **fields: Any) -> bool:
        """Send one JSON datagram. Never raises and never prints."""
        if self._sock is None or self._addr is None:
            return False
        payload = {"type": str(msg_type), "ts": round(time.time(), 4), **fields}
        try:
            data = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
            self._sock.sendto(data, self._addr)
            return True
        except Exception:
            return False

    def emit_inspect(
        self,
        part_type: str,
        verdict: str,
        od_mm: float = 0.0,
        p_defect: float | None = None,
        glare: float = 0.0,
        fail_code: str = "NONE",
        img: str = "",
    ) -> bool:
        return self.send(
            "inspect",
            part_type=str(part_type),
            verdict=str(verdict),
            od_mm=round(float(od_mm), 2),
            p_defect=None if p_defect is None else round(float(p_defect), 4),
            glare=round(float(glare), 4),
            fail_code=str(fail_code),
            img=str(img),
        )

    def emit_so101(
        self,
        ticks: Sequence[int | None],
        rad: Sequence[float] | None = None,
    ) -> bool:
        fields: dict[str, Any] = {"ticks": [None if t is None else int(t) for t in ticks]}
        if rad is not None:
            fields["rad"] = [round(float(r), 4) for r in rad]
        return self.send("so101", **fields)

    def emit_dobot(
        self,
        xyz_mm: Sequence[float],
        r_deg: float = 0.0,
        suction: bool = False,
        j_deg: Sequence[float] | None = None,
    ) -> bool:
        fields: dict[str, Any] = {
            "xyz_mm": [round(float(v), 2) for v in xyz_mm[:3]],
            "r_deg": round(float(r_deg), 2),
            "suction": bool(suction),
        }
        if j_deg is not None:
            fields["j_deg"] = [round(float(v), 2) for v in j_deg[:4]]
        return self.send("dobot", **fields)

    def emit_conveyor(
        self,
        state: str,
        reg1: int,
        target_mm: float = 0.0,
    ) -> bool:
        return self.send(
            "conveyor",
            state=str(state).upper(),
            reg1=int(reg1),
            target_mm=round(float(target_mm), 2),
        )

    def emit_tb3(
        self,
        state: str,
        dx_mm: float = 0.0,
        dy_mm: float = 0.0,
        dyaw_deg: float = 0.0,
    ) -> bool:
        return self.send(
            "tb3",
            state=str(state).upper(),
            dx_mm=round(float(dx_mm), 2),
            dy_mm=round(float(dy_mm), 2),
            dyaw_deg=round(float(dyaw_deg), 2),
        )

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None
