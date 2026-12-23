"""Unit tests for non-blocking UdpTelemetryEmitter."""

from __future__ import annotations

import json
import socket

from bearing_logistics_py.telemetry_udp import UdpTelemetryEmitter, parse_udp_target


def test_parse_udp_target_valid_and_invalid() -> None:
    assert parse_udp_target("192.168.110.135:5102") == ("192.168.110.135", 5102)
    assert parse_udp_target("") is None
    assert parse_udp_target("bad_no_port") is None
    assert parse_udp_target("127.0.0.1:99999") is None
    assert parse_udp_target(":5102") is None


def test_disabled_emitter_is_silent_noop() -> None:
    em = UdpTelemetryEmitter("")
    assert em.enabled is False
    assert em.emit_inspect("607ZZ", "OK", 18.65, 0.02) is False
    assert em.emit_so101([1030, 1764, 2276, 3054, 1062, 2277]) is False
    em.close()


def test_udp_emitter_roundtrip_all_five_packet_types() -> None:
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(1.0)
    port = rx.getsockname()[1]

    em = UdpTelemetryEmitter(f"127.0.0.1:{port}")
    try:
        assert em.enabled is True
        assert em.emit_inspect("607ZZ", "NG", od_mm=18.65, p_defect=1.0, glare=0.0, img="last_inspect.jpg")
        assert em.emit_so101([1030, 1764, 2276, 3054, 1062, 2277], rad=[-1.5, 0.0, 0.0, 0.0, -1.5, 0.0])
        assert em.emit_dobot([14.7, 208.0, -48.6], r_deg=-0.02, suction=True, j_deg=[85.9, 10.0, 20.0, -85.9])
        assert em.emit_conveyor("MOVING", reg1=1, target_mm=140.0)
        assert em.emit_tb3("DOCKED", dx_mm=-0.61, dy_mm=0.09, dyaw_deg=-0.85)

        got = {}
        for _ in range(5):
            raw, _ = rx.recvfrom(2048)
            msg = json.loads(raw.decode("utf-8"))
            assert "ts" in msg
            got[msg["type"]] = msg

        assert got["inspect"]["part_type"] == "607ZZ"
        assert got["inspect"]["verdict"] == "NG"
        assert got["inspect"]["p_defect"] == 1.0
        assert got["so101"]["ticks"][0] == 1030
        assert got["dobot"]["suction"] is True
        assert got["dobot"]["j_deg"][0] == 85.9
        assert got["conveyor"]["reg1"] == 1
        assert got["tb3"]["state"] == "DOCKED"
        assert got["tb3"]["dyaw_deg"] == -0.85
    finally:
        em.close()
        rx.close()


def test_emitter_never_raises_with_closed_receiver(capsys) -> None:
    em = UdpTelemetryEmitter("127.0.0.1:1")
    try:
        # Must not raise and must produce zero stdout/stderr
        em.emit_dobot([0.0, -180.0, 100.0])
        em.emit_conveyor("IDLE", 0)
        captured = capsys.readouterr()
        assert captured.out == ""
        assert captured.err == ""
    finally:
        em.close()
