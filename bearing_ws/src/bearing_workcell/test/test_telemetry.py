"""Part B's UDP JSON and conveyor server, on this computer only. No robot is involved."""
import json
from pathlib import Path
import socket
import sys
from uuid import uuid4

import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

from bearing_workcell import field_twin as twin, inspection_view as V, telemetry as T
from bearing_workcell.twin_cell import docked_base

ROWS = [        # the examples part B sent, with a folded arm and a homed Dobot
    dict(type="inspect", ts=1., part_type="607ZZ", verdict="NG", od_mm=18.65, p_defect=1., glare=0., fail_code="NONE", img="last_inspect.jpg"),
    dict(type="so101", ts=1., ticks=[988, 870, 3050, 2755, 1994, 2190], rad=[0]*6),
    dict(type="dobot", ts=1., xyz_mm=[207, 0, 130], r_deg=0., suction=True, j_deg=[.05, 3.08, 13.7, 0.]),
    dict(type="conveyor", ts=1., state="MOVING", reg1=1, target_mm=140.),
    dict(type="tb3", ts=1., state="DOCKED", dx_mm=-.61, dy_mm=.09, dyaw_deg=-.85)]


def told(*rows):
    state = twin.Observations()
    for row in rows:
        state.telemetry(String(data=json.dumps(row)))
    return state.snapshot()


def test_packets_cross_the_relay_and_move_the_picture(monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setattr(T, "TOPIC", "/test_"+uuid4().hex)
    context, seen = rclpy.Context(), []
    rclpy.init(context=context)
    relay, laptop = (rclpy.create_node(n, context=context) for n in (T.NODE, "laptop"))
    pool = SingleThreadedExecutor(context=context)
    try:
        with (socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender,
              socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as other):
            sock.bind(("127.0.0.1", 0)); other.bind(("127.0.0.2", 0))
            T.start(relay, sock)
            laptop.create_subscription(String, T.TOPIC, lambda m: seen.append(json.loads(m.data)), T.QUEUE)
            pool.add_node(relay); pool.add_node(laptop)
            for _ in range(100):
                pool.spin_once(timeout_sec=.02)
                if relay.count_subscribers(T.TOPIC):
                    break
            other.sendto(json.dumps(ROWS[1]).encode(), sock.getsockname())      # not a known sender
            for data in (b"", b"[]", b"{}", b"x"*3000, b"[" * 2000):
                sender.sendto(data, sock.getsockname())
            for row in ROWS:
                sender.sendto(json.dumps(row).encode(), sock.getsockname())
            for _ in range(100):
                pool.spin_once(timeout_sec=.02)
                if len(seen) == len(ROWS):
                    break
    finally:
        pool.shutdown()
        relay.destroy_node(); laptop.destroy_node(); rclpy.shutdown(context=context)
    assert seen == ROWS
    drawn = told(*seen)
    assert set(drawn) == {"arm", "dobot", "suction", "belt", "marker", "tb3"}
    assert drawn["suction"] is True and drawn["belt"] == "MOVING"
    assert drawn["tb3"] == pytest.approx(docked_base(), abs=.02)


@pytest.mark.parametrize("row", [
    dict(type="so101", ticks=[1, 2]), dict(type="so101", ticks=[0]*6), dict(type="so101"), dict(type="dobot", j_deg=[1, 2]),
    dict(type="dobot", j_deg="abcd"), dict(type="conveyor", state="RUN"), dict(type="conveyor", state=[]),
    dict(type="tb3", state="DOCKED"), dict(type="tb3", state="DOCKED", dx_mm=float("nan"), dy_mm=0, dyaw_deg=0)])
def test_incomplete_packets_draw_nothing(row):
    assert told(row) == {}


def test_the_rover_leaves_the_dock_when_it_says_so():
    state = twin.Observations()
    for row in (ROWS[4], dict(type="tb3", ts=2., state="MOVING")):
        state.telemetry(String(data=json.dumps(row)))
    assert "tb3" not in state.snapshot()


def test_only_the_photo_of_this_result_is_shown(tmp_path, monkeypatch):
    import cv2
    jpeg = cv2.imencode(".jpg", np.full((720, 1280, 3), 90, np.uint8))[1].tobytes()
    fake = lambda *a, **k: V.subprocess.CompletedProcess(a, 0, stdout=b"1000\n"+jpeg)
    monkeypatch.setattr(V.subprocess, "run", fake)
    assert V.fetch("s", "/f", "last_inspect.jpg", 1003.5).shape == (720, 1280, 3)
    assert V.fetch("s", "/f", "last_inspect.jpg", 1100.) is None
    assert V.fetch("s", "/f", "x.jpg; reboot", 1000.) is None
    for image in (None, np.zeros((480, 640, 3), np.uint8)):
        assert V.draw(image, ROWS[0], 3).shape == (720, 1280, 3)
    assert V.draw(None, dict(type="inspect"), 500).any()


SCRIPTS = Path(__file__).parents[2]/'bearing_logistics/scripts/conveyor_staging'


def test_reading_the_belt_never_changes_what_part_b_sees():
    """Part B's controller under its own client, which clears and sees IDLE before each step.

    A program that writes 1 straight after stopping a move, without that, would find the old fault already cleared.
    """
    sys.path.insert(0, str(SCRIPTS))
    try:
        from conveyor_modbus_server import FourPhaseFSM
    finally:
        sys.path.remove(str(SCRIPTS))
    from itertools import product
    from types import SimpleNamespace

    def story(events, reads):
        moves, seen, command = [], [], 0
        fsm = FourPhaseFSM(SimpleNamespace(stop=lambda: None), 1)
        fsm._run_feed = lambda: moves.append(1)          # the worker; it ends where 'done' or 'fault' stands
        for event in events:
            if event in ('done', 'fault'):
                if fsm._busy:
                    fsm.fb, fsm._busy = dict(done=3, fault=2)[event], False
            elif event == 'step':
                command = 0
                seen.append(fsm.tick(0))
                for _ in range(reads):
                    fsm.tick(0)
                if seen[-1] == 0:
                    command = 1
                    seen.append(fsm.tick(1))
            else:
                command = 0 if event == 'stop' else command
                seen.append(fsm.tick(command))
            for _ in range(reads):
                fsm.tick(command)
        return moves, seen
    for events in product(('step', 'stop', 'poll', 'done', 'fault'), repeat=6):
        assert story(events, 0) == story(events, 2), events


def test_the_rover_drives_away_and_back_with_the_tray():
    """Part B's way out: 40 cm back, right turn, 40 cm back."""
    from math import pi
    from bearing_workcell import twin_cell as C
    from bearing_workcell.settings import BENCH
    state, cell = twin.Observations(), C.Objects(BENCH["base_yaw_rad"])

    def say(status, odom, **more):
        state.telemetry(String(data=json.dumps(dict(type="tb3", ts=1., state=status, odom=odom, **more))))
        return state.snapshot()["tb3"]
    x, y, yaw = C.docked_base()
    assert say("MOVING", [0., 0., 0.]) == pytest.approx((x, y, yaw))
    assert say("DOCKED", [0., 0., 0.]) == pytest.approx((x, y, yaw))
    assert say("DOCKED", [0., 0., 0.], dx_mm=198.08, dy_mm=-3., dyaw_deg=-.83) == pytest.approx((x, y, yaw))
    home = cell.home("SLOT_A")
    over = lambda at: [np.arctan2(at[1]-base[1], at[0]-base[0]), 0., 0., 0.]
    base = [twin.OFFSETS["dobot_base"][i] for i in (0, 1)]
    cell.held_tray, cell.suction = "SLOT_A", True
    deck = C.compose((x, y, yaw), (-C.DECK_BACK, 0., 0.))
    cell.tray["SLOT_A"] = (*deck[:2], 0., 0.)
    cell.trays(dict(dobot=over(deck), suction=False, tb3=state.snapshot()["tb3"]))
    away = say("MOVING", [-.4, .4, -90.])
    assert away == pytest.approx((x-.4, y+.4, -pi/2))
    cell.trays(dict(suction=False, tb3=away))
    assert cell.tray["SLOT_A"][:2] == pytest.approx(C.compose(away, (-C.DECK_BACK, 0., 0.))[:2])
    assert home != cell.tray["SLOT_A"]


@pytest.mark.parametrize("odom", [None, [1, 2], ["a", 0, 0], [float("nan"), 0, 0], [99, 0, 0]])
def test_a_bad_drive_packet_keeps_the_rover_where_it_was(odom):
    state = twin.Observations()
    for row in (ROWS[4], dict(type="tb3", state="MOVING", odom=odom)):
        state.telemetry(String(data=json.dumps(row)))
    assert state.snapshot()["tb3"] == pytest.approx(docked_base(), abs=.02)


def test_a_docking_retry_goes_on_from_where_the_rover_stands():
    state = twin.Observations()

    def say(*odom):
        state.telemetry(String(data=json.dumps(dict(type="tb3", state="MOVING", odom=odom))))
        return state.snapshot()["tb3"]
    say(0., 0., 0.)
    before = say(-.317, .0214, -.5)         # recorded on 2026-12-23
    assert say(-.0004, 0., -9.3)[:2] == pytest.approx(before[:2], abs=.002)
    x, y, _ = docked_base()
    assert say(.275, -.013, -9.)[:2] == pytest.approx((x, y), abs=.07)


def test_a_new_load_after_a_broken_off_trip_starts_at_the_dock():
    state = twin.Observations()

    def say(**row):
        state.telemetry(String(data=json.dumps(row)))
    say(type="tb3", state="MOVING", odom=[0, 0, 0])
    say(type="tb3", state="MOVING", odom=[-.4352, 0, .16])      # stopped here on 2026-12-23, carried back by hand
    say(type="dobot", suction=True)
    say(type="dobot", suction=False)
    say(type="tb3", state="MOVING", odom=[0, 0, 0])
    assert state.snapshot()["tb3"] == pytest.approx(docked_base())
