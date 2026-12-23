from collections import deque

from bearing_workcell.shipping_sim import SLOTS, Departures, Line, box_mesh, plan, status, text_mesh, view, wide


def feed(*rows):
    departures = Departures()
    found = []
    for amr, a, b in rows:
        tray = departures.state(['IDLE', amr, False, list(a), list(b)])
        if tray:
            found.append(tray)
    return found


EMPTY, FULL, RIDE = ('READY_EMPTY', 0), ('FULL_WAIT', 6), ('ON_AMR', 6)


def test_one_arrival_per_delivery_even_with_heartbeats():
    assert feed(('WAIT_TRAY', EMPTY, FULL), ('TRAY_LOADED', EMPTY, RIDE), ('TRAY_LOADED', EMPTY, RIDE),
                ('MOVING_NEXT', EMPTY, RIDE), ('MOVING_NEXT', EMPTY, RIDE),
                ('RETURN_DOCKED', EMPTY, ('RETURNING_LOCKED', 6)), ('WAIT_TRAY', EMPTY, EMPTY),
                ('TRAY_LOADED', RIDE, EMPTY), ('MOVING_NEXT', RIDE, EMPTY)) == [('SLOT_B', 6), ('SLOT_A', 6)]


def test_return_retry_or_late_start_is_not_a_delivery():
    assert feed(('MOVING_NEXT', RIDE, EMPTY)) == []
    assert feed(('TRAY_LOADED', RIDE, EMPTY), ('MOVING_NEXT', RIDE, EMPTY), ('RETURN_DOCK_ERROR', RIDE, EMPTY),
                ('RECOVERING_RETURN_DOCK', RIDE, EMPTY), ('MOVING_NEXT', RIDE, EMPTY)) == [('SLOT_A', 6)]


def test_failed_navigation_then_success_counts_once_and_reset_discards():
    assert feed(('TRAY_LOADED', RIDE, EMPTY), ('LOAD_ERROR', RIDE, EMPTY), ('RECOVERING_LOAD', RIDE, EMPTY),
                ('MOVING_NEXT', RIDE, EMPTY)) == [('SLOT_A', 6)]
    assert feed(('TRAY_LOADED', RIDE, EMPTY), ('WAIT_TRAY', EMPTY, EMPTY), ('MOVING_NEXT', RIDE, EMPTY)) == []


def test_geometry():
    rows = box_mesh(1, 2, 3, (4, 6, 8))
    assert len(rows) == 36 and min(r[2] for r in rows) == 3 and max(r[2] for r in rows) == 11
    pose = view((0., -10., 0.), (0., 0., 0.))
    assert [round(v, 6) for v in pose[0][:3]] == [1, 0, 0] and round(pose[2][3], 6) == -10
    assert wide(3)[0][2] > wide(1)[0][2]


def test_plan_holds_short_cartons_and_ships_full_pallets_only():
    assert plan([6]*4, 2, 2) == (2, 0)
    assert plan([6, 5, 6, 6, 6, 6], 2, 2) == (2, 1)
    assert plan([6, 6, 6], 2, 2) == (0, 0)


def test_board_text_has_korean_pixels():
    rows = text_mesh('출하 12', 3.)
    assert len(rows) % 6 == 0 and len(rows) > 300
    assert max(r[0] for r in rows) > 150 and all(r[1] == 0 for r in rows)


def test_board_reports_the_real_cell_and_lost_signal():
    slots = [['ON_AMR', 6], ['READY_EMPTY', 0]]
    assert status(None) == ('실물 신호 없음', True)
    assert status(['IDLE', 'MOVING_NEXT', False, *slots]) == ('실물 TB3 하역장 도착   A 6/6  B 0/6', False)
    assert status(['IDLE', 'LOAD_ERROR', False, *slots])[1]
    assert status(['IDLE', 'TRAY_LOADED', True, *slots]) == ('실물 비상정지   TB3 하역장으로 이동', True)


def test_virtual_tb3_waits_for_its_last_tray():
    line = Line.__new__(Line)
    line.t, line.arrived, line.arrivals = 0., 0, deque()
    supply = line.supply(30., 10.)
    got = []
    for second in range(100):
        line.t = float(second)
        next(supply)
        if line.arrivals and not 40 <= second < 60:      # the dock is busy for a while
            got.append((second, line.arrivals.popleft()[0]))
            line.arrived += 1
    assert got == [(10, SLOTS[0]), (60, SLOTS[1]), (70, SLOTS[0])]


def test_virtual_trip_starts_once_when_the_loaded_tb3_moves():
    def cell(amr, a=RIDE):
        return ['IDLE', amr, False, list(a), list(EMPTY)]
    d = Departures()
    assert d.odom(0., 0.) is None and d.odom(1., 0.) is None        # drives to the dock without a tray
    assert d.state(cell('TRAY_LOADED')) is None
    assert all(d.odom(1.+.005*(i % 2), 0.) is None for i in range(50))
    assert d.odom(1.05, 0.) == ('SLOT_A', 6)
    # A little further, then back to its parking place, with the state repeated all the while.
    assert d.state(cell('TRAY_LOADED')) is None and d.odom(1.5, 0.) is None
    assert d.state(cell('MOVING_NEXT')) is None and d.odom(1., 0.) is None
    assert d.state(cell('WAIT_TRAY', EMPTY)) is None and d.odom(.5, 0.) is None
    d.state(cell('TRAY_LOADED'))
    assert d.odom(.4, 0.) == ('SLOT_A', 6)


def test_udp_trip_starts_once_even_when_docking_is_retried():
    from bearing_workcell.shipping_sim import Trips
    out = [[-.02*i, 0., 0.] for i in range(28)]
    retry = [[.01*i, 0., -9.] for i in range(28)]
    trips = Trips()

    def count(rows, state='MOVING'):
        return sum(trips.packet(dict(state=state, odom=o)) for o in rows)
    assert [count(out), count(retry), count([[0, 0, 0]], 'DOCKED'), count(out)] == [1, 0, 0, 1]
    assert Trips().packet(dict(state='MOVING', odom=[-.3, 0, 0])) is False      # joined on the way


def test_udp_trip_starts_again_after_a_broken_off_one():
    from bearing_workcell.shipping_sim import Trips
    trips = Trips()

    def go(*xs):
        return [trips.packet(dict(state='MOVING', odom=[x, 0, 0])) for x in xs]
    assert go(0, -.05, -.43) == [False, True, False]
    trips.loaded()
    assert go(-.43) == [False]                  # the Dobot moved while the TB3 stood away: no second tray
    trips.loaded()
    assert go(0, -.05) == [False, True]
