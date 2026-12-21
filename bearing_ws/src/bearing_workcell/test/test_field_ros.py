"""Local ROS 2 service/action exchange. No serial device, camera, or physical coordinates."""
from threading import Event, Thread
from time import monotonic, time_ns
from types import SimpleNamespace
from uuid import uuid4

from action_msgs.msg import GoalStatus
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from bearing_interfaces.action import PickPlace
from bearing_interfaces.srv import InspectPart
from bearing_workcell_interfaces.srv import VerifyPlace
from bearing_workcell import field_server as api, pick_action
from bearing_workcell.field_cycle import Route, STAGES
from bearing_workcell.field_place import Placement
from bearing_workcell.hil_action import part_height
from bearing_workcell.inspection import Inspection
from bearing_workcell.pick_action import PICK_PHASES, wait
from bearing_workcell.settings import OFFSETS, timeout
from test_field_cycle import FakeArm, pose


class MockArm(FakeArm):
    def emergency(self, msg):
        if msg.data:
            self.interrupt()
        self.estop = msg.data
        if not msg.data:
            self.clear_received.set()


def complete(future):
    return wait(future, monotonic()+timeout('inspect_service'))


@pytest.fixture
def rig(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.delenv('CYCLONEDDS_URI', raising=False)
    ns = '/field_test_'+uuid4().hex
    # Prefix absolute names at both ends, including the internal placement client.
    for module, key in ((api, 'INSPECT'), (api, 'VERIFY'), (api, 'STOP'), (pick_action, 'ENDPOINT')):
        monkeypatch.setattr(module, key, ns+getattr(module, key))
    t = SimpleNamespace(arm=MockArm(1), verdict='OK', stopped=Event(), release=Event(), entered=Event(),
                        captures=[], measurements=[], traces=[], feedback=[], feedback_done=Event(),
                        old_frame=False, placed=Placement(True, .1, 'NONE'), permit=True,
                        order='initial', on_frame=lambda _: None, stop_dx_m=0.)
    t.arm.clear_received = Event()
    x, y, z = OFFSETS['conveyor_pick_zone']
    top = z+part_height('608ZZ')
    survey = dict(workspace_offsets_m=OFFSETS, pick_top_z_m={'608ZZ': top},
                  belt_check={'uncertainty_mm': .2},
                  od_uncertainty_mm=.05, pockets_m={'SLOT_A': [(0., 0., .0121)]},
                  vision={'conveyor_surface_z_m': z}, place_uncertainty_m=.00005,
                  print_fit=dict(xy_error_mm=.3, bore_mm={'SLOT_A/0': 23.},
                                 max_od_mm={'608ZZ': 21.9}))
    t.survey = survey
    steps = [pose(12), pose(12, 27), pose(22, 27), pose(22, 10), pose(12, 10),
             pose(44, 10), pose(60, 10), pose(60), pose(44), pose(0)]
    routes = {('608ZZ', slot, idx): Route('608ZZ', slot, idx, (x, y, top), .001,
                                          t.arm.clear, tuple(zip(STAGES, steps)))
              for slot, idx in (('SLOT_A', 0), ('NG_ZONE', -1))}

    def capture(camera, survey, deadline):
        t.captures.append(len(t.arm.sent))
        t.on_frame(len(t.captures))
        stamp = 1 if t.old_frame and t.arm.sent else time_ns()
        return len(t.captures), object(), SimpleNamespace(stamp_ns=stamp)

    def measure(before, after, *args, bore_mm, max_od_mm):
        assert (bore_mm, max_od_mm, args[-1]) == (23., 21.9, .00005)
        t.measurements.append((before[0], after[0]))
        return t.placed

    def feedback(msg):
        t.feedback.append(msg.feedback.phase)
        if len(t.feedback) == len(PICK_PHASES):
            t.feedback_done.set()

    monkeypatch.setattr(api, 'inspect_field', lambda *a: Inspection(
        part_type='608ZZ', verdict=t.verdict, pick_x_m=x+t.stop_dx_m, pick_y_m=y, pick_z_m=top))
    monkeypatch.setattr(api, 'measure_place', measure)
    camera = SimpleNamespace(check=lambda _: None, stop=t.stopped.set)
    ctx = Context()
    ctx.init(args=[], initialize_logging=False)
    nodes = [rclpy.create_node(name, context=ctx, namespace=ns, enable_rosout=False,
                               start_parameter_services=False, use_global_arguments=False)
             for name in ('vision', 'action', 'client')]
    vision, action, client = nodes
    cell = api.FieldCell(vision, action, camera, survey, object(), t.arm, routes, lambda: t.permit,
                         camera_read=capture, run_id=lambda: t.order,
                         diagnostic=lambda phase, response, trace: t.traces.append((phase, trace)))
    t.inspect = client.create_client(InspectPart, api.INSPECT)
    t.verify = client.create_client(VerifyPlace, api.VERIFY)
    t.action = ActionClient(client, PickPlace, pick_action.ENDPOINT)
    client.create_subscription(PickPlace.Impl.FeedbackMessage,
                               pick_action.ENDPOINT+'/_action/feedback', feedback, 10)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    t.stop = client.create_publisher(Bool, api.STOP, qos)
    executor = MultiThreadedExecutor(num_threads=5, context=ctx)
    for node in nodes:
        executor.add_node(node)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        for service in (t.inspect, t.verify, cell.client):
            assert service.wait_for_service(timeout_sec=timeout('inspect_service'))
        assert t.action.wait_for_server(timeout_sec=timeout('inspect_service'))
        yield t
    finally:
        t.release.set()
        executor.shutdown(timeout_sec=timeout('pick_place_action'))
        thread.join(timeout=timeout('inspect_service'))
        t.action.destroy()
        cell.pick.server.destroy()
        for node in reversed(nodes):
            node.destroy_node()
        ctx.shutdown()
        assert not thread.is_alive()


def inspect(rig):
    return complete(rig.inspect.call_async(InspectPart.Request(trigger=True)))


def goal(rig, verdict='OK', slot='SLOT_A'):
    answer = inspect(rig)
    assert answer.fail_code == 'NONE' and answer.verdict == rig.verdict
    return PickPlace.Goal(part_type=answer.part_type, verdict=verdict, target_slot=slot,
                          pocket_idx=-1 if slot == 'NG_ZONE' else 0, pick_mode='DETERMINISTIC',
                          pick_x_m=answer.pick_x_m, pick_y_m=answer.pick_y_m, pick_z_m=answer.pick_z_m)


def send(rig, request):
    return complete(rig.action.send_goal_async(request))


def result(handle):
    assert handle.accepted
    return wait(handle.get_result_async(), monotonic()+timeout('pick_place_action'))


def test_live_stop_within_radius_but_outside_uncertainty_budget_never_moves(rig):
    rig.stop_dx_m = .0009  # Inside the 1 mm taught radius, but leaves less than 0.2 mm.
    reply = result(send(rig, goal(rig)))
    assert reply.status == GoalStatus.STATUS_ABORTED and not reply.result.success
    assert not rig.arm.sent and rig.captures == [0]


def test_order_clearance_and_one_time_inspection(rig):
    t = rig
    query = VerifyPlace.Request(target_slot='SLOT_A', pocket_idx=0)
    assert not complete(t.verify.call_async(query)).placed
    request = goal(t)
    reply = result(send(t, request))
    assert reply.status == GoalStatus.STATUS_SUCCEEDED
    assert reply.result.success and reply.result.fail_code == 'NONE'
    assert reply.result.place_err_mm == pytest.approx(.1)
    assert t.feedback_done.wait(timeout('inspect_service')) and tuple(t.feedback) == PICK_PHASES
    assert [name for name, _ in t.traces] == ['inspect', 'verify']
    trace = t.traces[-1][1]
    assert trace['clear_ns'] < trace['stamp_ns']
    assert t.measurements == [(1, 2)]
    assert not complete(t.verify.call_async(query)).placed
    duplicate = result(send(t, request))
    assert duplicate.status == GoalStatus.STATUS_ABORTED and duplicate.result.fail_code == 'COM_TIMEOUT'
    assert t.captures == [0, 10] and len(t.arm.sent) == 10


@pytest.mark.parametrize('verdict', ['OK', 'NG'])
def test_master_rejects_including_good_part_of_wrong_size(rig, verdict):
    del rig.survey['print_fit']
    rig.verdict = verdict
    reply = result(send(rig, goal(rig, 'NG', 'NG_ZONE')))
    assert reply.status == GoalStatus.STATUS_SUCCEEDED and reply.result.success
    assert rig.captures == [0] and not rig.measurements and len(rig.arm.sent) == 10


@pytest.mark.parametrize('fault', ['missing', 'unbounded', 'excess', 'changed_after_lower'])
def test_tray_requires_valid_calibration_before_motion_and_release(rig, fault):
    request = goal(rig)
    if fault == 'missing':
        del rig.survey['print_fit']
    elif fault == 'unbounded':
        del rig.survey['print_fit']['xy_error_mm']
    elif fault == 'excess':
        rig.survey['print_fit']['xy_error_mm'] = .300001
    else:
        def invalidate_before_open(n):
            if n == STAGES.index('RELEASE'):
                rig.survey['print_fit']['xy_error_mm'] = .5
        rig.arm.on_move = invalidate_before_open
    reply = result(send(rig, request))
    assert reply.status == GoalStatus.STATUS_ABORTED and not reply.result.success
    assert reply.result.fail_code == 'CAL_MARKER_MISS' and rig.arm.interrupted
    assert len(rig.arm.sent) == (STAGES.index('RELEASE') if fault == 'changed_after_lower' else 0)
    assert rig.captures == [0] and not rig.measurements


def test_tray_residual_is_distinct_from_final_fit(rig):
    rig.placed = Placement(True, .4, 'NONE')
    reply = result(send(rig, goal(rig)))
    assert reply.result.success and reply.result.place_err_mm == pytest.approx(.4)


@pytest.mark.parametrize('fault', ['promote_ng', 'replace_xyz', 'lost_permit'])
def test_unmatched_or_inhibited_pick_never_moves(rig, fault):
    if fault == 'promote_ng':
        rig.verdict = 'NG'
    request = goal(rig)
    if fault == 'replace_xyz':
        request.pick_x_m += .0001
    if fault == 'lost_permit':
        rig.permit = False
    reply = result(send(rig, request))
    assert reply.status == GoalStatus.STATUS_ABORTED and not reply.result.success
    assert not rig.arm.sent and rig.captures == [0]


@pytest.mark.parametrize('fault', ['old_frame', 'glare'])
def test_failed_post_clearance_verification(rig, fault):
    rig.old_frame = fault == 'old_frame'
    if fault == 'glare':
        rig.placed = Placement(fail_code='VIS_GLARE_FAIL')
    reply = result(send(rig, goal(rig)))
    assert reply.status == GoalStatus.STATUS_ABORTED and not reply.result.success
    assert rig.arm.interrupted and rig.captures == [0, 10]
    if fault == 'old_frame':
        assert not rig.measurements
    else:
        assert reply.result.fail_code == 'VIS_GLARE_FAIL'


@pytest.mark.parametrize('fault', ['stop', 'cancel'])
def test_no_overlap_or_restart_after_interruption(rig, fault):
    t = rig

    def hold_first_move(n):
        if n == 1:
            t.entered.set()
            assert t.release.wait(timeout('pick_place_action'))

    t.arm.on_move = hold_first_move
    request = goal(t)
    handle = send(t, request)
    assert handle.accepted and t.entered.wait(timeout('inspect_service'))
    assert not send(t, request).accepted
    assert inspect(t).fail_code == 'COM_TIMEOUT'
    if fault == 'stop':
        t.stop.publish(Bool(data=True))
        assert t.stopped.wait(timeout('inspect_service'))
        t.stop.publish(Bool(data=False))
        assert t.arm.clear_received.wait(timeout('inspect_service'))
        status = GoalStatus.STATUS_ABORTED
    else:
        assert complete(handle.cancel_goal_async()).goals_canceling
        status = GoalStatus.STATUS_CANCELED
    t.release.set()
    reply = result(handle)
    assert reply.status == status and not reply.result.success
    assert not send(t, request).accepted and inspect(t).fail_code == 'COM_TIMEOUT'
    assert len(t.arm.sent) == 1 and t.captures == [0]


@pytest.mark.parametrize('when,count', [('inspect', 0), ('before_goal', 0), ('in_motion', 1), ('verify', 10)])
def test_changed_order_invalidates_inspection(rig, when, count):
    def change(_):
        rig.order = 'replacement'

    if when == 'inspect':
        rig.on_frame = change
        answer = inspect(rig)
        assert answer.fail_code == 'COM_TIMEOUT' and answer.verdict == 'NONE'
        assert not rig.arm.sent and rig.captures == [0]
        # An inspection discarded before the first goal can be repeated on the new order.
        rig.on_frame = lambda _: None
        assert inspect(rig).verdict == 'OK'
        return
    request = goal(rig)
    if when == 'before_goal':
        change(None)
    elif when == 'in_motion':
        rig.arm.on_move = change
    else:
        rig.on_frame = change
    reply = result(send(rig, request))
    assert reply.status == GoalStatus.STATUS_ABORTED and not reply.result.success
    assert rig.arm.interrupted and len(rig.arm.sent) == count
    assert rig.captures == ([0, 10] if when == 'verify' else [0])
