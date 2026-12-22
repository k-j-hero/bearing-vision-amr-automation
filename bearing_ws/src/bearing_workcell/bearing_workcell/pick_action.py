"""Part A contract adapter for the isolated moving team tray only."""
from math import isfinite
from subprocess import TimeoutExpired
from threading import Event, Lock
from time import monotonic, sleep
from uuid import uuid4

from bearing_interfaces.action import PickPlace
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from unique_identifier_msgs.msg import UUID as RosUUID

from .settings import BENCH, CFG, OFFSETS, timeout

ENDPOINT = '/cell/pick_place'
PICK_PHASES = ('APPROACH_PICK', 'GRASP', 'MOVE_PLACE', 'RELEASE')


class PickFailure(RuntimeError):
    def __init__(self, code, detail):
        if code not in ('COM_TIMEOUT', 'CAL_MARKER_MISS', 'VIS_GLARE_FAIL', 'JIG_GRASP_FAIL'):
            raise ValueError(f'Invalid pick failure code {code}')
        super().__init__(f'{code}: {detail}')
        self.code = code


def failure_code(exc):
    if isinstance(exc, PickFailure):
        return exc.code
    if isinstance(exc, (TimeoutError, TimeoutExpired, ConnectionError)):
        return 'COM_TIMEOUT'
    return 'JIG_GRASP_FAIL'


def supported(goal):
    if (goal.part_type != '608ZZ' or goal.verdict != 'OK' or goal.target_slot != 'SLOT_A'
            or goal.pick_mode != 'DETERMINISTIC' or not 0 <= goal.pocket_idx < CFG['system']['tray_capacity']):
        return False
    target = list(OFFSETS['conveyor_pick_zone'])
    target[2] += BENCH['bearings']['608ZZ'][2]
    xyz = (goal.pick_x_m, goal.pick_y_m, goal.pick_z_m)
    return all(isfinite(x) and abs(x-ref) <= BENCH['pick_tolerance_m'] for x, ref in zip(xyz, target))


class PickServer:
    """No slot allocation or fullness state. The goal supplies a test pocket and pose."""
    accepts = staticmethod(supported)
    total_limit = True          # False: only each arm segment is timed

    def __init__(self, trial):
        if not trial.guarded:
            raise RuntimeError('First verify the local Gazebo fixture')
        self.trial = trial
        self.busy = Lock()
        self.server = ActionServer(trial.node, PickPlace, ENDPOINT, self.execute,
                                   goal_callback=self.accept, cancel_callback=self.cancel,
                                   callback_group=ReentrantCallbackGroup())

    def execute_goal(self, goal, feedback):
        return self.trial.place(goal.pocket_idx, [goal.pick_x_m, goal.pick_y_m, goal.pick_z_m], feedback)

    def accept(self, request):
        if (self.accepts(request) and not self.trial.arm.estop and not self.trial.arm.interrupted
                and self.busy.acquire(blocking=False)):
            return GoalResponse.ACCEPT
        return GoalResponse.REJECT

    def cancel(self, handle):
        self.trial.arm.interrupt()
        return CancelResponse.ACCEPT

    def execute(self, handle):
        start = monotonic()
        goal = handle.request
        result = PickPlace.Result(success=False, fail_code='JIG_GRASP_FAIL')

        def feedback(phase, progress):
            if handle.is_cancel_requested:
                raise RuntimeError('Canceled')
            handle.publish_feedback(PickPlace.Feedback(phase=phase, progress_ratio=progress))

        try:
            self.trial.arm.deadline = start+timeout('pick_place_action') if self.total_limit else float('inf')
            result.place_err_mm = self.execute_goal(goal, feedback)
            if monotonic() > self.trial.arm.deadline:
                raise TimeoutError('COM_TIMEOUT')
            if handle.is_cancel_requested or self.trial.arm.interrupted or self.trial.arm.estop:
                raise RuntimeError('Interrupted')
            result.success = True
            result.fail_code = 'NONE'
            handle.succeed()
        except Exception as exc:
            result.success = False
            self.trial.arm.interrupt()
            self.trial.node.get_logger().error(str(exc))
            result.fail_code = failure_code(exc)
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
        finally:
            result.step_ms = round(1000*(monotonic()-start))
            self.trial.arm.deadline = float('inf')
            self.busy.release()
        return result


def wait(future, deadline):
    done = Event()
    future.add_done_callback(lambda _: done.set())
    if not done.wait(max(0., deadline-monotonic())):
        raise TimeoutError('COM_TIMEOUT')
    return future.result()


def test_goal(idx, xyz):
    return PickPlace.Goal(part_type='608ZZ', verdict='OK', target_slot='SLOT_A', pocket_idx=idx,
                          pick_x_m=float(xyz[0]), pick_y_m=float(xyz[1]), pick_z_m=float(xyz[2]),
                          pick_mode='DETERMINISTIC')


def send_pick(node, goal, on_timeout, *, goal_uuid=None, required_server=None):
    """One standard action exchange with exactly one test server on the selected domain."""
    if goal_uuid is None:
        goal_uuid = RosUUID(uuid=list(uuid4().bytes))
    client = ActionClient(node, PickPlace, ENDPOINT, callback_group=ReentrantCallbackGroup())
    phases = []
    feedback_complete = Event()
    subscription = None
    handle = None
    envelope = None

    def receive_feedback(message):
        if message.goal_id != goal_uuid:
            return
        phases.append(message.feedback.phase)
        if len(phases) == len(PICK_PHASES):
            feedback_complete.set()

    try:
        # Humble removes the ActionClient feedback callback when a result arrives.
        # Observe the public feedback topic until this goal's last phase is delivered.
        subscription = node.create_subscription(
            PickPlace.Impl.FeedbackMessage, ENDPOINT+'/_action/feedback', receive_feedback, 10,
            callback_group=MutuallyExclusiveCallbackGroup())
        discovery_end = monotonic() + timeout('inspect_service')
        if not client.wait_for_server(timeout_sec=timeout('inspect_service')):
            raise TimeoutError('COM_TIMEOUT')
        # The request service can be discovered before its owning ROS node is indexed.
        while True:
            servers = [n for n, ns in node.get_node_names_and_namespaces() if any(
                srv == ENDPOINT+'/_action/send_goal' for srv, types in node.get_service_names_and_types_by_node(n, ns))]
            if servers and node.count_publishers(ENDPOINT+'/_action/feedback'):
                break
            remaining = discovery_end - monotonic()
            if remaining <= 0:
                raise TimeoutError('COM_TIMEOUT: no ROS action owner in graph')
            sleep(min(.05, remaining))
        if len(servers) != 1 or (required_server and servers[0] != required_server):
            raise RuntimeError(f'Expected one simulation PickPlace endpoint, got {servers}')
        deadline = monotonic()+timeout('pick_place_action')
        handle = wait(client.send_goal_async(goal, goal_uuid=goal_uuid), deadline)
        if not handle.accepted:
            raise RuntimeError('Rejected test goal')
        envelope = wait(handle.get_result_async(), deadline)
        response = envelope.result
        if response.success:
            remaining = max(0., deadline - monotonic())
            if not feedback_complete.wait(min(remaining, timeout('modbus_io'))):
                raise TimeoutError('COM_TIMEOUT: missing PickPlace feedback')
        return dict(idx=goal.pocket_idx, step_ms=response.step_ms, place_err_mm=response.place_err_mm,
                    fail_code=response.fail_code, success=response.success, feedback=phases,
                    status=int(envelope.status), goal_uuid=bytes(handle.goal_id.uuid).hex())
    except TimeoutError:
        on_timeout()
        if handle and handle.accepted and envelope is None:
            wait(handle.cancel_goal_async(), monotonic()+timeout('modbus_io'))
        raise
    finally:
        if subscription is not None:
            node.destroy_subscription(subscription)
        client.destroy()


def record_pick(trial, result):
    trial.record('PickPlace', **result)
    phases = result['feedback']
    if not result['success']:
        raise PickFailure(result['fail_code'], f"PickPlace ended with feedback {phases}")
    if result['status'] != 4 or result['fail_code'] != 'NONE' or tuple(phases) != PICK_PHASES:
        raise ValueError(f'Invalid successful PickPlace result: {result}')
    print('PickPlace', result['idx'], result['step_ms'], 'ms', phases, flush=True)


def request_pick(trial, idx, xyz):
    record_pick(trial, send_pick(trial.node, test_goal(idx, xyz), trial.arm.interrupt))
