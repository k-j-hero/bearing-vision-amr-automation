"""Jetson USB ROS PickPlace with a guarded Gazebo actuator and optional ROS master."""
import argparse
from contextlib import suppress
import json
from math import isfinite
import os
from pathlib import Path
import platform
from queue import Empty, Queue
import socket
import subprocess
import sys
from threading import Lock, Thread
from time import monotonic
from uuid import UUID, uuid4

import rclpy
from rclpy.action import GoalResponse
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import Bool
from unique_identifier_msgs.msg import UUID as RosUUID

from bearing_interfaces.action import PickPlace
from .hil import finish_worker, require_simulation, spinning, usb_environment
from .pick_action import ENDPOINT, PICK_PHASES, PickFailure, PickServer, failure_code, record_pick, send_pick, supported, test_goal
from .settings import BENCH, CFG, OFFSETS, entry_error_m, timeout


SERVER = 'jetson_sim_pick_server'
PARTS = ('606ZZ', '607ZZ', '608ZZ', 'DUMMY_608')


def part_height(part):
    # Use the nominal 608 proxy until the printed dummy is measured.
    return BENCH['bearings']['608ZZ' if part == 'DUMMY_608' else part][2]


def routed_goal(goal):
    """Validate the master's destination independently of the simulator."""
    xyz = (goal.pick_x_m, goal.pick_y_m, goal.pick_z_m)
    if (goal.pick_mode != 'DETERMINISTIC' or goal.part_type not in PARTS
            or not all(isfinite(value) for value in xyz)):
        return False
    if goal.target_slot == 'NG_ZONE':
        # Wrong-size OK parts may also be routed to rejection by the master.
        return goal.pocket_idx == -1 and goal.verdict in ('NG', 'OK')
    return (goal.target_slot in ('SLOT_A', 'SLOT_B') and goal.verdict == 'OK'
            and 0 <= goal.pocket_idx < CFG['system']['tray_capacity'])


def stopped_belt_goal(goal):
    if not routed_goal(goal):
        return False
    x, y, z = OFFSETS['conveyor_pick_zone']
    error = entry_error_m(goal.pick_x_m-x, goal.pick_y_m-y, goal.pick_z_m-(z+part_height(goal.part_type)))
    return error <= BENCH['pick_tolerance_m']


def wire_goal(goal):
    return {key: getattr(goal, key) for key in goal.get_fields_and_field_types()}


class BoardFixture:
    """The board owns action admission, cancellation, deadline, feedback and result."""
    def __init__(self, node, send, *, routes=False):
        self.node = node
        self.send = send
        self.accepts = stopped_belt_goal if routes else supported
        self.arm = self
        self.guarded = True
        self.ros_master = False
        self.estop = False
        self.interrupted = False
        self.deadline = float('inf')
        self.ticket = None
        self.goal = None
        self.events = Queue()

    def arm_goal(self, msg):
        goal = PickPlace.Goal(**msg['goal'])
        ticket = UUID(hex=msg['ticket']).hex
        if self.goal is not None or self.interrupted or self.estop or not self.accepts(goal):
            raise ValueError('Unexpected, busy or unsupported simulated action')
        self.ticket, self.goal = ticket, goal
        self.send(dict(event='armed', ticket=ticket))

    def receive(self, msg):
        if msg['event'] == 'arm' and not self.ros_master:
            self.arm_goal(msg)
        elif self.ticket is not None and msg.get('ticket') == self.ticket:
            # After a cancel the actuator may still acknowledge the stop. Do not tear
            # down the action server before the client can read the terminal result.
            if self.interrupted:
                return
            if self.goal is not None:
                self.events.put(msg)
                return
            raise ValueError('Missing active goal')
        else:
            raise ValueError('Unexpected or stale actuator message')

    def interrupt(self):
        if not self.interrupted:
            self.interrupted = True
            self.events.put(dict(event='abort'))
            if self.goal is not None or self.ros_master:
                self.send(dict(event='interrupt', ticket=self.ticket))

    def emergency(self, message):
        self.estop = message.data
        if self.estop:
            # Latch until a new trial starts, including short pulses between waypoints.
            self.interrupt()

    def place(self, idx, xyz, feedback):
        if monotonic() >= self.deadline:
            raise TimeoutError('COM_TIMEOUT')
        if self.interrupted or self.estop:
            raise RuntimeError('Inactive simulated action')
        self.send(dict(event='execute', ticket=self.ticket, goal=wire_goal(self.goal),
                       remaining_s=max(0., self.deadline-monotonic())))
        phase_index = 0
        confirmed = not self.ros_master
        while not self.interrupted:
            try:
                event = self.events.get(timeout=max(0., self.deadline-monotonic()))
            except Empty as exc:
                raise TimeoutError('COM_TIMEOUT: Gazebo actuator did not reply') from exc
            if self.interrupted or event.get('ticket') != self.ticket:
                raise RuntimeError('Interrupted simulation goal')
            if event['event'] == 'abort':
                raise PickFailure(event['fail_code'], event['reason'])
            if not confirmed:
                if event['event'] != 'confirm':
                    raise ValueError('Missing actuator confirmation')
                # A delayed execute must revalidate its UUID and remaining budget on the board.
                self.send(dict(event='confirmed', ticket=self.ticket,
                               remaining_s=max(0., self.deadline-monotonic())))
                confirmed = True
                continue
            if event['event'] == 'result':
                error_mm = event['place_err_mm']
                if not 0 <= error_mm <= BENCH['handoff']['part_tolerance_m'] * 1000:
                    raise PickFailure('JIG_GRASP_FAIL', 'Invalid simulated placement error')
                if phase_index != len(PICK_PHASES):
                    raise PickFailure('JIG_GRASP_FAIL', 'Missing actuator feedback')
                return error_mm
            if (event['event'] != 'feedback' or phase_index >= len(PICK_PHASES)
                    or event['phase'] != PICK_PHASES[phase_index]):
                raise ValueError('Invalid simulator phase')
            feedback(event['phase'], event['progress'])
            phase_index += 1
        raise RuntimeError('Interrupted simulation goal')


class ArmedServer(PickServer):
    def accepts(self, request):
        return self.trial.accepts(request)

    def accept(self, request):
        if self.trial.goal is None or request != self.trial.goal:
            return GoalResponse.REJECT
        return super().accept(request)

    def execute(self, handle):
        fixture = self.trial
        if bytes(handle.goal_id.uuid).hex() != fixture.ticket:
            handle.abort()
            self.busy.release()
            return PickPlace.Result(success=False, fail_code='JIG_GRASP_FAIL')
        try:
            return super().execute(handle)
        finally:
            fixture.goal = None


class MasterServer(PickServer):
    """Opt-in simulation only. The ROS master supplies both the goal and its UUID."""
    accepts = staticmethod(stopped_belt_goal)

    def __init__(self, trial):
        if (CFG['system']['mode'] != 'sim' or CFG['system']['exp_tag'] != 'dev_test'
                or trial.accepts is not stopped_belt_goal):
            raise ValueError('ROS master requires a routed simulation fixture')
        trial.ros_master = True
        super().__init__(trial)

    def sole_server(self):
        return self.trial.node.count_publishers(ENDPOINT+'/_action/feedback') == 1

    def accept(self, request):
        if not self.sole_server():
            return GoalResponse.REJECT
        return super().accept(request)

    def execute(self, handle):
        # The busy lock was acquired in accept(). Bind the ticket before dispatch.
        self.trial.ticket = bytes(handle.goal_id.uuid).hex()
        self.trial.goal = handle.request
        return super().execute(handle)

    def execute_goal(self, goal, feedback):
        try:
            if not self.sole_server():
                raise RuntimeError('Ambiguous PickPlace server')
            return super().execute_goal(goal, feedback)
        except Exception:
            # Notify the simulated actuator before releasing the ticket on timeout or cancel.
            self.trial.interrupt()
            raise
        finally:
            # Drop references before PickServer releases the busy lock.
            self.trial.goal = None


def board_server(*, routes=False, ros_master=False):
    require_simulation()
    device = Path('/proc/device-tree/model').read_text().strip('\0\n')
    if platform.machine() != 'aarch64' or 'Jetson' not in device:
        raise RuntimeError('Expected real Jetson')
    os.environ.update(usb_environment('jetson'))
    rclpy.init()
    node = rclpy.create_node(SERVER)
    output_lock = Lock()

    def send(msg):
        with output_lock:
            print(json.dumps(msg, allow_nan=False), flush=True)

    fixture = BoardFixture(node, send, routes=routes)
    node.create_subscription(Bool, '/cell/emergency_stop', fixture.emergency,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    server = MasterServer(fixture) if ros_master else ArmedServer(fixture)
    try:
        with spinning(node, multi=True):
            if ros_master and not server.sole_server():
                raise RuntimeError('Expected one USB PickPlace server')
            send(dict(event='ready', host=socket.gethostname(), device=device, server=SERVER, routes=routes,
                      ros_master=ros_master))
            try:
                for line in sys.stdin:
                    msg = json.loads(line)
                    fixture.receive(msg)
            finally:
                if fixture.goal is not None:
                    with suppress(BrokenPipeError):
                        fixture.interrupt()
    finally:
        server.server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


def master_client(ticket, serialized_goal):
    """Separate process so the rest of the laptop stays on ROS loopback."""
    os.environ.update(usb_environment('pc'))
    rclpy.init()
    node = rclpy.create_node('part_a_usb_mock_master')
    try:
        with spinning(node):
            goal = PickPlace.Goal(**json.loads(serialized_goal))
            try:
                result = send_pick(node, goal, lambda: None,
                                   goal_uuid=RosUUID(uuid=list(UUID(hex=ticket).bytes)), required_server=SERVER)
            except TimeoutError as exc:
                # An incomplete ROS exchange is distinct from a server-side failure.
                result = dict(goal_uuid=ticket, idx=goal.pocket_idx, transport_failure='COM_TIMEOUT', reason=str(exc))
            print(json.dumps(result, allow_nan=False), flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


class JetsonActions:
    def __init__(self, trial, *, routes=False, ros_master=False):
        if ros_master and not routes:
            raise ValueError('ROS master needs a fixed-grid route fixture')
        self.ros_master = ros_master
        self.trial = trial
        self.routes = routes
        self.events = Queue()
        self.closing = False
        self.active = False
        self.ticket = None

    def __enter__(self):
        if not self.trial.guarded or self.trial.planner is None:
            raise ValueError('First verify the Gazebo simulation and Jetson planner')
        if self.routes and not callable(getattr(self.trial, 'place_goal', None)):
            raise ValueError('Routed goals require the guarded route fixture')
        flags = ['--routes'] if self.routes else []
        if self.ros_master:
            flags.append('--ros-master')
        command = self.trial.planner.remote_python('-u', '-m', 'bearing_workcell.hil_action', '--serve', *flags)
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        text=True, bufsize=1)
        self.reader = Thread(target=self.read_events, daemon=True)
        self.reader.start()
        try:
            self.board = self.wait_event('ready', timeout('pick_place_action'))
            if (self.board['server'] != SERVER or self.board['host'] != self.trial.planner.board['host']
                    or self.board.get('routes', False) != self.routes
                    or self.board.get('ros_master', False) != self.ros_master):
                raise ValueError('Unexpected USB action server')
        except BaseException:
            self.close()
            raise
        return self

    def read_events(self):
        try:
            for line in self.process.stdout:
                msg = json.loads(line)
                if msg['event'] == 'interrupt' and (
                        self.ros_master or self.active and msg.get('ticket') == self.ticket):
                    self.trial.arm.interrupt()
                self.events.put(msg)
        finally:
            if (self.active or self.ros_master) and not self.closing:
                self.trial.arm.interrupt()
            self.events.put(dict(event='disconnect'))

    def send(self, event, **data):
        print(json.dumps(dict(event=event, ticket=self.ticket, **data), allow_nan=False),
              file=self.process.stdin, flush=True)

    def wait_event(self, expected, seconds, client=None):
        end = monotonic() + seconds
        while monotonic() < end:
            if client is not None and client.poll() is not None:
                self.client_reply(client)
                raise RuntimeError(f'USB ROS client ended before {expected}')
            try:
                msg = self.events.get(timeout=min(.2, max(0., end-monotonic())))
            except Empty:
                continue
            if msg['event'] != expected or (expected != 'ready' and msg.get('ticket') != self.ticket):
                raise RuntimeError(f'Expected {expected} from Jetson, received {msg}')
            return msg
        raise TimeoutError('COM_TIMEOUT: waiting for Jetson '+expected)

    def client_reply(self, client):
        output, _ = client.communicate(timeout=timeout('inspect_service'))
        if client.returncode != 0:
            raise ConnectionError(f'USB PickPlace client exited with code {client.returncode}')
        result = json.loads(output)
        if result.get('goal_uuid') != self.ticket:
            raise ValueError('Unexpected USB PickPlace result UUID')
        if result.get('transport_failure') == 'COM_TIMEOUT':
            raise TimeoutError(result['reason'])
        return result

    def actuate(self, request, msg):
        goal, idx = wire_goal(request), request.pocket_idx
        started = monotonic()
        if self.ros_master:
            self.send('confirm')
            msg = self.wait_event('confirmed', timeout('modbus_io'))
        if not 0 < msg['remaining_s'] <= timeout('pick_place_action'):
            raise TimeoutError('Invalid or expired board deadline')
        self.trial.arm.deadline = started + msg['remaining_s']
        self.trial.record('JetsonActionGoal', idx=idx, goal_uuid=self.ticket,
                          host=self.board['host'], server=SERVER, goal=goal)

        def progress(phase, ratio):
            self.send('feedback', phase=phase, progress=ratio)
        try:
            if self.ros_master:
                self.trial.check_joint_allowed()
            if self.routes:
                error = self.trial.place_goal(request, progress)
            else:
                xyz = [request.pick_x_m, request.pick_y_m, request.pick_z_m]
                error = self.trial.place(idx, xyz, progress)
            if monotonic() >= self.trial.arm.deadline:
                raise TimeoutError('Gazebo action budget exhausted')
        except Exception as exc:
            self.trial.arm.interrupt()
            self.trial.record('SimulationAbort', idx=idx, during=self.trial.stage,
                              fail_code=failure_code(exc), reason=str(exc))
            self.send('abort', fail_code=failure_code(exc), reason=str(exc))
            return False
        else:
            self.send('result', place_err_mm=error)
            return True

    def serve(self):
        """Serve an independent USB ROS client, without per-goal SSH registration."""
        if not self.ros_master:
            raise RuntimeError('Use the ROS master profile')
        aborted_ticket = None
        try:
            while True:
                try:
                    msg = self.events.get(timeout=timeout('modbus_io'))
                except Empty:
                    continue  # Idle server. No action in progress.
                if msg['event'] == 'interrupt':
                    # Keep ROS alive for get_result. Both sides latch a stop until restart.
                    continue
                if (msg['event'] == 'confirmed' and aborted_ticket is not None
                        and msg.get('ticket') == aborted_ticket):
                    # The board may have replied while the local confirmation wait expired.
                    # Never execute a late acknowledgement or close ROS before get_result.
                    continue
                if msg['event'] != 'execute':
                    raise ConnectionError('Unexpected Jetson message: '+msg['event'])
                self.ticket = UUID(hex=msg['ticket']).hex
                request = PickPlace.Goal(**msg['goal'])
                if not stopped_belt_goal(request):
                    raise ValueError('Invalid routed goal from board')
                self.active = True
                try:
                    self.actuate(request, msg)
                except (TimeoutError, RuntimeError) as exc:
                    self.trial.arm.interrupt()
                    aborted_ticket = self.ticket
                    self.send('abort', fail_code=failure_code(exc), reason=str(exc))
                self.active = False
                self.trial.arm.deadline = float('inf')
        finally:
            if self.active:
                self.trial.arm.interrupt()
            self.active = False
            self.trial.arm.deadline = float('inf')

    def pick(self, idx, xyz):
        return self.pick_goal(test_goal(idx, xyz))

    def pick_goal(self, request):
        """Pass the same float32 ROS goal through admission, execution and audit."""
        accepts = stopped_belt_goal if self.routes else supported
        if not accepts(request):
            raise ValueError('Unsupported goal for the selected simulation fixture')
        request = deserialize_message(serialize_message(request), PickPlace.Goal)
        goal = wire_goal(request)
        idx = request.pocket_idx
        self.ticket = uuid4().hex
        self.active = True
        client = None
        awaiting_actuator = False
        try:
            if not self.ros_master:
                self.send('arm', goal=goal)
                self.wait_event('armed', timeout('inspect_service'))
            client = subprocess.Popen([sys.executable, '-m', 'bearing_workcell.hil_action', '--client',
                                       self.ticket, json.dumps(goal)], stdout=subprocess.PIPE, text=True)
            msg = self.wait_event('execute', timeout('inspect_service')*2, client)
            awaiting_actuator = True
            if msg['goal'] != goal:
                raise ValueError('Received unexpected goal from board')
            self.actuate(request, msg)
            awaiting_actuator = False
            result = self.client_reply(client)
            if result['idx'] != idx or result['status'] not in (4, 5, 6):
                raise ValueError('Unexpected PickPlace pocket or terminal status')
            terminal = dict(**result, server=SERVER, host=self.board['host'])
            record_pick(self.trial, terminal)
            return terminal
        except BaseException as exc:
            self.trial.arm.interrupt()
            if awaiting_actuator:
                with suppress(BrokenPipeError):
                    self.send('abort', fail_code=failure_code(exc), reason=str(exc))
            if isinstance(exc, (TimeoutError, ConnectionError, subprocess.TimeoutExpired)):
                self.trial.record('PickTransportFailure', idx=idx, goal_uuid=self.ticket,
                                  fail_code='COM_TIMEOUT', reason=str(exc), server=SERVER)
            raise
        finally:
            self.active = False
            self.trial.arm.deadline = float('inf')
            if client is not None:
                if client.poll() is None:
                    client.kill()
                client.wait(timeout=timeout('inspect_service'))
                client.stdout.close()

    def close(self, *, check=False):
        self.closing = True
        with suppress(BrokenPipeError):
            self.process.stdin.close()
        try:
            finish_worker(self.process, 'Jetson action server', check=check)
        finally:
            self.reader.join(timeout=timeout('inspect_service'))
            if not self.reader.is_alive():
                self.process.stdout.close()
        if check and self.reader.is_alive():
            raise TimeoutError('COM_TIMEOUT: Jetson action reader still running')

    def __exit__(self, exc_type, exc, traceback):
        self.close(check=exc_type is None)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--serve', action='store_true')
    group.add_argument('--client', nargs=2, metavar=('UUID','GOAL'))
    parser.add_argument('--routes', action='store_true', help='Allow team-pitch A/B/NG simulation goals')
    parser.add_argument('--ros-master', action='store_true', help='Accept routed USB ROS goals without prearming')
    args = parser.parse_args()
    if args.ros_master and not args.routes:
        parser.error('--ros-master requires --routes')
    if args.routes and not args.serve:
        parser.error('--routes requires --serve')
    if args.serve:
        board_server(routes=args.routes, ros_master=args.ros_master)
    else:
        master_client(*args.client)
