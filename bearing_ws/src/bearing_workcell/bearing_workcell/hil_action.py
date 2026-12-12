"""One armed PickPlace goal on Jetson USB ROS, with Gazebo as the simulated actuator."""
import argparse
from contextlib import suppress
import json
from math import dist, isfinite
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
from .hil import spinning, usb_environment
from .pick_action import PICK_PHASES, PickFailure, PickServer, failure_code, record_pick, send_pick, supported, test_goal
from .settings import BENCH, CFG, OFFSETS, timeout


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
    xyz = (goal.pick_x_m, goal.pick_y_m, goal.pick_z_m)
    return dist(xyz, (x, y, z+part_height(goal.part_type))) <= BENCH['pick_tolerance_m']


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

    def interrupt(self):
        if not self.interrupted:
            self.interrupted = True
            self.events.put(dict(event='abort'))
            if self.goal is not None:
                self.send(dict(event='interrupt', ticket=self.ticket))

    def emergency(self, message):
        self.estop = message.data
        if self.estop:
            # Latch until a new trial starts, including short pulses between waypoints.
            self.interrupt()

    def place(self, idx, xyz, feedback):
        self.send(dict(event='execute', ticket=self.ticket, goal=wire_goal(self.goal),
                       remaining_s=max(0., self.deadline-monotonic())))
        phase_index = 0
        while not self.interrupted:
            try:
                event = self.events.get(timeout=max(0., self.deadline-monotonic()))
            except Empty as exc:
                raise TimeoutError('COM_TIMEOUT: Gazebo actuator did not reply') from exc
            if self.interrupted or event.get('ticket') != self.ticket:
                raise RuntimeError('Interrupted simulation goal')
            if event['event'] == 'abort':
                raise PickFailure(event['fail_code'], event['reason'])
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


def board_server(*, routes=False):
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
    server = ArmedServer(fixture)
    try:
        with spinning(node, multi=True):
            send(dict(event='ready', host=socket.gethostname(), device=device, server=SERVER, routes=routes))
            try:
                for line in sys.stdin:
                    msg = json.loads(line)
                    if msg['event'] == 'arm':
                        fixture.arm_goal(msg)
                    elif fixture.goal is not None and msg.get('ticket') == fixture.ticket:
                        fixture.events.put(msg)
                    else:
                        raise ValueError('Unexpected or stale actuator message')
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
    def __init__(self, trial, *, routes=False):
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
        command = self.trial.planner.remote_python('-u', '-m', 'bearing_workcell.hil_action', '--serve', *flags)
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        text=True, bufsize=1)
        self.reader = Thread(target=self.read_events, daemon=True)
        self.reader.start()
        try:
            self.board = self.wait_event('ready', timeout('pick_place_action'))
            if (self.board['server'] != SERVER or self.board['host'] != self.trial.planner.board['host']
                    or self.board.get('routes', False) != self.routes):
                raise ValueError('Unexpected USB action server')
        except BaseException:
            self.close()
            raise
        return self

    def read_events(self):
        try:
            for line in self.process.stdout:
                msg = json.loads(line)
                if msg['event']=='interrupt' and self.active and msg.get('ticket')==self.ticket:
                    self.trial.arm.interrupt()
                self.events.put(msg)
        finally:
            if self.active and not self.closing:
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
            self.send('arm', goal=goal)
            self.wait_event('armed', timeout('inspect_service'))
            client = subprocess.Popen([sys.executable, '-m', 'bearing_workcell.hil_action', '--client',
                                       self.ticket, json.dumps(goal)], stdout=subprocess.PIPE, text=True)
            msg = self.wait_event('execute', timeout('inspect_service')*2, client)
            awaiting_actuator = True
            if msg['goal'] != goal:
                raise ValueError('Received unexpected goal from board')
            self.trial.record('JetsonActionGoal', idx=idx, goal_uuid=self.ticket,
                              host=self.board['host'], server=SERVER, goal=goal)
            self.trial.arm.deadline = monotonic() + min(timeout('pick_place_action'), msg['remaining_s'])
            def progress(phase, ratio):
                self.send('feedback', phase=phase, progress=ratio)
            try:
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
            else:
                self.send('result', place_err_mm=error)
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
                client.wait()
                client.stdout.close()

    def close(self):
        self.closing = True
        with suppress(BrokenPipeError):
            self.process.stdin.close()
        try:
            self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.reader.join(timeout=1)
        self.process.stdout.close()

    def __exit__(self, *exc):
        self.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--serve', action='store_true')
    group.add_argument('--client', nargs=2, metavar=('UUID','GOAL'))
    parser.add_argument('--routes', action='store_true', help='Allow team-pitch A/B/NG simulation goals')
    args = parser.parse_args()
    if args.routes and not args.serve:
        parser.error('--routes requires --serve')
    if args.serve:
        board_server(routes=args.routes)
    else:
        master_client(*args.client)
