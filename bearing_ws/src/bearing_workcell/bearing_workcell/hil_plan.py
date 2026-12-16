"""Use a real Jetson to solve waypoints for a guarded Gazebo fixture over a logged-in SSH socket."""
from contextlib import contextmanager
from hashlib import sha256
import json
from math import acos, cos, degrees, isfinite, sin
from pathlib import Path
import platform
import shlex
import socket
import subprocess
import sys
from time import monotonic

import numpy as np

from .hil import finish_worker
from .kinematics import forward, solve
from .pick_action import PickFailure
from .settings import ARM, BENCH, NET, OFFSETS, SHARE, timeout


def urdf_digest():
    return sha256((SHARE / 'models/so101/so101_new_calib.urdf').read_bytes()).hexdigest()


def check_targets(targets):
    values = np.asarray(targets, dtype=float)
    if values.shape not in ((8, 4), (9, 4)) or not np.isfinite(values).all():
        raise ValueError('Expected eight targets or nine with a tray entry waypoint')


def verify_solution(targets, angles, limits):
    """Validate the whole reply against local joint limits and tabletop-frame FK before moving."""
    check_targets(targets)
    joints = np.asarray(angles, dtype=float)
    if joints.shape != (len(targets), len(ARM)) or not np.isfinite(joints).all():
        raise ValueError('Invalid Jetson joint array')
    low = [float(item['lower']) for item in limits]
    high = [float(item['upper']) for item in limits]
    if np.any(joints < low) or np.any(joints > high):
        raise ValueError('Jetson solution exceeds URDF limits')
    yaw = BENCH['base_yaw_rad']
    basis = np.array([[cos(yaw), -sin(yaw), 0], [sin(yaw), cos(yaw), 0], [0, 0, 1]])
    worst = 0.0
    for target, q in zip(targets, joints):
        position, rotation = forward(q[:-1])
        world_position = basis @ position + OFFSETS['so101_base']
        error_mm = float(np.linalg.norm(world_position - target[:3]) * 1000)
        tilt_deg = degrees(acos(np.clip((np.trace(rotation) - 1) / 2, -1, 1)))
        if error_mm > .3 or tilt_deg > .3 or abs(q[-1] - target[3]) > 1e-7:
            raise ValueError('Jetson solution misses the requested position, orientation or jaw angle')
        worst = max(worst, error_mm)
    return worst


def serve():
    """Pure kinematics on the board. Reads one request and emits one response per pocket."""
    device = Path('/proc/device-tree/model').read_text().strip('\0\n')
    if platform.machine() != 'aarch64' or 'Jetson' not in device:
        raise RuntimeError('Expected a Jetson board')
    print(json.dumps(dict(host=socket.gethostname(), device=device, arch=platform.machine(),
                          urdf_sha256=urdf_digest())), flush=True)
    for line in sys.stdin:
        request = json.loads(line)
        targets = request['targets']
        check_targets(targets)
        start = monotonic()
        angles = [solve(*target) for target in targets]
        print(json.dumps(dict(idx=request['idx'], joints=angles, solve_ms=(monotonic() - start) * 1000),
                         allow_nan=False), flush=True)


class JetsonPlanner:
    def __init__(self, control_socket):
        self.path = Path(control_socket).resolve()
        self.process = None
        self.connection = None
        self.stream = None
        self.board = None

    def __enter__(self):
        if not self.path.is_socket():
            raise ValueError(f'Expected an active SSH control socket at {self.path}')
        command = self.remote_python('-u', '-m', 'bearing_workcell.hil_plan')
        self.connection, child = socket.socketpair()
        try:
            with child:
                self.process = subprocess.Popen(command, stdin=child, stdout=child)
            self.stream = self.connection.makefile('rb')
            self.connection.settimeout(timeout('pick_place_action'))
            self.board = self.receive()
            if self.board.get('arch') != 'aarch64' or 'Jetson' not in self.board.get('device', ''):
                raise ValueError('Invalid Jetson identity')
            if self.board['urdf_sha256'] != urdf_digest():
                raise ValueError('Laptop and Jetson SO-101 URDF checksums differ')
            return self
        except BaseException:
            self.close()
            raise

    def remote_python(self, *args):
        # SSH gets a shell string. Quote both the command and each relative script argument.
        script = 'cd ~/part-a-20261212 && source jetson.bash >&2 && exec ' + shlex.join(['python', *args])
        return ['ssh', '-T', '-S', str(self.path), '-o', 'BatchMode=yes', '-o', 'ProxyCommand=false',
                '-o', 'StrictHostKeyChecking=yes', 'ssafy@' + NET['hil_jetson_ip'], shlex.join(['bash', '-c', script])]

    @contextmanager
    def seating_worker(self, tool):
        if tool.is_absolute() or '..' in tool.parts or tool.name != 'verify_seating.py':
            raise ValueError('Expected a relative path to the simulation seating tool on Jetson')
        command = self.remote_python('-u', str(tool), '--serve')
        link, child = socket.socketpair()
        with link, child:
            with subprocess.Popen(command, stdin=child, stdout=child) as process:
                child.close()
                completed = False
                try:
                    with link.makefile('rb') as stream:
                        link.settimeout(timeout('pick_place_action'))
                        ready = read_seat_reply(stream)
                        if ready != dict(ready=True, host=self.board['host']):
                            raise ValueError('Unexpected seating worker identity')
                        yield SeatVerifier(link, stream, self.board['host'])
                        completed = True
                finally:
                    link.shutdown(socket.SHUT_WR)
                    finish_worker(process, 'Jetson seat verifier', limit='workcell_verify_place',
                                  check=completed)

    def receive(self):
        line = self.stream.readline(16384)
        if not line.endswith(b'\n'):
            raise ConnectionError('Jetson planner stopped or returned an incomplete response')
        return json.loads(line)

    def plan(self, idx, targets, limits):
        check_targets(targets)
        start = monotonic()
        request = json.dumps(dict(idx=idx, targets=targets), allow_nan=False).encode() + b'\n'
        self.connection.settimeout(timeout('inspect_service'))
        self.connection.sendall(request)
        reply = self.receive()
        elapsed_ms = round((monotonic() - start) * 1000, 3)
        if reply['idx'] != idx:
            raise ValueError('Jetson planner pocket index mismatch')
        worst_mm = verify_solution(targets, reply['joints'], limits)
        evidence = dict(**self.board, solve_ms=reply['solve_ms'], roundtrip_ms=elapsed_ms,
                        max_fk_error_mm=worst_mm, targets_m_rad=targets, commands_rad=reply['joints'])
        return reply['joints'], evidence

    def close(self, *, check=False):
        if self.stream is not None:
            self.stream.close()
        if self.connection is not None:
            self.connection.close()
        if self.process is not None:
            finish_worker(self.process, 'Jetson planner', check=check)

    def __exit__(self, exc_type, exc, traceback):
        self.close(check=exc_type is None)


def read_seat_reply(stream):
    line = stream.readline(65536)
    if not line.endswith(b'\n'):
        raise ConnectionError('Incomplete seating worker response')
    return json.loads(line)


class SeatVerifier:
    def __init__(self, link, stream, host):
        self.link = link
        self.stream = stream
        self.host = host
        self.last_stamp = -1

    def measure(self, count, run_name, after_stamp, action_deadline):
        start = monotonic()
        budget = min(timeout('workcell_verify_place'), action_deadline-start)
        if budget <= 0:
            raise TimeoutError('No remaining PickPlace budget for seating')
        after_stamp = max(after_stamp, self.last_stamp)
        request = dict(count=count, run_name=run_name, after_stamp=after_stamp, budget_s=budget)
        self.link.settimeout(budget)
        self.link.sendall(json.dumps(request, allow_nan=False).encode()+b'\n')
        reply = read_seat_reply(self.stream)
        elapsed = monotonic()-start
        if elapsed >= budget:
            raise TimeoutError('Jetson seating round trip exceeded its budget')
        expected = f'logs/dev/{run_name}-seats/pocket-{count}'
        if reply.get('saved') != expected:
            raise ValueError('Unexpected Jetson seating response path')
        report = reply['result']
        if report.get('passed') is not True:
            reasons = report.get('failures') or [r.get('failures') for r in report.get('frames', [])]
            raise PickFailure(report['fail_code'], f'{expected}: {reasons}')
        frame, = report['frames']
        if (frame['passed'] is not True or frame['expected_filled'] != count or len(frame['pockets']) != 6
                or frame['sim_stamp_ns'] <= after_stamp):
            raise ValueError('Unexpected Jetson seating report or stale image')
        pocket = frame['pockets'][count-1]
        candidate, = pocket['candidates']
        offset = candidate['offset_mm']
        if (pocket['idx'] != count-1 or not isfinite(offset) or
                not 0 <= offset <= BENCH['handoff']['part_tolerance_m']*1000):
            raise ValueError('Invalid Jetson seating offset')
        self.last_stamp = frame['sim_stamp_ns']
        return dict(host=self.host, saved=expected, result=report, place_err_mm=offset,
                    roundtrip_ms=round(elapsed * 1000, 3))


if __name__ == '__main__':
    serve()
