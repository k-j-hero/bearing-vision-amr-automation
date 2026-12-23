"""Field feedback and read-only laptop observer. Gazebo runs in a different process/domain."""
import argparse
from contextlib import contextmanager
from datetime import datetime
import json
from math import atan2, cos, degrees, hypot, isfinite, pi, radians, sin
import os
from pathlib import Path
import socket
import subprocess
import sys
from threading import Thread
from time import monotonic, sleep, time_ns
import urllib.request

from .field_arm import _bounds
from .settings import ARM, BENCH, CFG, NET, OFFSETS, STATES, timeout
from .joint_relay import ticks as tick_angles
from .telemetry import NODE as TELEMETRY_NODE, QUEUE, TOPIC as TELEMETRY, packet
from .twin_belt import STATES as BELT, decode, endpoint, poll
from .twin_cell import DOBOT, FORE, REAR, Odometry, compose, demo, docked_base, inverse
from .twin_view import BEYOND_URDF, LOOKS, looks

PERIOD = BENCH['poll_ms'] / 1000
FRAME = 'so101_base_link'
DOCK_LIMIT_MM = 30.
CELL = '/cell/state'
MARKER = '/amr/marker_pose'
DOBOT_STATES, SUCTION, ODOM = '/dobot/joint_states', '/dobot/suction_active', '/odom'
SLOTS = ('SLOT_A', 'SLOT_B')
ARM_NODES = ('bearing_field_vision', 'bearing_ik_cell')
SLOT_STATES = ('READY_EMPTY', 'LOADING', 'FULL_WAIT', 'HANDOVER_LOCKED', 'ON_AMR', 'RETURNING_LOCKED')


@contextmanager
def joint_stream(node, arm, *, idle_read=None):
    """Export encoder samples. The host alone decides whether an idle read is permitted."""
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
    from sensor_msgs.msg import JointState

    sent = 0
    publisher = node.create_publisher(JointState, STATES, 1)

    def publish():
        nonlocal sent
        if idle_read is not None:
            idle_read()
        sample = getattr(arm, 'latest_sample', None)
        if not sample or sample[0] <= sent:
            return
        stamp, angles = sample
        sent = stamp
        msg = JointState(name=list(ARM), position=list(angles))
        msg.header.frame_id = FRAME
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        try:
            publisher.publish(msg)
        except RuntimeError:
            pass  # Telemetry failure cannot alter a motion result.

    timer = node.create_timer(PERIOD, publish, callback_group=MutuallyExclusiveCallbackGroup())
    try:
        yield
    finally:
        node.destroy_timer(timer)
        node.destroy_publisher(publisher)


class Observations:
    """Independently expire observations on source wall time and local monotonic time."""
    def __init__(self, docked=False):
        self.values = {}
        self.bounds = _bounds()
        self.odometry = Odometry()
        self.dock = self.stand = docked_base()      # where `odom` counts from, and the last DOCKED place
        self.lifted = False         # the Dobot took a tray since the last `odom`: the next trip starts at the dock
        self.driven = None          # its last `odom` since then
        self.rover = None           # its place from UDP packets, kept until the next one
        self.docked = docked        # the operator says the TB3 stands at the dock when its odometry starts

    def accept(self, key, stamp, value, ttl):
        age = (time_ns()-stamp) / 1e9
        # docs/08 F-C02 permits <50 ms cross-host clock skew.
        if -.05 <= age < ttl and stamp > self.values.get(key, (0,))[0]:
            self.values[key] = (stamp, monotonic()+ttl-max(0., age), value)

    def reachable(self, angles):
        return all(lo-BEYOND_URDF <= q <= hi+BEYOND_URDF for q, (lo, hi) in zip(angles, self.bounds, strict=True))

    def joints(self, msg):
        if (msg.header.frame_id != FRAME or len(msg.name) != len(ARM)
                or len(msg.position) != len(ARM) or set(msg.name) != set(ARM)):
            return
        angles = [msg.position[msg.name.index(name)] for name in ARM]
        if not self.reachable(angles):
            return
        stamp = msg.header.stamp
        self.accept('arm', stamp.sec*10**9+stamp.nanosec, angles, timeout('camera_frame'))

    def cell(self, msg):
        try:
            row = json.loads(msg.data)
            if row['mode'] != 'real' or type(row['estop_latched']) is not bool:
                return
            dt = datetime.fromisoformat(row['timestamp'])
            if dt.tzinfo is None:
                return
            data = [row['cell_state'], row['amr_state'], row['estop_latched']]
            if any(not isinstance(s, str) or not s.isidentifier() or len(s) > 64 for s in data[:2]):
                return
            for name in SLOTS:
                slot = row['slots'][name]
                count, state = slot['count'], slot['fsm']
                if (type(count) is not int or state not in SLOT_STATES
                        or not 0 <= count <= slot['capacity'] == CFG['system']['tray_capacity']):
                    return
                data.append([state, count])
            self.accept('cell', int(dt.timestamp()*1e9), data, timeout('workcell_verify_place'))
        except (ValueError, TypeError, KeyError, OverflowError, OSError, RecursionError):
            return

    def marker(self, msg):
        # B publishes planar residuals relative to its docking target, not a map transform.
        pos, q = msg.pose.position, msg.pose.orientation
        if (msg.header.frame_id != 'base_link' or q.x or q.y or pos.z
                or not abs(hypot(q.w, q.z)-1.) < 1e-5):
            return
        values = [1000*pos.x, 1000*pos.y, degrees(atan2(2*q.z*q.w, 1-2*q.z*q.z))]
        if all(map(isfinite, values)):
            stamp = msg.header.stamp
            self.accept('marker', stamp.sec*10**9+stamp.nanosec, values, timeout('camera_frame'))

    def dobot(self, msg):
        if set(msg.name) != set(DOBOT) or len(msg.name) != len(DOBOT) or len(msg.position) != len(DOBOT):
            return
        angles = [msg.position[msg.name.index(name)] for name in DOBOT]
        if all(isfinite(q) and abs(q) < 4. for q in angles):
            stamp = msg.header.stamp
            self.accept('dobot', stamp.sec*10**9+stamp.nanosec, angles, timeout('camera_frame'))

    def drive(self, row, now):
        """Place of the TB3 from its own packet. `odom` counts metres and degrees from where it stood docked."""
        if row['state'] == 'DOCKED':
            marker = [float(row.get(k, 0.) if 'odom' in row else row[k]) for k in ('dx_mm', 'dy_mm', 'dyaw_deg')]
            if not all(map(isfinite, marker)):
                raise ValueError
            if hypot(*marker[:2]) > DOCK_LIMIT_MM:      # a distance to the marker, not a docking error
                marker = [0., 0., 0.]
            self.dock = self.stand = Odometry().base((0., 0., 0.), marker)
            self.driven = None
            self.accept('marker', now, marker, timeout('camera_frame'))
            return self.dock
        if 'odom' not in row:
            return None
        x, y, yaw = map(float, row['odom'])
        if not all(map(isfinite, (x, y, yaw))) or hypot(x, y) > 5.:
            raise ValueError
        now_at = x, y, radians(yaw)
        if self.driven and self.rover and hypot(x, y) < .05 and hypot(x-self.driven[0], y-self.driven[1]) > .1:
            # A docking retry counts from zero again where the TB3 stands. After a load it is a new trip instead,
            # also when the last one was broken off and somebody put the TB3 back.
            self.dock = self.stand if self.lifted else compose(self.rover, inverse(now_at))
        self.driven, self.lifted = now_at, False
        return compose(self.dock, now_at)

    def telemetry(self, msg):
        """One of part B's UDP packets, passed on by the central Pi. Goes by arrival time, not its own clock."""
        row, now = packet(msg.data), time_ns()
        try:
            kind = row['type']
            if kind == 'so101':
                angles = tick_angles(json.dumps(row['ticks']))
                if angles and self.reachable(angles):
                    self.accept('arm', now, angles, timeout('camera_frame'))
            elif kind == 'dobot':
                if type(row.get('suction')) is bool:
                    self.accept('suction', now, row['suction'], float('inf'))
                    self.lifted |= row['suction']
                if row.get('j_deg'):
                    joints = page_joints(dict(zip(('j1', 'j2', 'j3', 'j4'), row['j_deg'], strict=True)))
                    if joints:
                        self.accept('dobot', now, joints, timeout('camera_frame'))
            elif kind == 'conveyor' and row['state'] in BELT:
                # The controller ends a move with DONE or FAULT. An IDLE in between comes from another sender.
                belt = self.values.get('belt')
                if row['state'] == 'IDLE' and belt and belt[2] == 'MOVING' and monotonic() < belt[1]:
                    return
                self.accept('belt', now, row['state'], timeout('conveyor_step')+(2. if row['state'] == 'MOVING' else 0.))
            elif kind == 'tb3':
                self.rover = self.drive(row, now)
        except (KeyError, TypeError, ValueError):
            return

    def suction(self, msg):
        self.accept('suction', time_ns(), bool(msg.data), float('inf'))  # published on change only

    def odom(self, msg):
        pos, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = [pos.x, pos.y, atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]
        if msg.header.frame_id.endswith('odom') and all(map(isfinite, values)):
            stamp = msg.header.stamp
            self.accept('odom', stamp.sec*10**9+stamp.nanosec, values, timeout('camera_frame'))

    def belt(self, data, host):
        if host != NET['conveyor_modbus_host']:
            return
        try:
            stamp, state = decode(data)
        except ValueError:
            return
        self.accept('belt', stamp, state, timeout('modbus_io'))

    def snapshot(self):
        now = monotonic()
        rows = {key: value for key, (_, end, value) in self.values.items() if now < end}
        marker = rows.get('marker')
        if marker is None and self.odometry.anchor is None and (
                self.docked or rows.get('cell', ('', ''))[1] == 'TRAY_LOADED'):
            marker = [0., 0., 0.]           # loaded means docked, within the docking tolerance
        base = self.odometry.base(rows.pop('odom', None), marker)
        base = base or self.rover
        if base:
            rows['tb3'] = base
        return rows


def dobot_page(url, keep, period=.25):
    """Joint angles from the Dobot teaching page of part B, which owns the serial port.

    Only its status address is read: the page moves the arm from other GET addresses. It answers
    after a motion ends, so ask one question at a time and never pile up requests.
    """
    if not url.endswith('/api/status'):
        raise ValueError('Only the status address of the Dobot page may be read')
    while True:
        try:
            with urllib.request.urlopen(url, timeout=25) as reply:
                row = json.loads(reply.read(8192))['pose']
            keep.update(stamp=time_ns(), joints=page_joints(row))
        except (OSError, ValueError, KeyError, TypeError):
            sleep(1)
        sleep(period)


def page_joints(row):
    """Firmware degrees to the drawn joints, or None for a pose the arm cannot take (not homed yet)."""
    a, b, c = (radians(float(row[k])) for k in ('j1', 'j2', 'j3'))
    if not all(map(isfinite, (a, b, c))) or REAR*sin(b)+FORE*cos(c) < .06:
        return None
    return [a, b, pi/2+c-b, -c]


def observe(pipe, viewer, listen, page=None, docked=False, tb3_domain=None, belt=None):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.context import Context
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from nav_msgs.msg import Odometry as OdometryMsg
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, String
    from .joint_relay import LATEST, NODE, RELAY

    state, seen, moving = Observations(docked), {}, {}
    if belt:
        Thread(target=poll, args=(belt, moving), daemon=True).start()
    if page:
        Thread(target=dobot_page, args=(page, seen), daemon=True).start()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        if listen:
            udp.bind(listen)
            udp.setblocking(False)
        rclpy.init(args=[])
        node = rclpy.create_node('field_twin_observer', enable_rosout=False, start_parameter_services=False)
        rover, spinner = node, None
        if tb3_domain is not None:      # a TB3 started with its own domain; nothing is published there
            apart = Context()
            rclpy.init(args=[], context=apart, domain_id=tb3_domain)
            rover = rclpy.create_node('field_twin_observer', context=apart, enable_rosout=False,
                                      start_parameter_services=False)
            spinner = SingleThreadedExecutor(context=apart)
            spinner.add_node(rover)
        try:
            def only(topic, expected, receive, node=node):
                def accept(msg):
                    sources = node.get_publishers_info_by_topic(topic)
                    if len(sources) == 1 and (not expected or sources[0].node_name in expected):
                        receive(msg)
                return accept

            node.create_subscription(JointState, STATES, only(STATES, ARM_NODES, state.joints), 1)
            # On Wi-Fi the Jetson is out of reach and the central Pi passes the same samples on.
            node.create_subscription(JointState, RELAY, only(RELAY, (NODE,), state.joints), LATEST)
            node.create_subscription(String, TELEMETRY, only(TELEMETRY, (TELEMETRY_NODE,), state.telemetry), QUEUE)
            node.create_subscription(JointState, DOBOT_STATES, only(DOBOT_STATES, ('dobot_handover',), state.dobot), 1)
            node.create_subscription(Bool, SUCTION, only(SUCTION, ('dobot_handover',), state.suction),
                                     QoSProfile(depth=1))
            rover.create_subscription(OdometryMsg, ODOM, only(ODOM, (), state.odom, rover), qos_profile_sensor_data)
            node.create_subscription(PoseStamped, MARKER,
                                     only(MARKER, ('tb3_aruco_dock_detector',), state.marker), 1)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(String, CELL, only(CELL, ('bearing_orchestrator',), state.cell), qos)
            next_tick = 0.
            while rclpy.ok() and viewer.poll() is None:
                rclpy.spin_once(node, timeout_sec=max(0., next_tick-monotonic()))
                if monotonic() < next_tick:
                    continue
                next_tick = monotonic()+PERIOD
                if spinner:
                    for _ in range(5):
                        spinner.spin_once(timeout_sec=0.)
                if listen:
                    for _ in range(32):
                        try:
                            data, peer = udp.recvfrom(64)
                        except BlockingIOError:
                            break
                        state.belt(data, peer[0])
                if moving:
                    state.accept('belt', moving['stamp'], moving['state'], timeout('modbus_io'))
                if seen.get('joints'):
                    state.accept('dobot', seen['stamp'], seen['joints'], timeout('camera_frame'))
                payload = json.dumps([monotonic(), state.snapshot()], allow_nan=False).encode()
                try:
                    pipe.send(payload)
                except BlockingIOError:
                    pass  # Drop a snapshot instead of buffering obsolete poses.
                except (BrokenPipeError, ConnectionRefusedError):
                    break
        except ExternalShutdownException:
            pass
        except RuntimeError:
            # Humble may report RCLError if the signal arrives while creating a wait set.
            if rclpy.ok():
                raise
        finally:
            if spinner:
                spinner.shutdown(timeout_sec=0.)
                rover.destroy_node()
                rclpy.try_shutdown(context=apart)
            node.destroy_node()
            rclpy.try_shutdown()


def play(pipe, viewer):
    """Synthetic story through the same pipe and odometry anchoring as live data."""
    odometry, start = Odometry(), monotonic()
    while viewer.poll() is None:
        state = demo(monotonic()-start)
        if state is None:
            print('Demo finished', flush=True)
            return
        base = odometry.base(state.pop('odom'), state.get('marker'))
        if base:
            state['tb3'] = base
        try:
            pipe.send(json.dumps([monotonic(), state], allow_nan=False).encode())
        except BlockingIOError:
            pass
        except (BrokenPipeError, ConnectionRefusedError):
            return
        try:
            viewer.wait(PERIOD)
        except subprocess.TimeoutExpired:
            pass


def base_yaw(path):
    survey = json.loads(path.read_text(encoding='utf-8'))
    yaw = survey['base_yaw_rad']
    if type(yaw) not in (float, int) or not isfinite(yaw):
        raise ValueError('Expected measured SO-101 base yaw in radians')
    for key in ('so101_base', 'conveyor_pick_zone', 'slot_a_origin', 'slot_b_origin', 'camera_d435i'):
        if survey['workspace_offsets_m'][key] != OFFSETS[key]:
            raise ValueError('Viewer and installation offsets disagree: '+key)
    return yaw


def viewer_env(domain):
    if not 0 <= domain <= 101 or domain in (NET['ros_domain_id'], int(os.getenv('ROS_DOMAIN_ID', '0'))):
        raise ValueError('Reserve a distinct local ROS domain for the viewer (0..101)')
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(domain),
               GAZEBO_IP='127.0.0.1',
               GAZEBO_MODEL_DATABASE_URI='')
    # Use the installed Humble default RMW in this local domain. Never inherit the
    # field peer list or require a machine-specific CycloneDDS overlay for the screen.
    for key in ('RMW_IMPLEMENTATION', 'CYCLONEDDS_URI', 'GAZEBO_MASTER_URI', 'ROS_DISCOVERY_SERVER',
                'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE'):
        env.pop(key, None)
    return env


def ticks(text):
    values = [int(v) for v in text.split(',')]
    if len(values) != len(ARM) or not all(lo-BEYOND_URDF <= (v-2048)*2*pi/4096 <= hi+BEYOND_URDF
                                          for v, (lo, hi) in zip(values, _bounds())):
        raise ValueError('Expected six encoder ticks inside the joint limits')
    return values


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--view-domain', required=True, type=int, help='Unused localhost ROS domain')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--config', type=Path, help='Same commissioned config.yaml as Jetson')
    parser.add_argument('--belt-listen', type=endpoint, metavar='IP:PORT')
    parser.add_argument('--belt-modbus', type=endpoint, metavar='IP:PORT',
                        help="Read register 1 of part B's conveyor server")
    parser.add_argument('--look', nargs='?', const='bench', choices=LOOKS,
                        help='The photographed brick bench (default) or the scene of the web viewer')
    parser.add_argument('--picture', type=Path, metavar='JPG', help='With --look, keep the overview in this file')
    parser.add_argument('--tb3-docked', action='store_true',
                        help='The TB3 stands at the dock now: follow /odom from there without a marker')
    parser.add_argument('--tb3-domain', type=int, choices=range(102), metavar='N',
                        help='Listen for /odom in this ROS domain when the TB3 is not in the cell domain')
    parser.add_argument('--dobot-page', metavar='URL', help='.../api/status of the Dobot teaching page')
    parser.add_argument('--arm-start', type=ticks, metavar='T1,..,T6',
                        help='With --look, encoder ticks to stand at until the first live sample')
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--demo', action='store_true', help='Synthetic display self-test, no field subscriptions')
    mode.add_argument('--demo-cell', action='store_true', help='Synthetic process story, no field subscriptions')
    mode.add_argument('--nominal', action='store_true', help='Live data drawn at the configured, unsurveyed positions')
    mode.add_argument('--survey', type=Path, help='Survey JSON from the field installation')
    args = parser.parse_args(argv)
    if args.look and not (args.nominal or args.demo_cell) or (args.picture or args.arm_start) and not args.look:
        parser.error('--look goes with --nominal or --demo-cell, --picture and --arm-start with --look')
    if args.look:
        looks(args.look).apply()
    try:
        env = viewer_env(args.view_domain)
        if args.demo or args.demo_cell:
            if args.belt_listen or args.belt_modbus or args.config:
                raise ValueError('No field telemetry during the demo')
            yaw = BENCH['base_yaw_rad']
        else:
            if os.getenv('ROS_DOMAIN_ID') != str(NET['ros_domain_id']):
                raise ValueError('Source the field ROS environment for the read-only observer')
            if args.config:
                import yaml
                from .field_host import activate
                activate(yaml.safe_load(args.config.read_text()))
            yaw = BENCH['base_yaw_rad'] if args.nominal else base_yaw(args.survey)
    except (KeyError, ValueError, TypeError, OSError) as exc:
        parser.error(str(exc))

    sender, receiver = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    with sender, receiver:
        sender.shutdown(socket.SHUT_RD)
        receiver.shutdown(socket.SHUT_WR)
        sender.setblocking(False)
        cmd = [sys.executable, '-m', 'bearing_workcell.twin_view', str(receiver.fileno()), str(yaw)]
        if args.demo:
            cmd.append('--demo')
        else:
            cmd.extend(['--offsets', json.dumps(OFFSETS, allow_nan=False)])
        if args.headless:
            cmd.append('--headless')
        if args.look:
            cmd.extend(['--look', args.look])
        if args.picture:
            cmd.extend(['--picture', str(args.picture.resolve())])
        if args.arm_start:
            cmd.extend(['--arm-start', json.dumps(args.arm_start)])
        with subprocess.Popen(cmd, env=env, pass_fds=[receiver.fileno()]) as viewer:
            receiver.close()
            try:
                if args.demo_cell:
                    play(sender, viewer)
                elif not args.demo:
                    observe(sender, viewer, args.belt_listen, args.dobot_page, args.tb3_docked, args.tb3_domain,
                            args.belt_modbus)
                else:
                    viewer.wait()
            except KeyboardInterrupt:
                pass
            finally:
                if viewer.poll() is None:
                    viewer.terminate()
            if viewer.wait() and not args.demo_cell:
                raise SystemExit('Gazebo observer exited')


if __name__ == '__main__':
    main()
