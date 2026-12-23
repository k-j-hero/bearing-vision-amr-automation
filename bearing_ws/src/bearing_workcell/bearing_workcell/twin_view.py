"""Private Gazebo Classic display process. Never import field drivers or serve control requests."""
import argparse
from contextlib import ExitStack, contextmanager
from importlib import import_module
import json
from math import atan2, cos, pi, sin
import os
from pathlib import Path
import socket
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic
import xml.etree.ElementTree as ET

from .fixture import gazebo_arm, robot, world
from .geometry import shape, tag, vec
from .settings import ARM, BENCH, NET, OFFSETS, timeout
from .twin_belt import STATES as BELT
from .kinematics import TCP
from .twin_cell import DOBOT, DROP, HIDDEN, REACH, Objects, add_models, cup, free_link, jaw_point

LIGHTS = ('idle', 'moving', 'fault', 'done', 'online', 'estop', 'count_a', 'count_b', 'marker_seen')
JOINTS = (*ARM, 'table_mount', *LIGHTS)
LIFT = .014
BEYOND_URDF = .15           # rad. The folded park and travel poses pass the drawing's limits a little
LAMP_XY = {}
LOOKS = {'bench': 'field_look', 'web': 'web_look', 'web-top': 'web_top'}


def looks(name):
    return import_module('.'+LOOKS[name], __package__)


def indicators(space):
    """Prismatic display elements. These are only indicators, with no bearing or tray poses."""
    x, y, _ = OFFSETS['conveyor_pick_zone']
    x += BENCH['body_width_m']/2+.025
    colors = ['0.36 0.58 1', '1 0.62 0.08', '1 0.1 0.05', '0.14 0.94 0.4']
    lights = [(x, y-.03-i*.027, color) for i, color in enumerate(colors)]
    a, b, _ = OFFSETS['so101_base']
    lights += [(a+.078, b, '0.05 .95 .94'), (a+.078, b+.028, '1 .1 .05')]
    for key, color in [('slot_a_origin', '.10 .61 1'), ('slot_b_origin', '.1 .92 .6')]:
        sx, sy, _ = OFFSETS[key]
        lights.append((sx-BENCH['tray']['width_m']/2-.02, sy, color))
    mx, my, _ = OFFSETS['dock_marker_wall']
    lights.append((mx, my, '.72 .28 .95'))
    for name, (x, y, color) in zip(LIGHTS, lights, strict=True):
        LAMP_XY[name] = (x, y)
        link = free_link(space, 'lamp_'+name)
        for i in range(6 if name.startswith('count_') else 1):
            shape(link, 'strip_'+str(i), (0, 0, -i*LIFT), (.009, .011), color, False)


def scene(directory, yaw, namespace, *, look=None, camera=False):
    root = ET.fromstring(world(True, directory, '608ZZ', suction=False, route_fixture=True, route_feed=True))
    root.set('version', '1.7')
    space = root.find('world')
    tag(space, 'gravity', '0 0 0')
    table = space.find("model[@name='test_cell']/link")
    shape(table, 'display_floor', (0., 0., -.01), (4., 4., .02), '.12 .16 .21', False)
    space.remove(space.find("model[@name='tread']"))
    path = directory/'so101.urdf'
    path.write_text(robot(gazebo=True))
    arm = ET.fromstring(gazebo_arm(path)).find('model')
    arm.set('name', 'so101')
    space.append(arm)
    # Strip *all* bench plugins, cameras, contacts and ros2_control before loading.
    for parent in list(space.iter()):
        for child in list(parent):
            if child.tag in ('sensor', 'plugin', 'collision'):
                parent.remove(child)
    # Kinematic links follow revolute targets, but a slider or a joint to the world leaves
    # them in place while joint readback still agrees. Show or hide whole models instead.
    tag(arm, 'pose', vec((0, 0, -1, 0, 0, 0)))
    tag(ET.SubElement(arm, 'link', name='display_root'), 'gravity', 'false')
    # The real arm parks a little past the drawing's limits. Gazebo would stop short of it.
    for name in ARM:
        limit = arm.find(f"joint[@name='{name}']/axis/limit")
        for key, sign in (('lower', -1), ('upper', 1)):
            limit.find(key).text = str(float(limit.findtext(key))+sign*BEYOND_URDF)
    mount = arm.find("joint[@name='table_mount']")
    mount.find('parent').text = 'display_root'
    x, y, z = OFFSETS['so101_base']
    mount.find('pose').text = vec((x, y, z+OFFSETS['table_height_abs'], 0, 0, yaw))
    indicators(space)
    for link in arm.findall('link'):
        tag(link, 'kinematic', 'true')
    for plugin in ('joint_pose_trajectory', 'joint_state_publisher'):
        element = ET.SubElement(arm, 'plugin', name='view_'+plugin,
                                filename='libgazebo_ros_'+plugin+'.so')
        ros = ET.SubElement(element, 'ros')
        tag(ros, 'namespace', namespace)
        tag(element, 'update_rate', 1000/BENCH['poll_ms']*2)
        if plugin == 'joint_state_publisher':
            for name in ARM:
                tag(element, 'joint_name', name)
    add_models(root, directory, namespace)
    if look:
        looks(look).dress(root, namespace, camera)
    return ET.tostring(root, encoding='unicode')


def display(state):
    cell = state.get('cell')
    counts = [c[1] for c in cell[3:]] if cell else [0, 0]
    lights = [state.get('belt') == name for name in BELT]
    lights += [bool(cell and not cell[2]), bool(cell and cell[2]), *counts, 'marker' in state]
    return [*state.get('arm', [0.]*len(ARM)), float('arm' in state), *(LIFT*x for x in lights)]


def demo_state(step):
    # Synthetic samples in the private domain only. No field inputs or service calls.
    if step == 4:
        return {}
    q = [float(a+(b-a)*(1-cos(pi*step/3))/2) for a, b in
         zip(BENCH['park_rad'], BENCH['approach_rad'], strict=True)]
    data = dict(arm=q, belt=BELT[step], cell=['DEMO', 'DEMO', step == 2,
                                            ['LOADING', step], ['LOADING', 6-step]])
    if step == 3:
        data['marker'] = [4., -2., 1.]
    return data


def receive(channel, last):
    for _ in range(128):
        try:
            last = json.loads(channel.recv(4096))
        except BlockingIOError:
            break
    return last


@contextmanager
def child(*cmd):
    # pip's OpenCV points Qt at its own plugins on import. gzclient cannot load them and exits.
    env = {k: v for k, v in os.environ.items() if not k.startswith('QT_QPA_')}
    proc = subprocess.Popen(cmd, start_new_session=True, env=env)
    try:
        yield proc
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=timeout('inspect_service'))
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


class Movers:
    """Send object poses and check them against Gazebo's own model states."""
    def __init__(self, node, namespace, yaw, rest=None):
        from gazebo_msgs.msg import LinkStates, ModelStates
        from gazebo_msgs.srv import SetEntityState
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory
        self.request, self.trajectory = SetEntityState.Request, JointTrajectory
        self.objects, self.sent, self.arms, self.checked = Objects(yaw), {}, [], {}
        self.actual, self.turn = {}, 0
        self.client = node.create_client(SetEntityState, namespace+'/set_entity_state')
        self.dobot = node.create_publisher(JointTrajectory, namespace+'/dobot/set_joint_trajectory', 1)
        node.create_subscription(ModelStates, namespace+'/model_states', self.models, 1)
        self.yaw, self.tips, self.rest = yaw, [], rest
        node.create_subscription(LinkStates, namespace+'/link_states', self.links, 1)
        node.create_subscription(JointState, namespace+'/dobot/joint_states', self.joints, 1)

    @staticmethod
    def near(a, b):
        return max(abs(p-q) for p, q in zip(a[:3], b[:3])) < 1e-4 and abs(sin((a[3]-b[3])/2)) < 1e-3

    def note(self, name, error):
        self.checked[name] = min(error, self.checked.get(name, float('inf')))

    def models(self, msg):
        for name, pose in zip(msg.name, msg.pose):
            p, q = pose.position, pose.orientation
            self.actual[name] = (p.x, p.y, p.z, 2*atan2(q.z, q.w))
            if name in self.sent:
                self.note(name, max(abs(a-b) for a, b in zip((p.x, p.y, p.z), self.sent[name])))

    def links(self, msg):
        """Compare the drawn tool points with forward kinematics, not with joint readback."""
        for link, tips in (('so101::gripper_link', [t[0] for t in self.tips]),
                           ('dobot_view::dobot_wrist_link', [t[1] for t in self.tips])):
            tips = [t for t in tips if t]
            if tips and link in msg.name:
                p, q = msg.pose[msg.name.index(link)].position, msg.pose[msg.name.index(link)].orientation
                x, y, z = TCP if link.startswith('so101') else (DROP, 0., REACH)
                # v + 2w(q x v) + 2q x (q x v)
                cx, cy, cz = q.y*z-q.z*y, q.z*x-q.x*z, q.x*y-q.y*x
                at = (p.x+x+2*(q.w*cx+q.y*cz-q.z*cy), p.y+y+2*(q.w*cy+q.z*cx-q.x*cz),
                      p.z+z+2*(q.w*cz+q.x*cy-q.y*cx))
                self.note(link, min(max(abs(a-b) for a, b in zip(at, t)) for t in tips))

    def joints(self, msg):
        if self.arms and set(msg.name) == set(DOBOT):
            q = [msg.position[msg.name.index(n)] for n in DOBOT]
            self.note('dobot_joints', min(max(abs(a-b) for a, b in zip(q, s)) for s in self.arms))

    def update(self, state, now):
        from trajectory_msgs.msg import JointTrajectoryPoint
        lamps = self.rest.lamps(state, HIDDEN) if self.rest else {}
        if self.rest:
            state = self.rest.fill(state)
        poses = {**self.objects.update(state, now), **lamps}
        shown = dict(zip(JOINTS, display(state), strict=True))
        poses['so101'] = (0., 0., shown['table_mount']-1., 0.)
        for name, (x, y) in LAMP_XY.items():
            lit = shown[name]
            poses['lamp_'+name] = (x, y, OFFSETS['table_height_abs']-LIFT/2+lit, 0.) if lit else HIDDEN
        self.tips = [*self.tips[-7:], (jaw_point(state['arm'], self.yaw) if 'arm' in state else None,
                                       cup(state['dobot']) if 'dobot' in state else None)]
        if self.client.service_is_ready():
            # The service queue drops bursts. Resend until Gazebo reports the pose, a few per tick.
            late = [n for n in poses if n in self.actual and not self.near(self.actual[n], poses[n])]
            self.turn += 1
            shift = self.turn % len(late) if late else 0
            for name in (late[shift:]+late[:shift])[:6]:
                pose = poses[name]
                req = self.request()
                req.state.name, req.state.reference_frame = name, 'world'
                p, q = req.state.pose.position, req.state.pose.orientation
                p.x, p.y, p.z = map(float, pose[:3])
                q.z, q.w = sin(pose[3]/2), cos(pose[3]/2)
                self.client.call_async(req)
                self.sent[name] = pose
        if 'dobot' in state and self.dobot.get_subscription_count():
            msg = self.trajectory(joint_names=list(DOBOT), points=[JointTrajectoryPoint(positions=state['dobot'])])
            msg.header.frame_id = 'world'
            self.dobot.publish(msg)
            self.arms = [*self.arms[-5:], list(state['dobot'])]


def save(path, data):
    """Replace the picture in one step, so a reader never sees half a frame."""
    if data.startswith(b'\xff\xd8'):
        part = path.with_name('.'+path.name+'.part')
        part.write_bytes(data)
        part.replace(path)


def render(node, channel, server, client, args, namespace):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    actual = None
    recent = []
    rest = None
    if args.look:
        rest = looks(args.look).Rest(args.arm_start)
    movers = Movers(node, namespace, args.yaw, rest)
    if args.picture:
        node.create_subscription(CompressedImage, namespace+'/look/image_raw/compressed',
                                 lambda msg: save(args.picture, bytes(msg.data)), qos_profile_sensor_data)
    next_check = monotonic()+2

    def feedback(msg):
        nonlocal actual
        if set(msg.name) == set(ARM) and len(msg.position) == len(ARM):
            actual = tuple(msg.position[msg.name.index(j)] for j in ARM)

    pub = node.create_publisher(JointTrajectory, namespace+'/set_joint_trajectory', 1)
    node.create_subscription(JointState, namespace+'/joint_states', feedback, 1)
    step, incoming, previous = 0, (0., {}), None
    next_tick, matched = 0., None
    started = monotonic()
    last_marker, next_marker = None, 0.
    deadline = monotonic()+timeout('pick_place_action')
    while rclpy.ok() and (not client or client.poll() is None):
        if server.poll() is not None:
            raise RuntimeError('Gazebo exited before the observer')
        rclpy.spin_once(node, timeout_sec=max(0., next_tick-monotonic()))
        now = monotonic()
        if now < next_tick:
            continue
        next_tick = now+BENCH['poll_ms']/1000
        if args.demo:
            state = demo_state(step)
        else:
            incoming = receive(channel, incoming)
            if now-max(started, incoming[0]) > timeout('pick_place_action'):
                raise TimeoutError('Observer process lost')
            state = incoming[1] if now-incoming[0] < BENCH['poll_ms']*3/1000 else {}
        movers.update(state, now)
        target = display(rest.fill(state) if rest else state)[:len(ARM)]
        if now >= next_check:
            next_check = now+5
            worst = sorted(movers.checked.items(), key=lambda kv: -kv[1])[:3]
            print('Gazebo readback error (m, rad): '+', '.join('%s %.4f' % row for row in worst), flush=True)
            movers.checked.clear()
        extra = tuple('LIVE' if k in state else 'NO_SAMPLE' for k in ('dobot', 'tb3'))
        if pub.get_subscription_count():
            msg = JointTrajectory(joint_names=list(ARM), points=[JointTrajectoryPoint(positions=target)])
            msg.header.frame_id = 'world'
            pub.publish(msg)
            recent.append(target)
            del recent[:-4]
        status = ('LIVE' if 'arm' in state else 'NO_SAMPLE', state.get('belt'), state.get('cell'), *extra)
        if previous != status:
            print('SO-101=%s  conveyor=%s  cell=%s  Dobot=%s  TB3=%s' % status, flush=True)
            previous = status
        marker = state.get('marker')
        if last_marker != marker and (not marker or not last_marker or now >= next_marker):
            text = 'dx=%.2f mm dy=%.2f mm dyaw=%.2f deg' % tuple(marker) if marker else 'NO_SAMPLE'
            print('TB3 marker residual '+text, flush=True)
            last_marker, next_marker = marker, now+.5
        # The live pose can change every frame. Match recent sends within four ticks.
        if actual is not None and any(max(abs(a-b) for a, b in zip(sent, actual, strict=True)) < 1e-4
                                      for sent in ([target] if args.demo else recent)):
            tip = movers.checked.get('so101::gripper_link', 1.)
            if args.demo and 'arm' in state and tip > .001:
                continue                    # joints agree but the arm is not drawn there
            deadline = now+timeout('pick_place_action')
            actual = None
            if args.demo:
                matched = matched or now
                if args.headless or now-matched > 1.2:
                    print('Gazebo readback %d/5 matches' % (step+1), flush=True)
                    step += 1
                    movers.checked.clear()
                    movers.tips.clear()
                    matched = None
                    if step == 5:
                        print('PASS: synthetic Gazebo telemetry, including signal loss', flush=True)
                        return
        if now > deadline:
            raise TimeoutError(f'No matching Gazebo readback. expected={target}, received={actual}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fd', type=int)
    parser.add_argument('yaw', type=float)
    parser.add_argument('--demo', action='store_true')
    parser.add_argument('--offsets', type=json.loads)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--look', choices=LOOKS)
    parser.add_argument('--picture', type=Path)
    parser.add_argument('--arm-start', type=json.loads)
    args = parser.parse_args()
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or int(os.environ['ROS_DOMAIN_ID']) == NET['ros_domain_id']:
        parser.error('The visualizer requires an isolated localhost domain')
    if args.offsets:
        OFFSETS.update(args.offsets)
    import rclpy
    from rclpy.executors import ExternalShutdownException
    namespace = f'/twin_{os.getpid()}'
    with socket.socket(fileno=args.fd) as channel, TemporaryDirectory(prefix='cell-view-') as tmp:
        channel.setblocking(False)
        path = Path(tmp)/'observer.world'
        path.write_text(scene(Path(tmp), args.yaw, namespace, look=args.look, camera=bool(args.picture)))
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            os.environ['GAZEBO_MASTER_URI'] = 'http://127.0.0.1:'+str(sock.getsockname()[1])
        rclpy.init(args=[])
        node = rclpy.create_node('field_twin_viewer')
        try:
            with ExitStack() as stack:
                gz = stack.enter_context(child('gzserver', '-s', 'libgazebo_ros_init.so', str(path),
                                               '--ros-args', '--log-level', 'warn'))
                gui = None if args.headless else stack.enter_context(child('gzclient'))
                render(node, channel, gz, gui, args, namespace)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        except RuntimeError:
            # Humble may report RCLError if the signal arrives while creating a wait set.
            if rclpy.ok():
                raise
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
