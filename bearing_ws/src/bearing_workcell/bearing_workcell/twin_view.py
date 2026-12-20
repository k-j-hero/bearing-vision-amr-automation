"""Private Gazebo Classic display process. Never import field drivers or serve control requests."""
import argparse
from contextlib import ExitStack, contextmanager
import json
from math import cos, pi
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

LIGHTS = ('idle', 'moving', 'fault', 'done', 'online', 'estop', 'count_a', 'count_b', 'marker_seen')
JOINTS = (*ARM, 'table_mount', *LIGHTS)
LIFT = .014


def slider(joint):
    joint.set('type', 'prismatic')
    axis = ET.SubElement(joint, 'axis')
    tag(axis, 'xyz', '0 0 1')
    limits = ET.SubElement(axis, 'limit')
    tag(limits, 'lower', '0')
    tag(limits, 'upper', '1.1')


def indicators(arm):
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
        joint = ET.SubElement(arm, 'joint', name=name, type='prismatic')
        ET.SubElement(joint, 'pose', relative_to='__model__').text = vec(
            (x, y, OFFSETS['table_height_abs']-LIFT/2, 0, 0, 0))
        tag(joint, 'parent', 'display_root')
        tag(joint, 'child', name+'_lamp')
        slider(joint)
        link = ET.SubElement(arm, 'link', name=name+'_lamp')
        ET.SubElement(link, 'pose', relative_to=name).text = '0 0 0 0 0 0'
        tag(link, 'gravity', 'false')
        for i in range(6 if name.startswith('count_') else 1):
            shape(link, 'strip_'+str(i), (0, 0, -i*LIFT), (.009, .011), color, False)


def scene(directory, yaw, namespace):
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
    mount = arm.find("joint[@name='table_mount']")
    tag(ET.SubElement(arm, 'link', name='display_root'), 'gravity', 'false')
    fixed = ET.SubElement(arm, 'joint', name='base_anchor', type='fixed')
    tag(fixed, 'parent', 'world')
    tag(fixed, 'child', 'display_root')
    mount.find('parent').text = 'display_root'
    slider(mount)
    x, y, z = OFFSETS['so101_base']
    # Stow beneath the table whenever no measured feedback is available.
    mount.find('pose').text = vec((x, y, z+OFFSETS['table_height_abs']-1., 0, 0, yaw))
    indicators(arm)
    for link in arm.findall('link'):
        tag(link, 'kinematic', 'true')
    for plugin in ('joint_pose_trajectory', 'joint_state_publisher'):
        element = ET.SubElement(arm, 'plugin', name='view_'+plugin,
                                filename='libgazebo_ros_'+plugin+'.so')
        ros = ET.SubElement(element, 'ros')
        tag(ros, 'namespace', namespace)
        tag(element, 'update_rate', 1000/BENCH['poll_ms']*2)
        if plugin == 'joint_state_publisher':
            for name in JOINTS:
                tag(element, 'joint_name', name)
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
    proc = subprocess.Popen(cmd, start_new_session=True)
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


def render(node, channel, server, client, args, namespace):
    import rclpy
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    actual = None
    recent = []

    def feedback(msg):
        nonlocal actual
        if set(msg.name) == set(JOINTS) and len(msg.position) == len(JOINTS):
            actual = tuple(msg.position[msg.name.index(j)] for j in JOINTS)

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
        target = display(state)
        if pub.get_subscription_count():
            msg = JointTrajectory(joint_names=list(JOINTS), points=[JointTrajectoryPoint(positions=target)])
            msg.header.frame_id = 'world'
            pub.publish(msg)
            recent.append(target)
            del recent[:-4]
        status = ('LIVE' if 'arm' in state else 'NO_SAMPLE', state.get('belt'), state.get('cell'))
        if previous != status:
            print('SO-101=%s  conveyor=%s  cell=%s' % status, flush=True)
            previous = status
        marker = state.get('marker')
        if last_marker != marker and (not marker or not last_marker or now >= next_marker):
            text = 'dx=%.2f mm dy=%.2f mm dyaw=%.2f deg' % tuple(marker) if marker else 'NO_SAMPLE'
            print('TB3 marker residual '+text, flush=True)
            last_marker, next_marker = marker, now+.5
        # The live pose can change every frame. Match recent sends within four ticks.
        if actual is not None and any(max(abs(a-b) for a, b in zip(sent, actual, strict=True)) < 1e-4
                                      for sent in ([target] if args.demo else recent)):
            deadline = now+timeout('pick_place_action')
            actual = None
            if args.demo:
                matched = matched or now
                if args.headless or now-matched > 1.2:
                    print('Gazebo readback %d/5 matches' % (step+1), flush=True)
                    step += 1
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
        path.write_text(scene(Path(tmp), args.yaw, namespace))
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
