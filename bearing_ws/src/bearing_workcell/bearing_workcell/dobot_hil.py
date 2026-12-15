"""Articulated suction-tool test fixture. Uses only the guarded, loopback Gazebo world.

135/147 mm links: Dobot Magician V2 User Guide V2.3.1, §2.4.2. Shoulder and
tool offsets are model assumptions from jkaniuka/magician_ros2 at 6d322f4c,
dobot_description/model/magician.urdf.xacro. Part B owns the production server.
"""
from math import acos, atan2, ceil, cos, hypot, pi, sin
from threading import Lock
from time import monotonic, sleep
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from action_msgs.msg import GoalStatus
from gazebo_msgs.srv import SpawnEntity
from sensor_msgs.msg import JointState
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup

from bearing_interfaces.action import HandoverTray
from .evidence import dump
from .geometry import shape, tag, vec
from .handoff_fixture import verify_team_datums
from .hardware import cup_seconds, handoff_check, MAGICIAN
from .pick_action import wait
from .settings import BENCH, CFG, OFFSETS, timeout
from .tray import T, TrayProfile


MODEL = 'part_a_magician_hil'
TOOL = MODEL + '::tip'
COMMAND = '/part_a_magician_hil/command'
ACTION = '/cell/handover_tray'
JOINTS = ['base_yaw', 'shoulder_pitch', 'elbow_relative', 'parallel_wrist', 'cup_yaw']
PHASES = ['APPROACH_TRAY', 'GRASP_TRAY', 'TRANSFER', 'RELEASE_TRAY']
SHOULDER, UPPER, FOREARM, WRIST, CUP = .131305, .135, .147, .060, .060
TABLE = np.array([0., 0., OFFSETS['table_height_abs']])
MOUNT = TABLE + OFFSETS['dobot_base']
SLOT = TABLE + OFFSETS['slot_a_origin']
DECK = TABLE + OFFSETS['tb3_dock_deck']
H = BENCH['handoff']


def make_model(name, stationary=False):
    doc = ET.Element('sdf', version='1.7')
    model = ET.SubElement(doc, 'model', name=name)
    tag(model, 'static', str(stationary).lower())
    return doc, model


def joint(model, name, parent, child, axis=None):
    j = ET.SubElement(model, 'joint', name=name, type='revolute' if axis else 'fixed')
    tag(j, 'parent', parent)
    tag(j, 'child', child)
    if axis:
        a = ET.SubElement(j, 'axis')
        tag(a, 'xyz', axis)
        limits = ET.SubElement(a, 'limit')
        tag(limits, 'lower', -pi)
        tag(limits, 'upper', pi)


def arm_model():
    doc, model = make_model(MODEL)
    elbow_z = SHOULDER + UPPER
    cup_x = FOREARM + WRIST
    links = [
        ('base', (0,0,0), (0,0,SHOULDER/2), (.079,SHOULDER)),
        ('turn', (0,0,SHOULDER), (0,0,0), (.035,.025)),
        ('upper', (0,0,SHOULDER), (0,0,UPPER/2), (.014,UPPER)),
        ('forearm', (0,0,elbow_z), (FOREARM/2,0,0), (FOREARM,.025,.025)),
        ('wrist', (FOREARM,0,elbow_z), (WRIST/2,0,0), (WRIST,.020,.020)),
        ('tool', (cup_x,0,elbow_z), (0,0,-CUP/2), (.006,CUP)),
        ('tip', (cup_x,0,elbow_z-CUP), (0,0,.003), (T['cup_diameter_m']/2,.006))]
    for name, frame, centre, size in links:
        link = ET.SubElement(model, 'link', name=name)
        tag(link, 'pose', vec((*frame,0,0,0)))
        tag(link, 'gravity', 'false')
        mass = ET.SubElement(link, 'inertial')
        tag(mass, 'mass', .10)
        inertia = ET.SubElement(mass, 'inertia')
        for diagonal in ['ixx', 'iyy', 'izz']:
            tag(inertia, diagonal, .002)
        # Servo kinematics; no collision claim for moving arm links.
        shape(link, name, centre, size, '0.82 0.32 0.08', False)
    joint(model, 'root', 'world', 'base')
    for i, axis in enumerate(['0 0 1', '0 1 0', '0 1 0', '0 1 0', '0 0 1']):
        joint(model, JOINTS[i], links[i][0], links[i+1][0], axis)
    joint(model, 'tip_fixed', 'tool', 'tip')
    plugin = ET.SubElement(model, 'plugin', name='part_a_magician_joint_replay',
                           filename='libgazebo_set_joint_positions_plugin.so')
    tag(plugin, 'topic_name', COMMAND)
    return ET.tostring(doc, encoding='unicode')


def deck_model():
    """Fixed test deck. The tray remains a free body after the virtual release."""
    doc, model = make_model('part_a_tb3_deck_hil', stationary=True)
    link = ET.SubElement(model, 'link', name='support')
    deck = BENCH['deck_fixture']
    opening = np.asarray(deck['opening_m'], dtype=float)
    tray = np.array([T['width_m'], T['depth_m']])
    lip, bevel = deck['lip_m'], deck['bevel_m']
    kp, kd = deck['support_kp'], deck['support_kd']
    # Preserve the independent fixture's original base footprint and support Z.
    footprint = tray + .012
    if (opening.shape != (2,) or not np.all(np.isfinite([lip, bevel, kp, kd]))
            or not 0 < 2*bevel < lip or min(kp, kd) <= 0 or not np.all(
                (opening > tray) & (opening + 4*bevel <= footprint))):
        raise ValueError('Invalid deck opening, bevel or support contact')
    color = '.22 .32 .29'
    shape(link, 'deck', (0, 0, -.003), (*footprint, .006), color)
    # Limit ODE contact chatter at the loaded tray/deck interface. Leave the
    # conveyor, bearing contacts, joint solver and friction settings unchanged.
    floor = link.find("collision[@name='deck']")
    ode = ET.SubElement(ET.SubElement(ET.SubElement(floor, 'surface'), 'contact'), 'ode')
    tag(ode, 'kp', kp)
    tag(ode, 'kd', kd)
    # The upper half of a rotated square provides a 45° entry. Its inner
    # corner touches the vertical wall at lip - bevel, never inside the opening.
    for axis in range(2):
        span = opening[1-axis]
        for sign in (-1, 1):
            xy = [0., 0.]
            xy[axis] = sign * (opening[axis]/2 + bevel)
            yaw = axis*pi/2
            wall = f'rail_{axis}_{sign}'
            shape(link, wall, (*xy, (lip-bevel)/2), (2*bevel, span, lip-bevel),
                  color, rpy=(0, 0, yaw))
            side = np.sqrt(2)*bevel
            shape(link, wall+'_entry', (*xy, lip-bevel), (side, span, side),
                  color, rpy=(0, pi/4, yaw))
    return ET.tostring(doc, encoding='unicode')


def coordinates(xyz):
    x, y, z = xyz-MOUNT
    return np.array([hypot(x,y), atan2(y,x), z])


def cartesian(polar):
    r, yaw, h = polar
    return MOUNT + [r*cos(yaw), r*sin(yaw), h]


def handover_targets(source, destination):
    """Team waypoints in Gazebo world metres, measured from each support plane."""
    grip = np.array([0., 0., TrayProfile.TEAM.contact_m])
    lift = np.array([0., 0., H['lift_m']])
    start, end = source + grip, destination + grip
    return start + lift, start, start + lift, end + lift, end, end + lift


def solve(xyz):
    radius, yaw, h = coordinates(xyz)
    r = radius-WRIST
    z = h+CUP-SHOULDER
    bend = acos((r*r+z*z-UPPER*UPPER-FOREARM*FOREARM)/(2*UPPER*FOREARM))
    angle = atan2(z,r) + atan2(FOREARM*sin(bend), UPPER+FOREARM*cos(bend))
    shoulder, elbow = pi/2-angle, bend-angle
    motors = np.array([yaw, shoulder, elbow, -yaw])
    low, high = np.array(MAGICIAN['joint_deg']).T
    if np.any(np.degrees(motors) < low) or np.any(np.degrees(motors) > high):
        raise ValueError('Magician joint limit')
    return np.degrees(motors), [yaw, shoulder, elbow-shoulder, -elbow, -yaw]


class DobotHIL:
    _cancel_pending = False

    def __init__(self, trial):
        if not trial.guarded:
            raise RuntimeError('Independent Gazebo bench required')
        self.trial = trial
        self.node = trial.node
        self.require_free_endpoint()
        self.group = ReentrantCallbackGroup()
        self.commands = []
        self.before = None
        self._goal_lock = Lock()
        self._tray_claimed = False
        self.after = None
        self.deadline = float('inf')
        trial.calls[SpawnEntity] = self.node.create_client(SpawnEntity, '/spawn_entity',
                                                           callback_group=self.group)
        self.sender = self.node.create_publisher(JointState, COMMAND, 5)
        for model, position, description in [(MODEL,MOUNT,arm_model()),
                                             ('part_a_tb3_deck_hil',DECK,deck_model())]:
            request = SpawnEntity.Request(name=model, xml=description)
            request.initial_pose.position.x, request.initial_pose.position.y, request.initial_pose.position.z = position
            request.initial_pose.orientation.w = 1.
            trial.call(SpawnEntity, request)
        # Await the A handoff clear of the tray centre, on the far side from the SO-101 base.
        self.park = MOUNT + [.105, .005, .065]
        self.pose(self.park, 'park')
        self.require_free_endpoint()
        self.server = ActionServer(self.node, HandoverTray, ACTION, self.execute,
                                   goal_callback=self.accept, cancel_callback=self.cancel,
                                   callback_group=self.group)
        self.client = ActionClient(self.node, HandoverTray, ACTION, callback_group=self.group)

    def require_free_endpoint(self):
        if ACTION+'/_action/send_goal' in dict(self.node.get_service_names_and_types()):
            raise RuntimeError('A handover action already exists on this loopback bench')

    def accept(self, request):
        with self._goal_lock:
            if (self.before is None or self._tray_claimed
                    or request.command != 'LOAD_TO_AMR' or request.target_slot != 'SLOT_A'
                    or self.trial.arm.estop or self.trial.arm.interrupted):
                return GoalResponse.REJECT
            # A bench run owns one tray. An aborted lift may already have moved it.
            self._tray_claimed = True
            return GoalResponse.ACCEPT

    def cancel(self, goal):
        # This plugin replays individual positions, not a queued trajectory.
        # Keep the last position and any attached tray until the bench is reset.
        with self.trial.arm.condition:
            if not goal.is_active:
                return CancelResponse.REJECT
            self._cancel_pending = True
            self.trial.arm.interrupt()
            return CancelResponse.ACCEPT

    def check_motion(self):
        if self.trial.arm.estop or self.trial.arm.interrupted:
            raise RuntimeError('Bench stopped')
        if monotonic() >= self.deadline:
            raise TimeoutError('COM_TIMEOUT')

    def command(self, target):
        self.check_motion()
        motors, angles = solve(target)
        msg = JointState(name=JOINTS, position=angles)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        with self.trial.arm.condition:
            self.check_motion()
            self.sender.publish(msg)
        self.commands.append(dict(t_s=monotonic()-self.trial.started, target_m=target.tolist(),
                                  motor_deg=motors.tolist(), relative_joint_rad=angles))

    def pose(self, target, label, carrying=False):
        until = monotonic() + timeout('inspect_service')
        while True:
            self.command(target)
            sleep(.035)
            actual = self.trial.pos(TOOL)
            if np.linalg.norm(actual-target) <= H['pad_tolerance_m']:
                break
            if monotonic() >= until:
                raise RuntimeError('Magician cup did not reach '+label+': '+str(actual))
        tray = self.trial.pos('trial_slot_a')
        self.trial.record('DobotPose', stage=label, goal_m=target.tolist(), cup_m=actual.tolist(),
                          tray_m=tray.tolist())
        if carrying and np.linalg.norm(tray + [0,0,TrayProfile.TEAM.contact_m] - actual) > H['pad_tolerance_m']:
            raise RuntimeError('Tray did not follow the cup at '+label)

    def segment(self, start, end, label, carrying=False):
        first, last = coordinates(start), coordinates(end)
        dr, dyaw, dh = last-first
        length = np.linalg.norm([dr, max(first[0],last[0])*dyaw, dh])
        seconds = cup_seconds(length)
        begin = monotonic()
        steps = max(1, ceil(seconds*25))
        for i in range(1,steps+1):
            u = i/steps
            sleep(max(0, begin+seconds*u-monotonic()))
            self.command(cartesian(first+(3*u*u-2*u**3)*(last-first)))
        self.pose(end, label, carrying)

    def execute(self, goal):
        began = monotonic()
        # The serial fixture shares Trial's joint services with the pick arm.
        previous_deadline = self.trial.arm.deadline
        self.deadline = min(previous_deadline, began+timeout('handover_action'))
        self.trial.arm.deadline = self.deadline
        def feedback(k,progress):
            self.check_motion()
            goal.publish_feedback(HandoverTray.Feedback(phase=PHASES[k], progress_ratio=progress))
        try:
            from .trial import name
            top, pad, lifted, over, drop, retreat = handover_targets(SLOT, DECK)
            feedback(0,0.)
            self.segment(self.park,top,'approach')
            self.segment(top,pad,'touch_pad')
            feedback(1,.25)
            for idx in range(CFG['system']['tray_capacity']):
                self.trial.join('trial_slot_a', f'pocket_{idx}', name(idx),'body', f'seat_{idx}')
            self.trial.join(MODEL,'tip','trial_slot_a','pad','dobot_suction_hil')
            self.segment(pad,lifted,'lift',True)
            feedback(2,.5)
            self.segment(lifted,over,'above_deck',True)
            self.segment(over,drop,'deck_contact',True)
            feedback(3,.9)
            self.trial.release(MODEL,'trial_slot_a','dobot_suction_hil')
            for idx in range(CFG['system']['tray_capacity']):
                self.trial.release('trial_slot_a',name(idx), f'seat_{idx}')
            self.segment(drop,retreat,'retreat')
            sleep(.20)
            self.after=self.trial.pos('trial_slot_a')
            if np.linalg.norm(self.after-DECK)>H['pad_tolerance_m']:
                raise RuntimeError('Released tray missed the deck: '+str(self.after))
            self.part_errors=self.measure_parts(self.after)
            with self.trial.arm.condition:
                self.check_motion()
                elapsed=monotonic()-began
                goal.succeed()
            return HandoverTray.Result(success=True, step_ms=round(elapsed*1000),fail_code='NONE')
        except Exception as exc:
            self.trial.record('DobotFailed',reason=str(exc))
            self.node.get_logger().error(str(exc))
            with self.trial.arm.condition:
                # Humble changes the goal state only after cancel() returns.
                until = monotonic() + timeout('modbus_io')
                while self._cancel_pending and not goal.is_cancel_requested and monotonic() < until:
                    self.trial.arm.condition.wait(.002)
                if self._cancel_pending and goal.is_cancel_requested:
                    goal.canceled()
                else:
                    goal.abort()
            return HandoverTray.Result(success=False, step_ms=round((monotonic()-began)*1000),
                          fail_code='COM_TIMEOUT' if isinstance(exc,TimeoutError) else 'JIG_GRASP_FAIL')
        finally:
            self.trial.arm.deadline = previous_deadline

    def measure_parts(self, tray):
        from .trial import HEIGHT, name
        errors=[]
        for i,(dx,dy) in enumerate(TrayProfile.TEAM.pockets()):
            err=float(np.linalg.norm(self.trial.pos(name(i))-tray-[dx,dy,T['floor_m']+HEIGHT/2]))
            if err>H['part_tolerance_m']:
                raise RuntimeError(f'Pocket {i} centre error {err*1000:.2f} mm')
            errors.append(err*1000)
        return errors

    def handoff(self):
        from .trial import name
        trial=self.trial
        indices=range(CFG['system']['tray_capacity'])
        trial.record('handoff', virtual_grip=True, method='dobot_hil',before_m=[trial.pos(name(i)).tolist() for i in indices])
        frame,_=trial.verify_frame(indices)
        if not cv2.imwrite(str(trial.trace/'filled.png'),frame):
            raise OSError('Could not write filled tray frame')
        before = trial.pos('trial_slot_a')
        if np.linalg.norm(before-SLOT)>H['pad_tolerance_m']:
            raise RuntimeError('Tray off datum')
        verify_team_datums(trial.pos, before)
        self.measure_parts(before)
        handoff_check(before, H['dry_mass_kg']+len(indices)*BENCH['bearings']['608ZZ'][3])
        feedback=[]
        if not self.client.wait_for_server(timeout_sec=timeout('inspect_service')):
            raise TimeoutError('COM_TIMEOUT')
        deadline=monotonic()+timeout('handover_action')+timeout('modbus_io')
        goal=HandoverTray.Goal(command='LOAD_TO_AMR',target_slot='SLOT_A')
        try:
            with self._goal_lock:
                self.before = before
            accepted=wait(self.client.send_goal_async(goal,feedback_callback=lambda x:feedback.append(x.feedback.phase)),deadline)
            if not accepted.accepted:raise RuntimeError('Rejected full tray')
            response=wait(accepted.get_result_async(),deadline)
            result=response.result
            trial.record('DobotHandover',command=goal.command,target_slot=goal.target_slot,
                         status=response.status,feedback=feedback,motor_commands=len(self.commands),
                         result=dict(success=result.success,step_ms=result.step_ms,fail_code=result.fail_code))
            if response.status!=GoalStatus.STATUS_SUCCEEDED or not result.success or feedback!=PHASES:
                raise RuntimeError('Dobot HIL action failed: '+str(result))
            cup=trial.pos(TOOL)
            trial.record('transfer', virtual_grip=True, method='dobot_hil',delta_mm=((self.after-self.before)*1000).tolist(),
                         expected_delta_mm=((DECK-SLOT)*1000).tolist(),tray_before_m=self.before.tolist(),
                         tray_after_m=self.after.tolist(),deck_target_m=DECK.tolist(),
                         cup_clearance_m=float(cup[2]-self.after[2]-TrayProfile.TEAM.contact_m),
                         part_error_mm=self.part_errors,retention_released=True)
            print('PASS: virtual grip only, released 6/6 on simulated deck',flush=True)
        finally:
            dump(trial.trace/'dobot-commands.json',self.commands)
            self.client.destroy()
            self.server.destroy()
