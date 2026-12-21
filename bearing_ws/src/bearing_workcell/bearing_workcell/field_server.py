"""Part A ROS endpoints. The deployment supplies commissioned routes and a live permit."""
from contextlib import nullcontext
from dataclasses import asdict
from math import dist
from threading import Lock
from time import monotonic, time_ns
from types import SimpleNamespace

from bearing_interfaces.srv import InspectPart
from bearing_workcell_interfaces.srv import VerifyPlace
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from .calibration import CalibrationError
from .field_belt import check_pick_budget
from .field_cycle import run_route
from .field_place import measure_place
from .field_vision import inspect_field
from .hil_action import stopped_belt_goal
from .pick_action import PickFailure, PickServer, wait
from .settings import timeout
from .tray_policy import check_xy_error_mm

VERIFY = '/workcell/verify_place'
INSPECT = '/cell/inspect'
STOP = '/cell/emergency_stop'


def exposure(camera, survey, deadline):
    from .field_vision import checked_pose
    frame = camera.capture(deadline=deadline)
    image, info = frame.bgr_info()
    try:
        pose = checked_pose(image, info, frame.serial, survey)
    except CalibrationError as exc:
        exc.frame = frame
        raise
    camera.check(frame)
    return image, pose, frame


def _xyz(obj):
    return obj.pick_x_m, obj.pick_y_m, obj.pick_z_m


class FieldPick(PickServer):
    accepts = staticmethod(stopped_belt_goal)

    def execute_goal(self, goal, feedback):
        return self.trial.cell.dispatch(goal, feedback, self.trial.arm.deadline)


class FieldCell:
    """A single-camera owner and a separate action node on a multi-threaded executor."""
    def __init__(self, vision_node, action_node, camera, survey, detector, arm, routes, permit,
                 *, camera_read=exposure, diagnostic=None, run_id=None, authorize=None,
                 external_stop=False, wait_for_inspect=None):
        self.camera, self.survey, self.detector = camera, survey, detector
        self.arm, self.routes, self.permit = arm, routes, permit
        self.read, self.diagnostic = camera_read, diagnostic
        self.run_id, self.authorize = run_id, authorize
        self.pending = self.ticket = None
        self.lock, self.bus = Lock(), Lock()
        self.active = False
        self.group = ReentrantCallbackGroup()
        self.node = vision_node
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.wait_for_inspect = wait_for_inspect
        if not external_stop:
            self.stop_sub = vision_node.create_subscription(Bool, STOP, self.emergency, qos)
        self.inspect_srv = vision_node.create_service(InspectPart, INSPECT, self.inspect,
                                                      callback_group=self.group)
        self.verify_srv = vision_node.create_service(VerifyPlace, VERIFY, self.verify,
                                                     callback_group=self.group)
        self.client = action_node.create_client(VerifyPlace, VERIFY, callback_group=self.group)
        self.pick = FieldPick(SimpleNamespace(node=action_node, arm=arm, cell=self, guarded=True))

    def emergency(self, msg):
        self.arm.emergency(msg)
        if msg.data:
            self.camera.stop()
            with self.lock:
                self.pending = self.ticket = None

    def healthy(self):
        return not self.arm.estop and not self.arm.interrupted and self.permit() is True

    def record(self, phase, response, trace):
        if self.diagnostic:
            try:
                self.diagnostic(phase, response, trace)
            except Exception as exc:
                self.node.get_logger().error('Diagnostic unavailable: '+str(exc))

    def inspect(self, req, response):
        started = monotonic()
        deadline = started+timeout('inspect_service')
        response.part_type, response.verdict, response.fail_code = 'UNKNOWN', 'NONE', 'COM_TIMEOUT'
        if not self.bus.acquire(False):
            return response
        trace = {}
        try:
            with self.lock:
                if self.active:
                    return response
                self.pending = None
            if (not req.trigger or (self.wait_for_inspect and not self.wait_for_inspect(deadline))
                    or not self.healthy()):
                return response
            order = self.run_id() if self.run_id else None
            image, pose, frame = self.read(self.camera, self.survey, deadline)
            trace.update(_run_id=order, _frame=frame, stamp_ns=frame.stamp_ns, pick_top_z_m=self.survey['pick_top_z_m'])
            answer = inspect_field(image, pose, self.survey['workspace_offsets_m']['conveyor_pick_zone'],
                                   self.detector, self.survey['od_uncertainty_mm'], trace)
            with self.lock:
                self.camera.check(frame)
                if (not self.healthy() or monotonic() >= deadline
                        or self.run_id and (not order or self.run_id() != order)):
                    return response
                if answer.fail_code == 'NONE' and answer.verdict in ('OK', 'NG'):
                    self.pending = (answer, (image, pose), deadline, order)
                for key, value in asdict(answer).items():
                    setattr(response, key, value)
        except CalibrationError as exc:
            trace.setdefault('_frame', getattr(exc, 'frame', None))
            response.fail_code, trace['reason'] = 'CAL_MARKER_MISS', str(exc)
        except Exception as exc:
            trace['reason'] = str(exc)
            self.arm.interrupt()
        finally:
            self.bus.release()
            response.step_ms = round(1000*(monotonic()-started))
            self.record('inspect', response, trace)
        return response

    def dispatch(self, goal, feedback, deadline):
        with self.lock:
            pending, self.pending = self.pending, None
            self.active = True
        try:
            if not pending or monotonic() >= pending[2]:
                raise TimeoutError('Missing or expired inspection')
            answer, before, _, order = pending
            if self.run_id and self.run_id() != order:
                raise ValueError("Order changed after inspection")
            # The master demotes an otherwise good, wrong-order size to NG.
            # It must never turn an inspected reject into a good part.
            reject = goal.target_slot == 'NG_ZONE' and goal.verdict == 'NG'
            if (answer.part_type != goal.part_type or not (answer.verdict == goal.verdict or reject)
                    or dist(_xyz(answer), _xyz(goal)) > 1e-6):
                raise ValueError('Goal does not match the current inspection')
            route = self.routes[goal.part_type, goal.target_slot, goal.pocket_idx]
            check_pick_budget(route, _xyz(goal), self.survey['belt_check']['uncertainty_mm'])

            def request(g, end):
                # Called only after the measured clear pose, never on release alone.
                query = VerifyPlace.Request(target_slot=g.target_slot, pocket_idx=g.pocket_idx)
                with self.lock:
                    self.ticket = (g, before, end, time_ns(), order)
                future = self.client.call_async(query)
                try:
                    return wait(future, end)
                finally:
                    if not future.done():
                        self.client.remove_pending_request(future)

            def permitted():
                # Check the commissioned radial bound before each tray motion,
                # including the release hold. Image uncertainty is independent.
                if not reject:
                    try:
                        check_xy_error_mm(self.survey['print_fit']['xy_error_mm'])
                    except (KeyError, TypeError, ValueError) as exc:
                        raise PickFailure('CAL_MARKER_MISS', 'Invalid tray XY calibration') from exc
                return self.healthy() and (self.run_id is None or self.run_id() == order)

            with self.authorize(goal, order, deadline) if self.authorize else nullcontext():
                return run_route(self.arm, route, goal, feedback, request, permitted, deadline)
        finally:
            with self.lock:
                self.active, self.ticket = False, None

    def verify(self, req, response):
        started = monotonic()
        response.fail_code = 'JIG_GRASP_FAIL'
        trace = dict(target_slot=req.target_slot, pocket_idx=req.pocket_idx)
        with self.lock:
            if not self.ticket:
                return response
            goal, before, deadline, clear_ns, order = self.ticket
            if (req.target_slot, req.pocket_idx) != (goal.target_slot, goal.pocket_idx):
                return response
            self.ticket = None
        try:
            trace['_run_id'] = order
            if not self.healthy() or self.run_id and self.run_id() != order:
                return response
            with self.bus:
                image, pose, frame = self.read(self.camera, self.survey, deadline)
                if frame.stamp_ns <= clear_ns:
                    raise TimeoutError('Exposure before clearance')
                trace.update(_frame=frame, clear_ns=clear_ns, stamp_ns=frame.stamp_ns)
                center = self.survey['pockets_m'][goal.target_slot][goal.pocket_idx]
                height = (self.survey['pick_top_z_m'][goal.part_type]
                          -self.survey['vision']['conveyor_surface_z_m'])
                fit = self.survey['print_fit']
                spec = '608ZZ' if goal.part_type == 'DUMMY_608' else goal.part_type
                result = measure_place(before, (image, pose), center, goal.part_type, height,
                                       self.survey['place_uncertainty_m'],
                                       bore_mm=fit['bore_mm'][f'{goal.target_slot}/{goal.pocket_idx}'],
                                       max_od_mm=fit['max_od_mm'][spec])
                self.camera.check(frame)
                if (self.healthy() and monotonic() < deadline
                        and (self.run_id is None or self.run_id() == order)):
                    response.placed = result.placed
                    response.place_err_mm = result.place_err_mm
                    response.fail_code = result.fail_code
        except CalibrationError as exc:
            trace.setdefault('_frame', getattr(exc, 'frame', None))
            response.fail_code, trace['reason'] = 'CAL_MARKER_MISS', str(exc)
        except Exception as exc:
            trace['reason'] = str(exc)
            self.arm.interrupt()
        finally:
            response.step_ms = round(1000*(monotonic()-started))
            self.record('verify', response, trace)
        return response
