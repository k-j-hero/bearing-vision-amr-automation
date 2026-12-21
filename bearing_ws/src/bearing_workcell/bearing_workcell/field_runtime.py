"""Composition point for the site interlock. Deliberately no always-true motor CLI."""
from contextlib import ExitStack, contextmanager
from datetime import datetime
import json
from math import dist, isfinite
from pathlib import Path
from threading import Lock
from time import monotonic, time, sleep

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from .field_arm import FieldArm, load_axes
from .field_camera import D435i
from .field_belt import check_belt
from .field_host import FILES, config_digest
from .field_permit import PermitLine
from .field_twin import joint_stream
from .field_review import FieldLog
from .field_server import FieldCell, STOP
from .field_vision import Detector, digest, validate_evaluation
from .settings import BENCH, CFG, OFFSETS, SHARE, timeout
from .tray_policy import HOLD_MS, MAX_XY_ERROR_MM, check_xy_error_mm
from .tray_profile import SUCTION_V2, V2_SHA256, V2_STL, profile_for

STATE = '/cell/state'
READY = '/workcell/field_ready'
POLL = BENCH['poll_ms']/1000


class MasterState:
    """A heartbeat can revoke permission. It cannot clear an emergency latch."""
    def __init__(self):
        self._lock = Lock()
        self.run_id = None
        self.timestamp = self.expires = 0.
        self.state = None
        self.active = None
        self.snapshot = {}

    def receive(self, msg):
        with self._lock:
            self.expires = 0.
            try:
                row = json.loads(msg.data)
                dt = datetime.fromisoformat(row['timestamp'])
                stamp = dt.timestamp()
                age = time()-stamp
                limit = timeout('workcell_verify_place')
                if (dt.tzinfo is None or not -.05 <= age < limit or stamp < self.timestamp
                        or row['estop_latched'] is not False or row['exp_tag'] != 'dev_test'
                        or type(row['running']) is not bool or type(row['paused']) is not bool
                        or row['cell_state'] not in ('IDLE', 'WAIT_AVAILABLE_SLOT', 'INSPECT',
                                                      'PICK', 'PLACE_NG', 'PLACE_OK', 'TRAY_FULL_EVENT')
                        or row['mode'] != 'real' or not isinstance(row['run_id'], str)
                        or not row['run_id'].strip()):
                    return
                self.run_id, self.state = row['run_id'], row['cell_state']
                self.snapshot = row
                self.timestamp, self.expires = stamp, monotonic()+limit-max(0., age)
            except (ValueError, TypeError, KeyError, OSError, OverflowError, RecursionError):
                return

    def _idle(self):
        row = self.snapshot
        if (self.state != 'IDLE' or row['running'] or row['paused']
                or row.get('batch_active') is not False
                or 'corridor_locked_by' not in row or row['corridor_locked_by'] is not None):
            return False
        slots = row.get('slots')
        if not isinstance(slots, dict) or set(slots) != {'SLOT_A', 'SLOT_B'}:
            return False
        # B requires manual reconciliation for interrupted Dobot transfers.
        # An ON_AMR slot can instead be recovered via START, then RESUME_RETURN.
        interrupted = []
        for name, slot in slots.items():
            if not isinstance(slot, dict) or slot.get('fsm') not in (
                    'READY_EMPTY', 'LOADING', 'FULL_WAIT', 'ON_AMR'):
                return False
            count, capacity = slot.get('count'), slot.get('capacity')
            if (type(count) is not int or type(capacity) is not int
                    or capacity != CFG['system']['tray_capacity']):
                return False
            if slot['fsm'] == 'READY_EMPTY':
                if count != 0:
                    return False
            elif slot['fsm'] == 'LOADING':
                if not 0 <= count < capacity:
                    return False
            elif count != capacity:
                return False
            if slot['fsm'] == 'ON_AMR':
                interrupted.append(dict(slot=name, fsm='ON_AMR'))
        return len(interrupted) <= 1 and row.get('interrupted_slots') == interrupted

    def fresh(self, *, idle=False):
        with self._lock:
            return monotonic() < self.expires and (not idle or self._idle())

    def live(self):
        with self._lock:
            if (monotonic() >= self.expires or not self.snapshot['running']
                    or self.snapshot['paused']):
                return False
            if not self.active:
                return self.state == 'INSPECT'
            order, slot, pocket = self.active
            if order != self.run_id:
                return False
            if slot == 'NG_ZONE':
                return pocket == -1 and self.state in ('PICK', 'PLACE_NG')
            slots = self.snapshot.get('slots')
            target = slots.get(slot) if isinstance(slots, dict) else None
            return (slot in ('SLOT_A', 'SLOT_B') and self.state in ('PICK', 'PLACE_OK')
                    and self.snapshot.get('corridor_locked_by') == 'SO101'
                    and isinstance(target, dict) and target.get('fsm') == 'LOADING'
                    and type(target.get('count')) is int and 0 <= pocket == target['count']
                    and target.get('capacity') == CFG['system']['tray_capacity'] > pocket)

    def wait_for_inspect(self, deadline):
        # Independent DDS writers may deliver the service just before the INSPECT state.
        end = min(deadline, monotonic()+timeout('workcell_verify_place'))
        while not self.live():
            if not self.fresh() or self.state != 'IDLE' or monotonic() >= end:
                return False
            sleep(POLL)
        return True

    @contextmanager
    def authorize(self, goal, order, deadline):
        # B publishes PICK before acquiring the corridor. Await the first locked
        # snapshot, then revoke authorization on any subsequent mismatch.
        with self._lock:
            if not order or self.active is not None:
                raise RuntimeError('No order or another route owns the arm')
            self.active = order, goal.target_slot, goal.pocket_idx
        try:
            end = min(deadline, monotonic()+timeout('workcell_verify_place'))
            while not self.live():
                if monotonic() >= end or order != self.run_id or self.state in ('ERROR', 'RECOVERING'):
                    raise TimeoutError('No fresh matching master permission')
                sleep(BENCH['poll_ms']/1000)
            yield
        finally:
            with self._lock:
                self.active = None


def check_print(report, survey):
    """Require reviewed measured input for a real tray. No generated joint execution."""
    policy = report.get('tray_control')
    expected = dict(hold_ms=HOLD_MS, max_xy_error_mm=MAX_XY_ERROR_MM, residual_accepted=True)
    if (policy != expected or type(policy['hold_ms']) is not int
            or policy['residual_accepted'] is not True):
        raise ValueError('Recheck the measured tray with the active release policy')
    result = report['corrected']
    profile = profile_for(survey)
    if profile != profile_for(report) or profile != profile_for(result['inputs']):
        raise ValueError('Tray profiles disagree across calibration and print checks')
    required = {'bore', 'jaw_neighbour', 'jaw_handle', 'withdraw_opening'}
    if profile.name == SUCTION_V2:
        if report.get('export_sha256', {}).get(V2_STL) != V2_SHA256:
            raise ValueError('Expected the reviewed v2 tray mesh')
        required.update(('jaw_wall', 'part_wall', 'part_handle', 'jaw_slot', 'jaw_bottom'))
    od = result['max_od_mm']
    if (report.get('source') != 'measured' or report.get('od_source') != 'lot_max'
            or result['rejected'] or result['tick_sampling'] or set(od) != set(BENCH['bearings'])
            or result['evaluated'] != 36 or len(result['cases']) != 36):
        raise ValueError('Expected 36 clear routes with measured pocket and lot data')
    checks = {(r['pocket'], r['spec']): r for r in result['cases']}
    pockets = result['inputs']['pockets']
    for name, (_, nominal, _, _) in BENCH['bearings'].items():
        if not nominal*1000-1e-9 <= od[name] <= (nominal+BENCH['inspection']['diameter_tolerance_m'])*1000:
            raise ValueError('Lot OD outside the verified profile')
    xy_error_mm = check_xy_error_mm(result['inputs'].get('xy_error_mm'))
    for axis in ('z_error_mm', 'handle_error_mm'):
        v = result['inputs'][axis]
        if type(v) not in (float, int) or not isfinite(v) or v <= 0:
            raise ValueError('Supply measured positive error bounds')
    for slot in ('SLOT_A', 'SLOT_B'):
        for index in range(CFG['system']['tray_capacity']):
            label = f'{slot}/{index}'
            row = pockets[label]
            site = [row[k] for k in ('x_mm', 'y_mm', 'seat_z_mm')]
            anchor = [1000*x for x in survey['pockets_m'][slot][index]]
            if (type(row.get('rim_z_mm')) not in (int, float) or not isfinite(row['rim_z_mm'])
                    or not 0 < row['seat_z_mm'] < row['rim_z_mm']):
                raise ValueError('Check measured tray rim at '+label)
            if not dist(site, anchor) < 1e-5:
                raise ValueError('Tray and camera surveys disagree')
            for part in od:
                check = checks[label, part]
                limits = check['margins_mm']
                if profile.name == SUCTION_V2:
                    angle = check.get('open_rad')
                    if (type(angle) not in (int, float) or not 0 < angle <= profile.open_limit_rad):
                        raise ValueError('Unverified v2 gripper opening at '+label)
                if (check['risks'] or check['target_mm'] != site
                        or not required <= limits.keys()
                        or not all(type(v) in (int, float) and isfinite(v) and v > 0 for v in limits.values())
                        or not row['bore_mm'] > od[part]+2*xy_error_mm):
                    raise ValueError('Unverified fit at '+label)
    return dict(tray_profile=profile.name, handle_error_mm=result['inputs']['handle_error_mm'],
                xy_error_mm=xy_error_mm, max_od_mm=od, drop_mm=result['drop_mm'],
                z_error_mm=result['inputs']['z_error_mm'],
                rim_z_mm={key: p['rim_z_mm'] for key, p in pockets.items()},
                bore_mm={key: p['bore_mm'] for key, p in pockets.items()})


def read_approval(path, approved_sha256):
    """Validate local reviewed inputs. A calibration candidate alone is insufficient."""
    from hashlib import sha256
    raw = Path(path).read_bytes()
    if sha256(raw).hexdigest() != approved_sha256:
        raise ValueError('Deployment manifest changed')
    doc = json.loads(raw)
    if (doc.get('status') != 'commissioned' or not isinstance(doc.get('reviewer'), str)
            or not doc['reviewer'].strip()):
        raise ValueError('Commissioning record missing')
    if (doc['config_sha256'] != config_digest(CFG)
            or doc['bench_sha256'] != digest(SHARE/'config/bench.yaml')):
        raise ValueError('Configuration no longer matches approval')
    PermitLine(**doc['permit'])
    return doc


def load_manifest(path, approved_sha256):
    from .field_routes import route_map, validate_routes
    doc = read_approval(path, approved_sha256)
    files = {}
    for key in FILES:
        entry = doc[key]
        filename = Path(path).parent/entry['path']
        if digest(filename) != entry['sha256']:
            raise ValueError('Changed input: '+key)
        files[key] = filename
    survey = json.loads(files['survey'].read_text())
    metrics = json.loads(files['evaluation'].read_text())
    validate_evaluation(metrics, doc['weights']['sha256'], survey)
    if (survey.get('status') not in ('candidate_only', 'commissioned')
            or survey['vision']['conveyor_surface_z_m'] != CFG['vision']['conveyor_surface_z_m']
            or survey['vision']['bearing_height_m'] != CFG['vision']['bearing_height_m']):
        raise ValueError('Field survey and vision settings disagree')
    survey.update(od_uncertainty_mm=metrics['od_uncertainty_mm'],
                  place_uncertainty_m=doc['place_uncertainty_m'])
    if not all(type(v) in (int, float) and isfinite(v) and v > 0 for v in (survey['place_uncertainty_m'], survey['od_uncertainty_mm'])):
        raise ValueError('Expected measured error bounds')
    if (not survey['serial'].strip()
            or set(survey['workspace_offsets_m']) != {'camera_d435i', 'so101_base', 'slot_a_origin',
                                                      'slot_b_origin', 'conveyor_pick_zone'}
            or any(OFFSETS[k] != v for k, v in survey['workspace_offsets_m'].items())):
        raise ValueError('Team offsets and surveyed installation do not match')
    survey['print_fit'] = check_print(json.loads(files['tray'].read_text()), survey)
    survey['belt_check'] = check_belt(json.loads(files['belt'].read_text()), survey)
    route_data = json.loads(files['routes'].read_text())
    if any(route_data[k+'_sha256'] != doc[k]['sha256'] for k in ('axes', 'survey', 'tray', 'belt')):
        raise ValueError('Route is not bound to this installation')
    routes = route_map(route_data['routes'])
    axes = load_axes(files['axes'])
    validate_routes(survey, routes, axes)
    for key, filename in files.items():
        if digest(filename) != doc[key]['sha256']:
            raise ValueError('Changed during review: '+key)
    return survey, routes, axes, files['weights'], metrics['sha256']


def owner_ids(node):
    ids = []
    for topic in (STATE, STOP):
        pubs = node.get_publishers_info_by_topic(topic)
        if (len(pubs) != 1 or pubs[0].node_name != 'bearing_orchestrator'
                or pubs[0].node_namespace != '/'):
            return None
        ids.append(bytes(pubs[0].endpoint_gid))
    return tuple(ids)


@contextmanager
def bind(vision, action, manifest, approved_sha256, site_permit, *, executor=None):
    """Wait for explicit clearance from a single stationary master before opening the arm."""
    if CFG['system']['mode'] != 'real' or CFG['system']['exp_tag'] != 'dev_test':
        raise ValueError('Field commissioning requires real/dev_test')
    if executor is None or not callable(site_permit) or site_permit() is not True:
        raise RuntimeError('Executor or site interlock unavailable')
    survey, routes, axes, weights, checksum = load_manifest(manifest, approved_sha256)
    detector = Detector(weights, checksum)
    master = MasterState()
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    group = MutuallyExclusiveCallbackGroup()
    stop_msg = None
    arm = camera = None
    armed = False
    owner = None

    def trip():
        if arm is not None:
            arm.interrupt()
        if camera is not None:
            camera.stop()

    def emergency(msg):
        nonlocal stop_msg
        stop_msg = msg
        if msg.data is not False:
            trip()

    def receive(msg):
        master.receive(msg)
        if armed and not master.fresh():
            trip()

    def healthy():
        return (stop_msg is not None and stop_msg.data is False and master.fresh()
                and site_permit() is True and camera.streaming() and not arm.interrupted)

    def permit():
        return armed and healthy() and master.live()

    def await_idle():
        end = monotonic()+timeout('inspect_service')
        while monotonic() < end:
            if site_permit() is not True or owner_ids(vision) != owner:
                raise RuntimeError('Master changed or site permit lost')
            executor.spin_once(timeout_sec=POLL)
            if stop_msg is not None and stop_msg.data is False and master.fresh(idle=True):
                return
        raise TimeoutError('Missing explicit E-stop clearance and fresh idle master state')

    with ExitStack() as stack:
        end = monotonic()+timeout('inspect_service')
        while not (owner := owner_ids(vision)):
            if monotonic() >= end or site_permit() is not True:
                raise RuntimeError('Expected one team master for state and emergency stop')
            executor.spin_once(timeout_sec=POLL)
        if vision.count_publishers(READY):
            raise RuntimeError('A field session already owns the cell')
        for kind, name, callback in ((Bool, STOP, emergency), (String, STATE, receive)):
            sub = vision.create_subscription(kind, name, callback, qos, callback_group=group)
            stack.callback(vision.destroy_subscription, sub)
        await_idle()
        camera = stack.enter_context(D435i.from_team_config(serial=survey['serial']))
        # Verify actual camera identity, marker and ROI and warm the detector before START.
        from .field_server import exposure
        from .field_vision import crop
        image, pose, frame = exposure(camera, survey, monotonic()+timeout('camera_frame'))
        detector(crop(image, pose, OFFSETS['conveyor_pick_zone']))
        await_idle()
        arm = FieldArm(axes, mode='real', permit=permit)
        stack.callback(arm.close)
        arm.emergency(stop_msg)
        clear = next(iter(routes.values())).clear_rad
        arm.read_ready(clear)
        if not healthy() or not master.fresh(idle=True) or owner_ids(vision) != owner:
            raise RuntimeError('Commissioning inputs lost before startup')
        log = FieldLog(lambda: master.run_id, vision.get_logger().error)
        stack.callback(log.close)
        ready = vision.create_publisher(String, READY, 1)
        stack.callback(vision.destroy_publisher, ready)
        signature = config_digest(CFG)
        parts = sorted({key[0] for key in routes})

        def announce(ok):
            ready.publish(String(data=json.dumps(dict(
                ready=ok, timestamp=time(), config_sha256=signature, parts=parts))))

        def monitor():
            if not healthy() or owner_ids(vision) != owner or vision.count_publishers(READY) != 1:
                trip()
            announce(not arm.interrupted)

        timer = vision.create_timer(POLL, monitor, callback_group=group)
        stack.callback(vision.destroy_timer, timer)
        cell = FieldCell(vision, action, camera, survey, detector, arm, routes, permit,
                         diagnostic=log, run_id=lambda: master.run_id, authorize=master.authorize,
                         external_stop=True, wait_for_inspect=master.wait_for_inspect)

        def idle_sample():
            # Share the action admission lock. Never issue serial I/O from the viewer.
            if not armed or not master.fresh(idle=True) or not cell.pick.busy.acquire(False):
                return
            try:
                if healthy() and master.fresh(idle=True):
                    arm.read_ready(clear)
            except Exception as exc:
                trip()
                vision.get_logger().error('Idle position check failed: '+str(exc))
            finally:
                cell.pick.busy.release()

        stack.enter_context(joint_stream(vision, arm, idle_read=idle_sample))
        try:
            if not master.fresh(idle=True) or not healthy():
                raise RuntimeError('Master must be idle until the field cell is ready')
            armed = True
            vision.get_logger().info('FIELD READY: awaiting a separate order and START')
            yield cell
        finally:
            armed = False
            trip()
            announce(False)
            cell.pick.server.destroy()
