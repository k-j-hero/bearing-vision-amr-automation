"""Loopback-only B interface probes. No hardware, Nav2, physics or slot state."""
from contextlib import ExitStack, suppress
from math import hypot, isclose, isfinite
import os
from threading import Event, Thread
from time import monotonic, sleep
from uuid import uuid4

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from bearing_interfaces.action import HandoverTray
from bearing_logistics.action import PrecisionDock
from bearing_workcell.hardware import handoff_check
from bearing_workcell.settings import BENCH, CFG, OFFSETS, local_only, timeout


STAGES = ('APPROACH', 'MARKER_ALIGN', 'GUIDE_ENGAGE', 'SETTLE_CHECK')
PHASES = ('APPROACH_TRAY', 'GRASP_TRAY', 'TRANSFER', 'RELEASE_TRAY')
POLL = .01


def check_targets(command, slot):
    """Screen both endpoints with a conservative full load. No suction/IK claim."""
    origin = OFFSETS[slot.lower()+'_origin']
    deck = OFFSETS['tb3_dock_deck']
    if not (isclose(origin[2], 0.) and
            isclose(OFFSETS['table_height_abs'] + deck[2], OFFSETS['amr_deck_height_abs'])):
        raise ValueError('Inconsistent handover heights')
    mass = BENCH['handoff']['dry_mass_kg']
    if command == 'LOAD_TO_AMR':
        mass += CFG['system']['tray_capacity'] * max(b[3] for b in BENCH['bearings'].values())
    for point in (origin, deck):
        if len(point) != 3 or not all(map(isfinite, point)):
            raise ValueError('Invalid handover coordinates')
        handoff_check(point, mass)


class BatchActions:
    """Use sequentially in a fresh sim/dev_test process with the B overlay."""

    def __init__(self, stopped=lambda: False):
        local_only()
        if (CFG['system']['mode'] != 'sim' or CFG['system']['exp_tag'] != 'dev_test'
                or os.getenv('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp'
                or os.getenv('CYCLONEDDS_URI') or rclpy.ok()):
            raise RuntimeError('Requires a fresh localhost CycloneDDS sim/dev_test process')
        self.stopped = stopped
        self.halt = Event()
        self.drain = []
        self.namespace = '/part_a_batch_' + uuid4().hex
        self.resources = ExitStack()
        try:
            rclpy.init(args=[])
            self.resources.callback(rclpy.try_shutdown)
            node = rclpy.create_node('probe', namespace=self.namespace, use_global_arguments=False)
            self.resources.callback(node.destroy_node)
            group = ReentrantCallbackGroup()
            for kind, endpoint in ((PrecisionDock, 'amr/precision_dock'), (HandoverTray, 'cell/handover_tray')):
                server = ActionServer(node, kind, endpoint, self._execute, callback_group=group,
                                      cancel_callback=lambda _: CancelResponse.ACCEPT)
                self.resources.callback(server.destroy)
            self.tb3 = ActionClient(node, PrecisionDock, 'amr/precision_dock')
            self.resources.callback(self.tb3.destroy)
            self.dobot = ActionClient(node, HandoverTray, 'cell/handover_tray')
            self.resources.callback(self.dobot.destroy)
            executor = MultiThreadedExecutor(num_threads=3)
            executor.add_node(node)
            self.worker = Thread(target=executor.spin, daemon=True)
            self.worker.start()
            self.resources.callback(self.worker.join, timeout('operator_cmd_service'))
            self.resources.callback(executor.shutdown, timeout('operator_cmd_service'))
        except BaseException:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        self.halt.set()
        # Let a canceled goal's terminal response reach its client before teardown.
        end = monotonic() + timeout('operator_cmd_service')
        while any(not f.done() for f in self.drain) and monotonic() < end:
            sleep(POLL)
        self.resources.close()

    def _check(self, deadline, handle=None):
        # Only the calling thread reads the external stop signal (it may be IPC).
        if self.halt.is_set() or (self.stopped() if handle is None else handle.is_cancel_requested):
            raise InterruptedError('Batch simulation stopped')
        if not self.worker.is_alive() or monotonic() >= deadline:
            raise TimeoutError('COM_TIMEOUT: batch action')

    @staticmethod
    def _correct(error):
        # Synthetic marker fixture: halve the residual at each correction.
        return tuple(value / 2 for value in error)

    def _align(self, handle, result):
        goal = handle.request
        error = (2*goal.pos_tol_mm, goal.pos_tol_mm, -2*goal.yaw_tol_deg)

        def emit(stage):
            self._check(self.deadline, handle)
            handle.publish_feedback(PrecisionDock.Feedback(
                stage=stage, dx_mm=error[0], dy_mm=error[1], dyaw_deg=error[2]))

        emit(STAGES[0])
        emit(STAGES[1])
        for attempt in range(goal.max_retries + 1):
            result.retries_used = attempt
            result.dock_pos_err_mm = hypot(*error[:2])
            result.dock_yaw_err_deg = abs(error[2])
            if result.dock_pos_err_mm <= goal.pos_tol_mm and result.dock_yaw_err_deg <= goal.yaw_tol_deg:
                break
            if attempt == goal.max_retries:
                return 'DOCK_TOL_EXCEED'
            self._check(self.deadline, handle)
            error = self._correct(error)
        emit(STAGES[2])
        emit(STAGES[3])
        until = monotonic() + goal.settle_ms / 1000
        while monotonic() < until:
            self._check(self.deadline, handle)
            sleep(min(POLL, max(0., until-monotonic())))
        return 'NONE'

    def _execute(self, handle):
        start = monotonic()
        goal = handle.request
        docking = isinstance(goal, PrecisionDock.Goal)
        result = (PrecisionDock if docking else HandoverTray).Result()
        try:
            self._check(self.deadline, handle)
            if docking:
                result.fail_code = self._align(handle, result)
            else:
                try:
                    check_targets(goal.command, goal.target_slot)
                except ValueError:
                    result.fail_code = 'JIG_GRASP_FAIL'
                else:
                    for index, phase in enumerate(PHASES, 1):
                        self._check(self.deadline, handle)
                        handle.publish_feedback(HandoverTray.Feedback(
                            phase=phase, progress_ratio=index/len(PHASES)))
                        sleep(POLL)  # One cancellation window, not a motion duration.
                    result.fail_code = 'NONE'
            self._check(self.deadline, handle)
        except (InterruptedError, TimeoutError):
            result.fail_code = 'COM_TIMEOUT'
        result.step_ms = int((monotonic()-start)*1000)
        result.success = result.fail_code == 'NONE'
        if handle.is_cancel_requested:
            handle.canceled()
        elif result.success:
            handle.succeed()
        else:
            handle.abort()
        return result

    def _call(self, client, goal, limit, field, steps):
        self.deadline = monotonic() + timeout(limit)
        handle = None
        feedback = []

        def wait_for(ready):
            while not ready():
                self._check(self.deadline)
                sleep(POLL)
            self._check(self.deadline)

        try:
            wait_for(client.server_is_ready)
            pending = client.send_goal_async(goal, feedback_callback=lambda msg:
                                             feedback.append(getattr(msg.feedback, field)))
            wait_for(pending.done)
            handle = pending.result()
            if not handle.accepted:
                raise RuntimeError('COM_TIMEOUT: rejected simulation goal')
            pending = handle.get_result_async()
            wait_for(pending.done)
            reply = pending.result()
            result = reply.result
            expected = GoalStatus.STATUS_SUCCEEDED if result.success else GoalStatus.STATUS_ABORTED
            if reply.status != expected or result.fail_code == 'COM_TIMEOUT':
                raise TimeoutError('COM_TIMEOUT: no completed simulation result')
            if result.success:
                wait_for(lambda: len(feedback) >= len(steps))
                if tuple(feedback) != steps:
                    raise RuntimeError('COM_TIMEOUT: invalid feedback sequence')
            values = {k: getattr(result, k) for k in result.get_fields_and_field_types()}
            return dict(values, feedback=list(feedback), goal_uuid=bytes(handle.goal_id.uuid).hex())
        except BaseException:
            self.halt.set()
            if handle and handle.accepted:
                with suppress(Exception):
                    self.drain.append(pending)
                    self.drain.append(handle.cancel_goal_async())
            raise

    def dock(self, station):
        if station not in ('HANDOVER_LOAD', 'HANDOVER_RETURN'):
            raise ValueError('Invalid station')
        d = CFG['docking']
        goal = PrecisionDock.Goal(station_id=station, max_retries=d['dock_max_retries'],
                                  pos_tol_mm=d['dock_pos_tol_mm'], yaw_tol_deg=d['dock_yaw_tol_deg'],
                                  settle_ms=d['settle_ms'])
        return self._call(self.tb3, goal, 'docking_action', 'stage', STAGES)

    def transfer(self, command, slot):
        if command not in ('LOAD_TO_AMR', 'RETURN_TO_SLOT') or slot not in ('SLOT_A', 'SLOT_B'):
            raise ValueError('Invalid handover goal')
        goal = HandoverTray.Goal(command=command, target_slot=slot)
        return self._call(self.dobot, goal, 'handover_action', 'phase', PHASES)
