"""USB Jetson vision, PickPlace and IK with the isolated Gazebo automatic line.

Launch the belt bench, the USB relay and the Jetson inspection service first.
The master runs in a USB-only child. The parent alone can reach Gazebo. No
serial devices or physical motion topics are opened by this test.
"""
import argparse
from collections import defaultdict
from contextlib import ExitStack, contextmanager
from datetime import datetime
import multiprocessing as mp
import os
from pathlib import Path
import re
import runpy
import shlex
import subprocess
from tempfile import TemporaryDirectory
from threading import Thread
from time import monotonic, sleep
from uuid import UUID

from ament_index_python.packages import get_package_prefix
from bearing_interfaces.action import PickPlace
from bearing_interfaces.srv import InspectPart, SetWorkOrder
from bearing_logistics.srv import OperatorCmd
from gazebo_msgs.srv import DeleteEntity, GetModelList, SpawnEntity
from nav2_msgs.action import NavigateToPose
import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
import yaml

from bearing_workcell.evidence import dump
from bearing_workcell.hil import spinning, usb_environment
from bearing_workcell.hil_action import JetsonActions, SERVER
from bearing_workcell.hil_plan import JetsonPlanner
from bearing_workcell.pick_action import ENDPOINT, PICK_PHASES
from bearing_workcell.route_action import RouteTrial, destination, PIECE
from bearing_workcell.settings import CFG, NET, local_only, sim_entry_window, timeout
from audit_auto_orders import require, require_order_boundary, audit, check_images
from audit_mixed_hil import check_retention
from team_test_operator import (check_master_publishers, close_controller, operator_target, profile,
                                require_local_controller)
from verify_auto_line import call, local_source
import verify_team_hil as fixture


class BeltPlanner(JetsonPlanner):
    """Start the planner and the action endpoint with the same simulation overlay."""

    def __init__(self, control, overlay):
        super().__init__(control)
        require(re.fullmatch(r'logs/dev/[a-zA-Z0-9_-]+', overlay), 'Expected a Jetson dev build')
        self.overlay = overlay

    def remote_python(self, *args):
        # Retain the planner's SSH socket, peer and authentication restrictions.
        command = super().remote_python(*args)
        setup = (
            'cd ~/part-a-20261212 && source jetson.bash >&2 && '
            f'source {self.overlay}/bearing_ws/install/local_setup.bash >&2 && '
            'export BEARING_SIM_RANDOM_ENTRY=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 && '
            'exec ' + shlex.join(['python', *args]))
        return command[:-1] + [shlex.join(['bash', '-c', setup])]


def graph(node, started):
    names = {'/cell/inspect': 'jetson_sim_vision', '/mes/set_work_order': 'bearing_orchestrator',
             '/cell/operator_cmd': 'bearing_orchestrator', ENDPOINT+'/_action/send_goal': SERVER,
             '/cell/handover_tray/_action/send_goal': 'dobot_handover',
             '/amr/precision_dock/_action/send_goal': 'tb3_precision_dock',
             '/navigate_to_pose/_action/send_goal': node.get_name()}
    found = defaultdict(list)
    for name, ns in node.get_node_names_and_namespaces():
        for key, _ in node.get_service_names_and_types_by_node(name, ns):
            if key in names:
                found[key].append((name, ns))
    for key, name in names.items():
        expected = [(name, '/')] if started or name in (SERVER, 'jetson_sim_vision') else []
        require(found[key] == expected, f'{key} owners {found[key]}')
    check_master_publishers(node, started)
    require(not node.count_subscribers('/part_a_mock/unused_velocity'), 'Unexpected drive')


def controller(conn, folder):
    """Run B's installed master, with its mock transport endpoints and test navigation."""
    os.environ.update(usb_environment('pc', discover_local=True))
    path = profile(folder)
    cfg = yaml.safe_load(path.read_text())
    cfg['system']['mode'] = 'mock'
    path.write_text(yaml.safe_dump(cfg))
    nav = []
    phases = defaultdict(list)

    def navigate(handle):
        pos = handle.request.pose.pose.position
        nav.append([pos.x, pos.y])
        handle.succeed()
        return NavigateToPose.Result()

    def feedback(msg):
        phases[bytes(msg.goal_id.uuid).hex()].append(msg.feedback.phase)

    def logistics(name, cls):
        lib = Path(get_package_prefix('bearing_logistics'))/'lib/bearing_logistics'
        return runpy.run_path(str(lib/name))[cls]()

    with ExitStack() as stack:
        rclpy.init(args=['--ros-args', '-p', 'config_path:='+str(path),
                         '-p', 'bearing_orchestrator:mode:=sim', '-p', 'auto_start:=false',
                         '-r', '/cmd_vel_dock:=/part_a_mock/unused_velocity'])
        stack.callback(rclpy.try_shutdown)
        pool = MultiThreadedExecutor(num_threads=9)

        def add(node):
            stack.callback(node.destroy_node)
            pool.add_node(node)
            return node

        obs = add(rclpy.create_node('usb_sim_trial_observer'))
        obs.create_subscription(PickPlace.Impl.FeedbackMessage, ENDPOINT+'/_action/feedback', feedback, 10)
        orders = obs.create_client(SetWorkOrder, '/mes/set_work_order')
        ops = obs.create_client(OperatorCmd, '/cell/operator_cmd')
        get = obs.create_client(PickPlace.Impl.GetResultService, ENDPOINT+'/_action/get_result')
        empty = obs.create_client(InspectPart, '/cell/inspect')
        for client in (get, empty):
            require(client.wait_for_service(timeout_sec=timeout('inspect_service')), 'Missing board')
        sleep(.4)
        graph(obs, False)
        dock = add(logistics('precision_dock_node.py', 'PrecisionDockNode'))
        dobot = add(logistics('dobot_handover_node.py', 'DobotHandoverNode'))
        require(dock._mode == dobot._ctrl.mode == 'mock', 'Unsafe transport profile')
        navserver = ActionServer(obs, NavigateToPose, '/navigate_to_pose', navigate,
                                 callback_group=ReentrantCallbackGroup())
        stack.callback(navserver.destroy)
        master = logistics('orchestrator_node.py', 'OrchestratorNode')
        pool.add_node(master)
        spinner = Thread(target=pool.spin, daemon=True)
        spinner.start()
        stack.callback(close_controller, master, pool, spinner)
        require_local_controller(master)
        try:
            sleep(.5)
            graph(obs, True)
            resp = call(empty, InspectPart.Request(trigger=True), 'inspect_service')
            require((resp.part_type, resp.verdict, resp.fail_code) == ('UNKNOWN', 'NONE', 'NONE'),
                    'Occupied belt or invalid empty inspection')
            conn.send('ready')
            while conn.poll(timeout('pick_place_action') + timeout('conveyor_step') + timeout('inspect_service')):
                cmd, data = conn.recv()
                graph(obs, True)
                if cmd == 'exit':
                    return
                if cmd == 'order':
                    which, target = data
                    run = datetime.now().strftime('%Y%m%d_sim_%H%M%S%f')
                    req = SetWorkOrder.Request(target_part_type=target, run_id=run, exp_tag='dev_test',
                                               jig_ver=CFG['system']['jig_ver'], tray_capacity=CFG['system']['tray_capacity'])
                    require_order_boundary(master, folder/'central', initial=not which, next_run_id=run)
                    reply = call(orders, req, 'work_order_service')
                    require(reply.accepted, reply.message)
                    conn.send(run)
                elif cmd == 'result':
                    req = PickPlace.Impl.GetResultService.Request()
                    req.goal_id.uuid = list(UUID(hex=data).bytes)
                    response = call(get, req, 'inspect_service')
                    end = monotonic()+timeout('modbus_io')
                    while len(phases[data]) < len(PICK_PHASES) and monotonic() < end:
                        sleep(.01)
                    result = response.result
                    require(response.status == 4 and tuple(phases[data]) == tuple(PICK_PHASES),
                            'Action failed or missing feedback '+str(phases))
                    conn.send(dict(goal_uuid=data, feedback=phases.pop(data), status=response.status, server=SERVER,
                                   **{k: getattr(result, k) for k in result.get_fields_and_field_types()}))
                elif cmd == 'return':
                    deadline = monotonic()+timeout('nav2_action')
                    while master._batches_done != data:
                        require(master._batch_worker.is_alive() and monotonic() < deadline
                                and not master._orchestrator.estop_latched, 'Missing tray return')
                        sleep(.05)
                    audit_now = require_order_boundary(master, folder/'central')
                    snapshot = master._merge_snapshot(master._orchestrator.state_snapshot())
                    conn.send(dict(audit=audit_now, nav=nav, controller_snapshot=snapshot))
                else:
                    require(cmd in ('START', 'PAUSE', 'RESUME'), 'Unsupported command')
                    req = OperatorCmd.Request(command=cmd, target_fsm=operator_target(cmd), operator_note='dev_test Gazebo')
                    reply = call(ops, req, 'operator_cmd_service')
                    require(reply.accepted, reply.message)
                    conn.send(True)
            raise TimeoutError('COM_TIMEOUT: missing command')
        except BaseException:
            req = OperatorCmd.Request(command='ESTOP', target_fsm='ALL', operator_note='dev_test failed')
            master._handle_operator_cmd(req, OperatorCmd.Response())
            raise


@contextmanager
def operator(folder):
    ctx = mp.get_context('spawn')
    pipe, child = ctx.Pipe()
    proc = ctx.Process(target=controller, args=(child, folder))
    proc.start()
    child.close()

    def op(cmd, data=None):
        pipe.send((cmd, data))
        limit = timeout('nav2_action' if cmd == 'return' else 'inspect_service')
        require(pipe.poll(limit+timeout('operator_cmd_service')), 'Missing reply '+cmd)
        return pipe.recv()

    try:
        require(pipe.poll(timeout('pick_place_action')) and pipe.recv() == 'ready', 'Controller unavailable')
        yield op
        pipe.send(('exit', None))
    finally:
        pipe.close()
        proc.join(timeout('inspect_service')+timeout('operator_cmd_service'))
        if proc.is_alive():
            proc.terminate()
            proc.join(timeout('operator_cmd_service'))
    require(proc.exitcode == 0, 'Controller shutdown')


def cycle(trial, actions, op, meshes, loaded, report, batch, run, spec):
    """Check the real service/goal exchange before authorizing simulated motion."""
    folder = trial.trace
    target, _, pocket, part, marked = spec
    serial = len(report['cycles'])
    trial.check_joint_allowed()
    local_source(trial.node, 'd435i')
    body = fixture.spawn_part(trial, part, serial, meshes, staged=True, marked=marked)
    trial.capture(f'before-{serial}')
    start = len(fixture.events(folder))
    op('START' if not serial else 'RESUME')
    msg = fixture.next_request(actions, report['cycles'], folder, start)
    actions.active = True
    try:
        op('PAUSE')
        goal = PickPlace.Goal(**msg['goal'])
        expected = target, goal.target_slot, pocket, part, marked
        feed, response = fixture.inspection(fixture.events(folder)[start:], run, goal, expected)
        require(actions.actuate(goal, msg), 'Gazebo aborted pick')
        action = op('result', actions.ticket)
        require(action['success'] and action['fail_code'] == 'NONE', str(action))
    finally:
        actions.active = False
        trial.arm.deadline = float('inf')
    full = goal.pocket_idx == CFG['system']['tray_capacity']-1
    fixture.wait_done(folder, start, 'CYCLE_COMPLETE_SWITCH_SLOT' if full else 'CYCLE_COMPLETE')
    trial.require_retracted()
    trial.capture(f'seated-{serial}')
    xyz = destination(goal) + [0., 0., fixture.TABLE]
    reject = body if goal.target_slot == 'NG_ZONE' else None
    offsets, seated = fixture.retention_mm(trial, {**loaded, body: xyz}, reject=reject)
    check_retention(offsets, [*loaded, body], serial, seated=seated, reject=reject, require_xyz=True)
    report['cycles'].append(dict(
        serial=serial, run_id=run, batch=batch, part=part, target=target, marked=marked,
        response=response, goal_xyz=[goal.pick_x_m, goal.pick_y_m, goal.pick_z_m],
        slot=goal.target_slot, pocket=goal.pocket_idx, feed_ms=feed, action=action,
        retention_mm=offsets, seated_delta_mm=seated))
    dump(folder/'local.json', report)
    if reject:
        fixture.clear_fixture(trial, [body], retain=loaded)
    else:
        loaded[body] = xyz
    print('CYCLE', serial+1, part, goal.target_slot, goal.pocket_idx, response['step_ms'], action['step_ms'])


def copy_evidence(args, folder, report):
    """Fetch only the newly recorded inspection folder through the existing login."""
    remote = args.evidence
    images = folder.parent/remote.name
    images.mkdir()
    shell = shlex.join(['ssh', '-S', str(args.control_socket.resolve()), '-o', 'BatchMode=yes',
                        '-o', 'StrictHostKeyChecking=yes', '-o', 'ProxyCommand=false'])
    src = 'ssafy@'+NET['hil_jetson_ip']+':'+str(remote)+'/'
    subprocess.run(['rsync', '-rt', '-e', shell, src, str(images)+'/'],
                   timeout=timeout('nav2_action'), check=True)
    manifest = Path('logs/dev/models/SHA256SUMS').read_text().splitlines()
    digest, = [line.split()[0] for line in manifest if line.endswith('sim-mark-v1.pt')]
    report.update(images=str(images), model_sha256=digest)
    check_images(images, report)


def run(args, trial, report):
    folder, node = trial.trace, trial.node
    for kind, topic in ((SpawnEntity, '/spawn_entity'), (DeleteEntity, '/delete_entity')):
        trial.calls[kind] = node.create_client(kind, topic, callback_group=ReentrantCallbackGroup())
    with spinning(node, multi=True), TemporaryDirectory() as meshes:
        params = node.create_client(GetParameters, '/part_a_bench/get_parameters')
        req = GetParameters.Request(names=['mode', 'route_feed', 'compressed', 'spawn_seed'])
        mode, feed, compressed, seed = call(params, req, 'inspect_service').values
        require(mode.string_value == 'sim' and feed.bool_value and compressed.bool_value
                and seed.integer_value >= 0, 'Wrong bench profile')
        report['spawn_seed'] = seed.integer_value
        trial.guard()
        local_source(node, 'd435i')
        names = trial.call(GetModelList, GetModelList.Request()).model_names
        require(not any(PIECE.fullmatch(n) for n in names), 'Expected fresh bench')
        trial.prepare_compact_park(view_check=fixture.require_clear_view)
        with (BeltPlanner(args.control_socket, args.overlay) as trial.planner,
              JetsonActions(trial, routes=True, ros_master=True) as actions, operator(folder) as op):
            report['board'] = actions.board
            for batch in range(2):
                inputs = list(fixture.order_inputs(batch, interleaved_ng=True))
                order = op('order', (batch, inputs[0][0]))
                loaded = {}
                for spec in inputs:
                    cycle(trial, actions, op, Path(meshes), loaded, report, batch, order, spec)
                report.update(op('return', batch+1))
                print('RETURN', report['audit'])
                require(len(loaded) == CFG['system']['tray_capacity'], 'Incomplete load')
                fixture.clear_fixture(trial, list(loaded))
                dump(folder/'local.json', report)
    audited = audit(folder/'central', snapshot=report['controller_snapshot'], cycles=report['cycles'])
    require(audited == report['audit'] == dict(orders=2, loaded=12, batches=2), 'Audit mismatch')
    copy_evidence(args, folder, report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--control-socket', required=True, type=Path)
    parser.add_argument('--overlay', required=True, help='Jetson build directory relative to part-a-20261212')
    parser.add_argument('--evidence', required=True, type=Path, help='Jetson inspection service Evidence path')
    args = parser.parse_args()
    local_only()
    require(not os.getenv('CYCLONEDDS_URI') and os.getenv('RMW_IMPLEMENTATION') == 'rmw_cyclonedds_cpp'
            and CFG['system']['mode'] == 'sim' and CFG['system']['exp_tag'] == 'dev_test'
            and CFG['system']['tray_capacity'] == 6 and any(sim_entry_window()), 'Only isolated random sim')
    require(args.control_socket.is_socket(), 'An active Jetson login is required')
    require(re.fullmatch('/home/ssafy/part-a-20261212/logs/dev/inspect-[0-9TZ]+', str(args.evidence)),
            'Invalid inspection path')
    require(not (Path('logs/dev')/args.evidence.name).exists(), 'Use a fresh Jetson recorder')
    rclpy.init()
    node = rclpy.create_node('auto_hil_observer')
    trial = RouteTrial(node, native=True, belt=True)
    print('Automatic simulation', trial.trace, flush=True)
    report = dict(inspection_camera='d435i', controller_scope='automatic_ros_mock_transport',
                  device='usb_jetson', ros_master=True, team_controller=True,
                  retention_version=1, cycles=[], nav=[], passed=False)
    try:
        run(args, trial, report)
        report['passed'] = True
        print('PASS', report['audit'], flush=True)
    except BaseException as exc:
        if trial.guarded:
            trial.arm.interrupt()
        report['failure'] = repr(exc)
        raise
    finally:
        dump(trial.trace/'local.json', report)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
