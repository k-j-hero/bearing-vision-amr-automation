"""Two local Gazebo orders with B's automatic loop and simulated logistics only.

Start bench.launch.py with mode:=sim hil:=true native_inspection:=true
tray:=reference route_fixture:=true route_feed:=true belt_camera:=true. No Jetson or real Nav2.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from datetime import datetime
from hashlib import sha256
import os
from pathlib import Path
from queue import Empty, Queue
import runpy
from tempfile import TemporaryDirectory
from threading import Event, Thread
from time import monotonic, sleep

from ament_index_python.packages import get_package_prefix
from bearing_interfaces.srv import InspectPart, SetWorkOrder
from bearing_logistics.srv import OperatorCmd
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from nav2_msgs.action import NavigateToPose
import rclpy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
import yaml

from bearing_workcell.camera import BELT_TOPIC, TOPIC
from bearing_workcell.evidence import Evidence, dump, new_run
from bearing_workcell.jetson import InspectionWorker, register_inspection
from bearing_workcell.pick_action import wait
from bearing_workcell.route_action import RouteServer, RouteTrial, destination
from bearing_workcell.settings import CFG, local_only, timeout
from audit_auto_orders import audit, check_images, require, require_order_boundary
from audit_mixed_hil import check_retention
from auto_test_operator import send_order
from team_test_operator import (check_master_publishers, close_controller, operator_target, profile,
                                require_local_controller)
import verify_team_hil as fixture


def local_source(node, profile):
    # Never use a different camera when the chosen stream disappears.
    base, owner = {
        'd435i': (BELT_TOPIC, ('/belt_inspection', 'belt_rgb')),
        'overhead': (TOPIC, ('/camera', 'rgb')),
    }[profile]
    for topic in (base + '/image_raw/compressed', base + '/camera_info'):
        publishers = node.get_publishers_info_by_topic(topic)
        require([(p.node_namespace, p.node_name) for p in publishers] == [owner],
                'Expected one Gazebo camera on '+topic)


def check_graph(node, camera, *, started=True):
    expected = {'/cell/inspect': 'laptop_sim_vision', '/cell/pick_place/_action/send_goal': 'laptop_route_pick',
                '/cell/operator_cmd': 'bearing_orchestrator', '/mes/set_work_order': 'bearing_orchestrator',
                '/cell/handover_tray/_action/send_goal': 'dobot_handover',
                '/amr/precision_dock/_action/send_goal': 'tb3_precision_dock',
                '/navigate_to_pose/_action/send_goal': node.get_name()}
    owners = {key: [] for key in expected}
    for name, ns in node.get_node_names_and_namespaces():
        for service, _ in node.get_service_names_and_types_by_node(name, ns):
            if service in owners:
                owners[service].append((name, ns))
    for key, name in expected.items():
        require(owners[key] == ([(name, '/')] if started else []), 'Unexpected providers for '+key)
    check_master_publishers(node, started)
    local_source(node, camera)


def call(client, request, limit):
    require(client.wait_for_service(timeout_sec=timeout(limit)), 'Unavailable '+client.srv_name)
    return wait(client.call_async(request), monotonic()+timeout(limit))


class ObservedRoute(RouteServer):
    """Hold the received goal until the observer pauses the next feed and verifies B's choice."""
    def __init__(self, trial):
        self.goals, self.results = Queue(), Queue()
        super().__init__(trial)

    def execute_goal(self, goal, feedback):
        ready = Event()
        self.goals.put((goal, ready))
        if not ready.wait(timeout('inspect_service')):
            raise TimeoutError('Unconfirmed controller goal')
        return super().execute_goal(goal, feedback)

    def execute(self, handle):
        result = super().execute(handle)
        self.results.put(dict(goal_uuid=bytes(handle.goal_id.uuid).hex(),
                              **{k: getattr(result, k) for k in result.get_fields_and_field_types()}))
        return result


def run_orders(node, master, server, folder, report):
    orders = node.create_client(SetWorkOrder, '/mes/set_work_order')
    control = node.create_client(OperatorCmd, '/cell/operator_cmd')
    vision = node.create_client(InspectPart, '/cell/inspect')
    trial = server.trial

    def command(op):
        check_graph(node, report['inspection_camera'])
        req = OperatorCmd.Request(command=op, target_fsm=operator_target(op), operator_note='dev_test Gazebo')
        reply = call(control, req, 'operator_cmd_service')
        require(reply.accepted, reply.message)

    check_graph(node, report['inspection_camera'])
    empty = call(vision, InspectPart.Request(trigger=True), 'inspect_service')
    require((empty.part_type, empty.verdict, empty.fail_code) == ('UNKNOWN', 'NONE', 'NONE'), 'Occupied stop')
    with TemporaryDirectory() as meshes:
        for batch in range(2):
            inputs = list(fixture.order_inputs(batch, interleaved_ng=True))
            run = datetime.now().strftime('%Y%m%d_sim_%H%M%S%f')
            order = SetWorkOrder.Request(target_part_type=inputs[0][0], run_id=run, exp_tag='dev_test',
                                         tray_capacity=CFG['system']['tray_capacity'], jig_ver=CFG['system']['jig_ver'])
            check_graph(node, report['inspection_camera'])
            reply = send_order(master, folder/'central', orders, order, initial=batch == 0)
            require(reply.accepted, reply.message)
            loaded = {}
            for target, _, pocket, part, marked in inputs:
                serial = len(report['cycles'])
                trial.check_joint_allowed()
                body = fixture.spawn_part(trial, part, serial, Path(meshes), staged=True, marked=marked)
                trial.capture(f'before-{serial}')
                start = len(fixture.events(folder))
                command('START' if not serial else 'RESUME')
                try:
                    goal, ready = server.goals.get(timeout=timeout('conveyor_step')+2*timeout('inspect_service'))
                except Empty:
                    raise TimeoutError(f'No pick goal after {fixture.events(folder)[-1]}') from None
                command('PAUSE')
                spec = target, goal.target_slot, pocket, part, marked
                feed, response = fixture.inspection(fixture.events(folder)[start:], run, goal, spec)
                ready.set()
                action = server.results.get(timeout=timeout('pick_place_action')+timeout('modbus_io'))
                require(action['success'] and action['fail_code'] == 'NONE', str(action))
                full = goal.pocket_idx == order.tray_capacity-1
                fixture.wait_done(folder, start, 'CYCLE_COMPLETE_SWITCH_SLOT' if full else 'CYCLE_COMPLETE')
                trial.require_retracted()
                trial.capture(f'seated-{serial}')
                xyz = destination(goal) + [0., 0., fixture.TABLE]
                reject = body if goal.target_slot == 'NG_ZONE' else None
                offsets, seated = fixture.retention_mm(trial, {**loaded, body: xyz}, reject=reject)
                check_retention(offsets, [*loaded, body], serial, seated=seated, reject=reject, require_xyz=True)
                report['cycles'].append(dict(serial=serial, run_id=run, batch=batch, part=part,
                    target=target, marked=marked, response=response, slot=goal.target_slot,
                    pocket=goal.pocket_idx, feed_ms=feed, action=action, retention_mm=offsets, seated_delta_mm=seated))
                dump(folder/'local.json', report)
                if reject:
                    fixture.clear_fixture(trial, [body], retain=loaded)
                else:
                    loaded[body] = xyz
                print('CYCLE', serial+1, part, goal.target_slot, goal.pocket_idx, flush=True)
            deadline = monotonic()+timeout('nav2_action')
            while master._batches_done != batch+1:
                require(master._batch_worker.is_alive() and monotonic() < deadline, 'Missing tray return')
                sleep(.05)
            report['audit'] = require_order_boundary(master, folder/'central')
            report['controller_snapshot'] = master._merge_snapshot(master._orchestrator.state_snapshot())
            require(len(loaded) == order.tray_capacity, 'Incomplete tray')
            fixture.clear_fixture(trial, list(loaded))
            dump(folder/'local.json', report)


def run(folder, report, weights, digest):
    path = profile(folder)
    # Default to mock before either logistics node can initialize its transport.
    config = yaml.safe_load(path.read_text())
    config['system']['mode'] = 'mock'
    path.write_text(yaml.safe_dump(config))
    errors = []
    with ExitStack() as resources, ExitStack() as running:
        worker = InspectionWorker(resources.enter_context(ThreadPoolExecutor(max_workers=1)), weights)
        writer = Evidence(Path.cwd(), errors.append)
        resources.callback(writer.close)
        rclpy.init(args=['--ros-args', '-p', 'config_path:='+str(path), '-p', 'bearing_orchestrator:mode:=sim',
                         '-p', 'auto_start:=false', '-r', '/cmd_vel_dock:=/part_a_mock/unused_velocity'])
        resources.callback(rclpy.try_shutdown)
        pool = MultiThreadedExecutor(num_threads=9)

        def add(node):
            resources.callback(node.destroy_node)
            pool.add_node(node)
            return node

        def logistics(script, name, *, controller=False):
            lib = Path(get_package_prefix('bearing_logistics'))/'lib/bearing_logistics'
            node = runpy.run_path(str(lib/script))[name]()
            if controller:
                pool.add_node(node)
                return node  # close_controller owns its worker threads and action clients.
            return add(node)

        def navigate(handle):
            pos = handle.request.pose.pose.position
            report['nav'].append([pos.x, pos.y])
            handle.succeed()
            return NavigateToPose.Result()

        obs = add(rclpy.create_node('local_trial_observer'))
        vision = add(rclpy.create_node('laptop_sim_vision'))
        camera = report['inspection_camera']
        trial = RouteTrial(add(rclpy.create_node('laptop_route_pick')), native=True, belt=camera == 'd435i')
        report.update(trial=str(trial.trace), images=str(writer.root))
        for kind, topic in ((SpawnEntity, '/spawn_entity'), (DeleteEntity, '/delete_entity')):
            trial.calls[kind] = trial.node.create_client(kind, topic, callback_group=ReentrantCallbackGroup())
        spinner = Thread(target=pool.spin, daemon=True)
        spinner.start()
        master = None
        running.callback(lambda: close_controller(master, pool, spinner))
        try:
            params = obs.create_client(GetParameters, '/part_a_bench/get_parameters')
            req = GetParameters.Request(names=['mode', 'route_feed', 'compressed', 'spawn_seed'])
            mode, feed, compressed, seed = call(params, req, 'inspect_service').values
            require(mode.string_value == 'sim' and feed.bool_value and compressed.bool_value
                    and seed.type == ParameterType.PARAMETER_INTEGER and seed.integer_value >= -1,
                    'Wrong bench mode or missing spawn seed')
            report['spawn_seed'] = seed.integer_value
            # Match the simulated inspection window to the bench, never to a predicted pose.
            key = 'BEARING_SIM_RANDOM_ENTRY'
            if key in os.environ:
                resources.callback(os.environ.__setitem__, key, os.environ[key])
            else:
                resources.callback(os.environ.pop, key, None)
            os.environ[key] = '1' if seed.integer_value >= 0 else '0'
            trial.guard()
            check_graph(obs, camera, started=False)
            trial.prepare_compact_park(view_check=fixture.require_clear_view)
            register_inspection(vision, trial.camera, worker, writer, digest,
                                source_check=lambda node: local_source(node, camera))
            dock = logistics('precision_dock_node.py', 'PrecisionDockNode')
            dobot = logistics('dobot_handover_node.py', 'DobotHandoverNode')
            require(dock._mode == dobot._ctrl.mode == 'mock', 'Expected simulated logistics')
            nav = ActionServer(obs, NavigateToPose, '/navigate_to_pose', navigate, callback_group=ReentrantCallbackGroup())
            resources.callback(nav.destroy)
            server = ObservedRoute(trial)
            resources.callback(server.server.destroy)
            master = logistics('orchestrator_node.py', 'OrchestratorNode', controller=True)
            require_local_controller(master)
            sleep(.5)
            run_orders(obs, master, server, folder, report)
            check_graph(obs, camera)
            expected = [CFG['amr_waypoints'][key][:2] for key in ('drop_off', 'handover_pre_dock')]
            require(len(report['cycles']) == 18 and report['nav'] == expected*2
                    and report['audit'] == dict(orders=2, loaded=12, batches=2), 'Incomplete automatic run')
        except BaseException:
            if trial.guarded:
                trial.arm.interrupt()
            if master is not None:
                # Stop this process's own controller even if service ownership has changed.
                req = OperatorCmd.Request(command='ESTOP', target_fsm='ALL', operator_note='dev_test failed')
                master._handle_operator_cmd(req, OperatorCmd.Response())
            raise
    require(not errors, 'Failed to save inspection evidence '+str(errors))
    check_images(writer.root, report)
    final = audit(folder/'central', snapshot=report['controller_snapshot'], cycles=report['cycles'])
    require(final == report['audit'], 'Controller records changed after the final return')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--weights', type=Path, required=True, help='sim-mark-v1.pt next to SHA256SUMS')
    parser.add_argument('--inspection-camera', choices=['d435i', 'overhead'], default='d435i',
                        help='Use the belt D435i. The previous overhead run requires explicit selection.')
    args = parser.parse_args()
    weights = args.weights
    local_only()
    require(not rclpy.ok() and os.getenv('RMW_IMPLEMENTATION') == 'rmw_cyclonedds_cpp'
            and not os.getenv('CYCLONEDDS_URI') and CFG['system']['mode'] == 'sim'
            and CFG['system']['exp_tag'] == 'dev_test' and CFG['system']['tray_capacity'] == 6,
            'Expected a fresh local CycloneDDS sim/dev_test process')
    digest = sha256(weights.read_bytes()).hexdigest()
    manifest = weights.with_name('SHA256SUMS').read_text().splitlines()
    require(weights.name == 'sim-mark-v1.pt' and [digest, weights.name] in [s.split() for s in manifest],
            'Unexpected simulation checkpoint')
    folder = new_run(Path.cwd(), 'auto_line')
    print('Automatic simulation', folder, flush=True)
    report = dict(inspection_camera=args.inspection_camera, team_controller=True,
                  controller_scope='automatic_ros_mock_transport', retention_version=1,
                  device='laptop_gpu_loopback', model_sha256=digest, cycles=[], nav=[], passed=False)
    try:
        run(folder, report, weights, digest)
        report['passed'] = True
    except BaseException as exc:
        report['failure'] = repr(exc)
        raise
    finally:
        dump(folder/'local.json', report)
    print('PASS', report['audit'], flush=True)


if __name__ == '__main__':
    main()
