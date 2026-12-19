"""Exercise the installed Part B CYCLE with fixed trays on the USB test graph.

Park automatic transport only in this simulation process. Slot selection,
inspection calls, picks, operator handling and the central log belong to B.
"""
from collections import defaultdict
from contextlib import contextmanager, suppress
from copy import deepcopy
from datetime import datetime
import multiprocessing
import os
from pathlib import Path
import runpy
from threading import Event, Thread
from time import monotonic, sleep
from uuid import UUID

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
import yaml

from bearing_interfaces.action import PickPlace
from bearing_interfaces.srv import SetWorkOrder
from bearing_workcell.evidence import dev_path
from bearing_workcell.hil import usb_environment
from bearing_workcell.hil_action import SERVER
from bearing_workcell.pick_action import ENDPOINT, PICK_PHASES, wait
from bearing_workcell.settings import CFG, LOCAL, PORT, UNIT, timeout

from controller_log import SCOPE


def operator_target(command):
    # A cycle pause must not release a separately paused logistics worker.
    return {'START': 'ALL', 'PAUSE': 'CYCLE', 'RESUME': 'CYCLE', 'ESTOP': 'ALL'}[command]


def require_local_controller(master):
    """The trial must exercise the A endpoints and B's navigation client."""
    cycle = master._orchestrator
    gateway = master._batch_gateway
    conveyor = cycle._conveyor
    # B added these optional switches after the original simulation controller.
    bypass = any(master.has_parameter(name) and master.get_parameter(name).value is not False
                 for name in ('sim_workcell_mock', 'sim_nav_bypass'))
    endpoint = tuple(getattr(conveyor, key, None) for key in ('host', 'port', 'unit_id'))
    if (bypass or getattr(gateway, '_sim_nav_bypass', False)
            or master.get_parameter('mode').value != 'sim' or gateway._mode != 'sim'
            or master.get_parameter('auto_start').value is not False or cycle.running
            or master._cfg['system']['exp_tag'] != 'dev_test'
            or master._cfg['network']['conveyor_modbus_host'] != LOCAL
            or endpoint != (LOCAL, PORT, UNIT)):
        raise RuntimeError('Expected idle local sim/dev_test controller without bypass')


def check_master_publishers(node, started):
    expected = [('bearing_orchestrator', '/')] if started else []
    for topic in ('/cell/state', '/cell/emergency_stop'):
        owners = [(pub.node_name, pub.node_namespace) for pub in node.get_publishers_info_by_topic(topic)]
        if owners != expected:
            raise ValueError('Unexpected controller publishers on '+topic)


def fixed_tray_class(base):
    """Install the test boundary before B starts its two worker threads."""
    if not callable(getattr(base, '_batch_loop', None)):
        raise RuntimeError('Unknown controller transport interface')

    class FixedTrayController(base):
        def __init__(self):
            self.transport_parked = Event()
            super().__init__()

        def _batch_loop(self):
            self.transport_parked.set()
            self._stop_event.wait()

    return FixedTrayController


def require_parked(master):
    if not (master.transport_parked.is_set() and master._batch_worker.is_alive()
            and not master._stop_event.is_set() and master._batch_fsm.state.value == 'WAIT_TRAY'
            and master._batch_fsm.active_slot is None and master._batches_done == 0):
        raise RuntimeError('Automatic transport not isolated')


def require_order_boundary(master):
    """Only the two fixed-tray order boundaries, as observed on B's controller."""
    require_parked(master)
    cycle = master._orchestrator
    state = cycle.state_snapshot()
    capacity = CFG['system']['tray_capacity']
    empty = dict(fsm='READY_EMPTY', count=0, capacity=capacity)
    full = dict(fsm='FULL_WAIT', count=capacity, capacity=capacity)
    initial = (not cycle.running and not cycle.paused
               and state['slots'] == dict(SLOT_A=empty, SLOT_B=empty))
    switch = (cycle.running and cycle.paused
              and state['slots'] == dict(SLOT_A=full, SLOT_B=empty))
    if (cycle.estop_latched or getattr(cycle, 'batch_paused', None) is not False
            or state['cell_state'] != 'IDLE' or state['corridor_locked_by'] is not None
            or not (initial or switch)):
        raise RuntimeError('Unsafe order boundary in fixed-tray trial')


def final_snapshot(master):
    require_parked(master)
    cycle = master._orchestrator
    if not (cycle.running and cycle.paused and not cycle.estop_latched
            and cycle.cell_state == 'WAIT_AVAILABLE_SLOT'):
        raise RuntimeError('Cycle did not pause at the slot boundary')
    return master._merge_snapshot(cycle.state_snapshot())


def profile(folder):
    """Keep frozen config intact. The only Modbus target here is the local bench."""
    if (CFG['system']['mode'] != 'sim' or CFG['system']['exp_tag'] != 'dev_test'
            or LOCAL != 'localhost'):
        raise ValueError('Use the local sim profile only')
    path = dev_path(folder/'team_sim.yaml')
    cfg = deepcopy(CFG)
    cfg['network']['conveyor_modbus_host'] = LOCAL
    cfg['system']['log_dir'] = str(dev_path(folder/'central'))
    with path.open('x') as stream:
        yaml.safe_dump(cfg, stream)
    return path


def call(client, request, limit, watcher, master):
    end = monotonic()+timeout(limit)
    if not client.wait_for_service(timeout_sec=timeout(limit)):
        raise TimeoutError('COM_TIMEOUT: '+client.srv_name)
    # Discovery can change during the wait. Never gate an emergency stop on the
    # availability of the vision, action or controller graph.
    if getattr(request, 'command', None) != 'ESTOP' and not check_graph(watcher, master):
        raise RuntimeError('Missing cell endpoint on fixed-tray graph')
    if isinstance(request, SetWorkOrder.Request):
        require_order_boundary(master)
    if monotonic() >= end:
        raise TimeoutError('COM_TIMEOUT: '+client.srv_name)
    return wait(client.call_async(request), end)


def check_graph(node, master=None):
    """Before startup expect no controller. Later only the local test master may serve."""
    owners = defaultdict(list)
    for name, ns in node.get_node_names_and_namespaces():
        for topic, _ in node.get_service_names_and_types_by_node(name, ns):
            owners[topic].append((name, ns))
    if any(owners[t+'/_action/send_goal'] for t in
           ('/amr/precision_dock', '/cell/handover_tray', '/navigate_to_pose')):
        raise RuntimeError('Unexpected logistics server on fixed-tray graph')

    def publishers(topic):
        return [(p.node_name, p.node_namespace) for p in node.get_publishers_info_by_topic(topic)]

    expected = [] if master is None else [(master.get_name(), master.get_namespace())]
    if (any(owners[t] != expected for t in ('/mes/set_work_order', '/cell/operator_cmd'))
            or any(publishers(t) != expected for t in ('/cell/state', '/cell/emergency_stop'))):
        raise RuntimeError('Missing or conflicting controller on fixed-tray graph')

    pick = [owners[ENDPOINT+'/_action/'+s] for s in ('send_goal', 'get_result', 'cancel_goal')]
    pick.append(publishers(ENDPOINT+'/_action/feedback'))
    if any(len(group) > 1 for group in [owners['/cell/inspect'], *pick]):
        raise RuntimeError('Duplicate cell endpoint')
    return (owners['/cell/inspect'] == [('jetson_sim_vision', '/')]
            and all(group == [(SERVER, '/')] for group in pick))


def close_controller(master, pool, worker):
    """Drain the test process before ROS handles and their DDS library go away."""
    deadline = monotonic() + timeout('operator_cmd_service')

    def remaining():
        return max(0., deadline - monotonic())

    threads = () if master is None else (master._worker, master._batch_worker)
    if master is not None:
        master._stop_event.set()
    for thread in threads:
        thread.join(remaining())
    drained = pool.shutdown(timeout_sec=remaining())
    if worker is not None:
        worker.join(remaining())
        threads += (worker,)
    if not drained or any(thread.is_alive() for thread in threads):
        raise TimeoutError('COM_TIMEOUT: controller workers did not stop')
    if master is not None:
        # Humble's Node.destroy_node does not destroy action waitables.
        # ActionClient.destroy removes itself from the iterator.
        for client in tuple(master.waitables):
            if isinstance(client, ActionClient):
                client.destroy()
        master.destroy_node()


def controller(channel, folder):
    # Load B only in this optional integration test. Part A has no runtime dependency on B.
    from ament_index_python.packages import get_package_prefix
    from bearing_logistics.srv import OperatorCmd
    script = Path(get_package_prefix('bearing_logistics'))/'lib/bearing_logistics/orchestrator_node.py'
    node_class = runpy.run_path(str(script))['OrchestratorNode']
    os.environ.update(usb_environment('pc', discover_local=True))
    config = profile(folder)
    rclpy.init(args=['--ros-args', '-p', 'mode:=sim', '-p', 'auto_start:=false',
                     '-p', 'config_path:='+str(config)])
    watcher = rclpy.create_node('part_a_team_test_observer')
    phases = defaultdict(list)

    def feedback(msg):
        phases[bytes(msg.goal_id.uuid).hex()].append(msg.feedback.phase)

    watcher.create_subscription(PickPlace.Impl.FeedbackMessage, ENDPOINT+'/_action/feedback', feedback, 10)
    order = watcher.create_client(SetWorkOrder, '/mes/set_work_order')
    operator = watcher.create_client(OperatorCmd, '/cell/operator_cmd')
    result = watcher.create_client(PickPlace.Impl.GetResultService, ENDPOINT+'/_action/get_result')
    master = None
    pool = MultiThreadedExecutor(num_threads=4)
    worker = None
    # PAUSE only gates the *next* feed. A current action may still need a stop.
    must_stop = False
    try:
        end = monotonic()+timeout('inspect_service')
        while not check_graph(watcher):
            if monotonic() > end:
                raise TimeoutError('COM_TIMEOUT: need one Jetson inspection and action endpoint')
            sleep(.05)
        master = fixed_tray_class(node_class)()
        require_local_controller(master)
        if not master.transport_parked.wait(timeout('operator_cmd_service')):
            raise TimeoutError('COM_TIMEOUT: transport worker did not park')
        require_parked(master)
        print('Controller scope:', SCOPE, '(automatic transport parked)', flush=True)
        pool.add_node(master)
        pool.add_node(watcher)
        worker = Thread(target=pool.spin, daemon=True)
        worker.start()
        if not result.wait_for_service(timeout_sec=timeout('inspect_service')):
            raise TimeoutError('COM_TIMEOUT: no action result service')
        channel.send(True)
        while channel.poll(timeout('pick_place_action') + timeout('conveyor_step') + timeout('inspect_service')):
            try:
                op, data = channel.recv()
            except EOFError:
                # The observer closed after an error. The finally block still
                # requests a stop if it has not already been acknowledged.
                break
            if op == 'exit':
                if must_stop:
                    raise RuntimeError('Test ended before both trays reached the wait state')
                break
            if op in ('snapshot', 'mock_logistics') and not check_graph(watcher, master):
                raise RuntimeError('Missing cell endpoint at tray boundary')
            if op == 'snapshot':
                channel.send(final_snapshot(master))
                continue
            if op == 'mock_logistics':
                if must_stop:
                    raise RuntimeError('Both trays must be full and the cycle paused')
                from batch_probe import run_batches
                must_stop = True
                batches = run_batches(master, folder, channel.poll)
                must_stop = False
                channel.send(batches)
                continue
            if op == 'result':
                req = PickPlace.Impl.GetResultService.Request()
                req.goal_id.uuid = list(UUID(hex=data).bytes)
                reply = call(result, req, 'inspect_service', watcher, master)
                end = monotonic()+timeout('modbus_io')
                while len(phases[data]) < len(PICK_PHASES) and monotonic() < end:
                    sleep(.01)
                values = {k: getattr(reply.result, k) for k in reply.result.get_fields_and_field_types()}
                channel.send(dict(values, status=reply.status, feedback=phases.pop(data, []), goal_uuid=data))
                continue
            if op == 'order':
                request = SetWorkOrder.Request(target_part_type=data, tray_capacity=CFG['system']['tray_capacity'],
                    run_id=datetime.now().strftime('%Y%m%d_sim_%H%M%S%f'), exp_tag='dev_test',
                    jig_ver=CFG['system']['jig_ver'])
                reply = call(order, request, 'work_order_service', watcher, master)
            elif op in ('START', 'RESUME', 'PAUSE', 'ESTOP'):
                request = OperatorCmd.Request(command=op, target_fsm=operator_target(op),
                                              operator_note='dev_test Gazebo')
                if op in ('START', 'RESUME'):
                    require_parked(master)
                    must_stop = True
                reply = call(operator, request, 'operator_cmd_service', watcher, master)
                if reply.accepted and (op == 'ESTOP' or
                                       (op == 'PAUSE' and reply.current_cell_state == 'WAIT_AVAILABLE_SLOT')):
                    must_stop = False
            else:
                raise ValueError('Unexpected test request')
            if not reply.accepted:
                raise RuntimeError(reply.message)
            channel.send(request.run_id if op == 'order' else True)
    finally:
        try:
            if must_stop and worker and worker.is_alive():
                call(operator, OperatorCmd.Request(command='ESTOP', target_fsm='ALL'),
                     'operator_cmd_service', watcher, master)
        finally:
            try:
                close_controller(master, pool, worker)
            finally:
                watcher.destroy_node()
                rclpy.try_shutdown()
                channel.close()


@contextmanager
def team_controller(folder):
    ctx = multiprocessing.get_context('spawn')
    pipe, child = ctx.Pipe()
    process = ctx.Process(target=controller, args=(child, folder))
    process.start()
    child.close()

    def receive(budget):
        if not pipe.poll(budget):
            raise TimeoutError('COM_TIMEOUT: controller did not reply')
        return pipe.recv()

    def request(cmd, data=None):
        pipe.send((cmd, data))
        if cmd == 'mock_logistics':
            # Two trays with two dock, transfer and travel stages each.
            return receive(4*sum(timeout(k) for k in ('handover_action','docking_action','nav2_action'))
                           + 2*CFG['amr_waypoints']['dropoff_dwell_ms']/1000
                           + timeout('pick_place_action'))
        return receive(timeout('operator_cmd_service')+timeout('inspect_service'))

    complete = False
    try:
        receive(timeout('pick_place_action'))
        yield request
        complete = True
    except BaseException:
        if process.is_alive():
            with suppress(OSError, EOFError, TimeoutError):
                request('ESTOP')
        raise
    finally:
        if complete and process.is_alive():
            with suppress(OSError):
                pipe.send(('exit', None))
        pipe.close()
        process.join(timeout('inspect_service'))
        if process.is_alive():
            process.terminate()
            process.join(timeout('operator_cmd_service'))
        if complete and process.exitcode != 0:
            raise RuntimeError(f'Controller did not close cleanly (exit code {process.exitcode})')
