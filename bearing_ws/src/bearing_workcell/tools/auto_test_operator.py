"""Order submission for a single isolated laptop simulation. No MES or real devices."""
from time import monotonic

from bearing_interfaces.srv import SetWorkOrder
from bearing_workcell.evidence import dev_path
from bearing_workcell.pick_action import wait
from bearing_workcell.settings import CFG, LOCAL, local_only, timeout
from audit_auto_orders import require, require_order_boundary


def send_order(master, folder, client, request, *, initial=False):
    """Gate only this test client's requests. B remains the sole slot and order owner."""
    local_only()
    system = CFG['system']
    require(system['mode'] == 'sim' and system['exp_tag'] == 'dev_test'
            and master._cfg['network']['conveyor_modbus_host'] == LOCAL
            and master._edge_logger.log_dir.absolute() == dev_path(folder).absolute()
            and client.srv_name == '/mes/set_work_order', 'Expected the local trial controller')
    require(isinstance(request, SetWorkOrder.Request) and request.run_id.strip()
            and request.exp_tag == 'dev_test' and request.jig_ver == system['jig_ver']
            and request.target_part_type in ('608ZZ', '607ZZ', '606ZZ', 'DUMMY_608')
            and request.tray_capacity == system['tray_capacity'], 'Invalid simulation order')
    limit = timeout('work_order_service')
    if not client.wait_for_service(timeout_sec=limit):
        raise TimeoutError('COM_TIMEOUT: work order service missing')
    owners = [(name, ns) for name, ns in master.get_node_names_and_namespaces()
              for service, _ in master.get_service_names_and_types_by_node(name, ns)
              if service == client.srv_name]
    require(owners == [(master.get_name(), master.get_namespace())], 'Conflicting order service')
    require_order_boundary(master, folder, initial=initial, next_run_id=request.run_id)
    deadline = monotonic()+limit
    reply = wait(client.call_async(request), deadline)
    require(reply.accepted, reply.message)
    return reply
