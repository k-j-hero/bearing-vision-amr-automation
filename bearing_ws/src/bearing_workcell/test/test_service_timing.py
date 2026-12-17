"""Client clock, server clock and startup are distinct measurements."""
from unittest.mock import Mock

import pytest

from bearing_workcell import latency
from bearing_workcell.latency import summarize
from bearing_workcell.settings import timeout


def calls():
    return [dict(part_type='608ZZ', verdict='OK', fail_code='NONE',
                 server_ms=480 if i == 0 else 180, rtt_ms=502.4 if i == 0 else 199.)
            for i in range(30)]


def test_service_target_is_separate_from_rtt_and_first_call():
    rows = calls()
    result = summarize(rows)
    assert result['within_target']
    assert result['server_ms']['first'] == 480
    assert result['rtt_ms']['later_p95'] == 199
    rows[0]['server_ms'] = 500
    assert not summarize(rows)['within_target']


@pytest.mark.parametrize('change', [
    dict(part_type='607ZZ'), dict(fail_code='COM_TIMEOUT'), dict(verdict='NONE'),
    dict(rtt_ms=timeout('inspect_service')*1000), dict(server_ms=0), dict(rtt_ms=179.4),
])
def test_inconsistent_results_rejected(change):
    rows = calls()
    rows[-1].update(change)
    with pytest.raises(ValueError):
        summarize(rows)


def test_partial_run_cannot_pass():
    with pytest.raises(ValueError):
        summarize(calls()[:-1])


def test_single_expected_server_only():
    node = Mock()
    endpoint = ('/cell/inspect', ['bearing_interfaces/srv/InspectPart'])
    node.get_service_names_and_types_by_node.return_value = [endpoint]
    owner = ('jetson_sim_vision', '/')
    node.get_node_names_and_namespaces.return_value = [owner]
    latency.check_service(node)
    for names in ([], [owner, owner], [owner, ('mock', '/')], [('other', '/')]):
        node.get_node_names_and_namespaces.return_value = names
        with pytest.raises(RuntimeError):
            latency.check_service(node)
    node.get_node_names_and_namespaces.return_value = [owner]
    node.get_service_names_and_types_by_node.return_value = [('/cell/inspect', ['wrong'])]
    with pytest.raises(RuntimeError):
        latency.check_service(node)


def test_missed_target_saves_report_and_exits_unsuccessfully(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    (tmp_path/'bearing_ws/src/bearing_workcell').mkdir(parents=True)
    monkeypatch.setattr('sys.argv', ['latency'])
    monkeypatch.setattr(latency, 'usb_environment', lambda side: {})
    monkeypatch.setattr(latency, 'new_run', lambda *args: tmp_path)
    monkeypatch.setattr(latency, 'check_service', lambda node: None)
    clock = iter(n*.5 for n in range(62))
    monkeypatch.setattr(latency, 'monotonic', lambda: next(clock))
    ros, save = Mock(), Mock()
    monkeypatch.setattr(latency, 'rclpy', ros)
    monkeypatch.setattr(latency, 'dump', save)
    node = ros.create_node.return_value
    future = node.create_client.return_value.call_async.return_value
    future.result.return_value = Mock(step_ms=500, verdict='OK', part_type='608ZZ', fail_code='NONE')
    with pytest.raises(SystemExit, match='500 ms'):
        latency.main()
    report = save.call_args.args[1]
    assert len(report['calls']) == 30 and not report['summary']['within_target']
    node.destroy_node.assert_called_once()
    ros.try_shutdown.assert_called_once()
