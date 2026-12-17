"""Exercise the simulation boundary and the SSH exit paths without a board."""
from pathlib import Path
import socket
import subprocess
from unittest.mock import Mock

import pytest

from bearing_workcell import hil, hil_action, jetson
from bearing_workcell.hil_plan import JetsonPlanner
from bearing_workcell.settings import CFG, timeout


@pytest.mark.parametrize('service', ['vision', 'armed', 'controller'])
def test_simulated_endpoints_refuse_real_before_ros_or_usb(monkeypatch, service):
    monkeypatch.setitem(CFG['system'], 'mode', 'real')
    monkeypatch.setattr(hil.rclpy, 'init', lambda: pytest.fail('ROS initialized'))
    monkeypatch.setattr(jetson, 'usb_environment', lambda _: pytest.fail('Network selected'))
    with pytest.raises(RuntimeError, match='sim or mock'):
        if service == 'vision':
            jetson.main(['--serve-sim'])
        else:
            hil_action.board_server(routes=True, ros_master=service == 'controller')


@pytest.mark.parametrize('worker', ['planner', 'actions'])
@pytest.mark.parametrize('status', ['clean', 'nonzero', 'hung'])
def test_worker_exit_is_part_of_trial_result(worker, status, tmp_path):
    task = JetsonPlanner(tmp_path/'master') if worker == 'planner' else hil_action.JetsonActions(Mock())
    task.process = Mock()
    task.reader = Mock()
    task.reader.is_alive.return_value = False
    task.process.wait.side_effect = dict(clean=[0], nonzero=[255],
                                         hung=[subprocess.TimeoutExpired('ssh', 3), -9])[status]
    if status == 'clean':
        task.__exit__(None, None, None)
    else:
        with pytest.raises(TimeoutError if status == 'hung' else RuntimeError):
            task.__exit__(None, None, None)
    assert task.process.wait.call_count == (2 if status == 'hung' else 1)
    assert task.process.kill.called == (status == 'hung')
    task.process.wait.assert_called_with(timeout=timeout('inspect_service'))


def test_failed_trial_keeps_original_error_on_ssh_failure():
    worker = Mock()
    worker.wait.side_effect = [subprocess.TimeoutExpired('ssh', 3), -9]
    hil.finish_worker(worker, 'planner', check=False)
    worker.kill.assert_called_once()
    assert worker.wait.call_count == 2


def test_usb_stop_does_not_report_success_on_forced_close(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import verify_usb_stop

    process = Mock()
    process.wait.side_effect = [subprocess.TimeoutExpired('ssh', 3), -9]

    def fake_ssh(command, stdin, stdout):
        from contextlib import nullcontext
        stdout.sendall(b'{"event":"ready","server":"' + hil_action.SERVER.encode()
                       + b'","ros_master":true,"device":"Jetson"}\n')
        return nullcontext(process)

    monkeypatch.setattr(verify_usb_stop.subprocess, 'Popen', fake_ssh)
    with socket.socket(socket.AF_UNIX) as master:
        path = tmp_path/'master'
        master.bind(str(path))
        with pytest.raises(TimeoutError, match='COM_TIMEOUT'):
            with verify_usb_stop.board(path):
                pass
    process.kill.assert_called_once()
    assert process.wait.call_count == 2
