"""Requires a deliberate localhost ROS environment and the optional B overlay."""
import os
from pathlib import Path
from time import monotonic
from uuid import UUID

import pytest


@pytest.fixture
def batch(monkeypatch):
    if (os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('CYCLONEDDS_URI')
            or os.getenv('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp'):
        pytest.skip('Requires loopback CycloneDDS')
    ros = pytest.importorskip('rclpy')
    pytest.importorskip('bearing_logistics.action')
    pytest.importorskip('bearing_interfaces.action')
    if ros.ok():
        pytest.skip('Needs an isolated rclpy context')
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import batch_actions
    return batch_actions


def test_loopback_tray_cycle(batch):
    d = batch.CFG['docking']
    ids = set()
    with batch.BatchActions() as actions:
        for station, command in [('HANDOVER_LOAD', 'LOAD_TO_AMR'), ('HANDOVER_RETURN', 'RETURN_TO_SLOT')]:
            result = actions.dock(station)
            assert result['success'] and result['fail_code'] == 'NONE'
            assert result['step_ms'] >= d['settle_ms']
            assert result['dock_pos_err_mm'] <= d['dock_pos_tol_mm']
            assert result['dock_yaw_err_deg'] <= d['dock_yaw_tol_deg']
            assert 0 < result['retries_used'] <= d['dock_max_retries']
            assert result['feedback'] == list(batch.STAGES)
            ids.add(UUID(hex=result['goal_uuid']))
            move = actions.transfer(command, 'SLOT_B')
            assert move['success'] and move['fail_code'] == 'NONE'
            assert move['feedback'] == list(batch.PHASES)
            ids.add(UUID(hex=move['goal_uuid']))
    assert len(ids) == 4
    assert not actions.worker.is_alive() and not batch.rclpy.ok()


def test_marker_does_not_converge(batch, monkeypatch):
    with batch.BatchActions() as actions:
        monkeypatch.setattr(actions, '_correct', lambda error: error)
        result = actions.dock('HANDOVER_LOAD')
        assert not result['success'] and result['fail_code'] == 'DOCK_TOL_EXCEED'
        assert result['retries_used'] == batch.CFG['docking']['dock_max_retries']
        assert result['dock_pos_err_mm'] > batch.CFG['docking']['dock_pos_tol_mm']


def test_reject_invalid_targets(batch, monkeypatch):
    with batch.BatchActions() as actions:
        with pytest.raises(ValueError):
            actions.transfer('LOAD_TO_AMR', 'NG_ZONE')
        with pytest.raises(ValueError):
            actions.dock('INVALID')
        monkeypatch.setitem(batch.OFFSETS, 'slot_a_origin', [9., 0., 0.])
        result = actions.transfer('LOAD_TO_AMR', 'SLOT_A')
        assert not result['success'] and result['fail_code'] == 'JIG_GRASP_FAIL'
        assert not result['feedback']


@pytest.mark.parametrize('stop', [True, False])
def test_abort_during_settle(batch, monkeypatch, stop):
    with batch.BatchActions(stopped=lambda: stop and monotonic() > deadline) as actions:
        if not stop:
            monkeypatch.setitem(batch.CFG['timeouts_ms'], 'docking_action', 150)
        deadline = monotonic() + .15
        with pytest.raises(InterruptedError if stop else TimeoutError,
                           match='stopped' if stop else 'COM_TIMEOUT'):
            actions.dock('HANDOVER_RETURN')
        assert actions.halt.is_set()
    assert not actions.worker.is_alive() and not batch.rclpy.ok()


def test_no_nonlocal_or_real_profile(batch, monkeypatch):
    monkeypatch.setitem(batch.CFG['system'], 'mode', 'real')
    with pytest.raises(RuntimeError):
        batch.BatchActions()
    monkeypatch.setitem(batch.CFG['system'], 'mode', 'sim')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')
    with pytest.raises(RuntimeError):
        batch.BatchActions()
    assert not batch.rclpy.ok()
