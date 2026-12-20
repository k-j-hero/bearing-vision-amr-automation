"""Cross-check mock handover guards with the optional unmodified B slot manager."""
from pathlib import Path
from types import SimpleNamespace
from uuid import uuid4

import pytest


@pytest.fixture
def probe(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import batch_probe
    return batch_probe


def test_profile_obeys_limits_and_invalid_route_is_rejected(probe,monkeypatch):
    distance, v, ramp, total = probe.segment()
    assert v*ramp+v*(total-2*ramp) == pytest.approx(distance)
    assert v/ramp <= probe.CFG['safety_limits']['tb3_max_linear_acc']
    monkeypatch.setitem(probe.CFG['amr_waypoints'],'drop_off',[2.,1.,0.])
    with pytest.raises(ValueError):
        probe.segment()


def test_refuse_batches_when_stopped(probe):
    with pytest.raises(InterruptedError):
        probe.delay(.5, lambda: (_ for _ in ()).throw(InterruptedError()))


@pytest.mark.parametrize('change', [dict(batch_paused=True), dict(running=False), dict(estop_latched=True)])
def test_mock_dispatch_respects_batch_scope(probe, change):
    state = dict(paused=True, running=True, estop_latched=False, batch_paused=False)
    probe.require_batch_start(SimpleNamespace(**state))
    with pytest.raises(InterruptedError):
        probe.require_batch_start(SimpleNamespace(**{**state, **change}))
    del state['batch_paused']
    with pytest.raises(InterruptedError):
        probe.require_batch_start(SimpleNamespace(**state))


@pytest.mark.parametrize('failed,expected',[
    ('HANDOVER_LOAD','FULL_WAIT'),('LOAD_TO_AMR','HANDOVER_LOCKED'),
    ('HANDOVER_RETURN','ON_AMR'),('RETURN_TO_SLOT','RETURNING_LOCKED'),
    ('ESTOP','HANDOVER_LOCKED')])
def test_uncertain_transfer_never_clears_tray(probe,failed,expected,monkeypatch):
    api = pytest.importorskip('bearing_logistics_py.slot_mutex')
    capacity = probe.CFG['system']['tray_capacity']
    slots = api.SlotManager(tray_capacity=capacity)
    master = SimpleNamespace(_slots=slots, _corridor=api.CorridorMutex())
    for _ in range(capacity):
        slot,_idx = slots.acquire_loading_target()
        slots.complete_pocket_load(slot)
    monkeypatch.setattr(probe,'travel',lambda sign,guard: {})
    monkeypatch.setattr(probe,'delay',lambda seconds,guard: guard())
    calls, events, results = [], [], []
    logger = SimpleNamespace(log_event=lambda **kwargs: events.append(kwargs),
                             log_batch=lambda *args,**kw: results.append((args,kw)))

    def guard():
        if failed=='ESTOP' and 'LOAD_TO_AMR' in calls:
            raise InterruptedError('Mock stopped after request')

    def call(op,cmd,*args):
        calls.append(cmd)
        if cmd==failed:
            raise TimeoutError('COM_TIMEOUT')
        reply = dict(success=True,fail_code='NONE',goal_uuid=uuid4().hex)
        if op=='dock':
            return dict(reply, feedback=['APPROACH','MARKER_ALIGN','GUIDE_ENGAGE','SETTLE_CHECK'],
                        dock_pos_err_mm=0.,dock_yaw_err_deg=0., retries_used=0,
                        step_ms=probe.CFG['docking']['settle_ms'])
        assert master._corridor.locked_by=='DOBOT'
        return dict(reply,step_ms=1,feedback=['APPROACH_TRAY','GRASP_TRAY','TRANSFER','RELEASE_TRAY'])

    with pytest.raises((TimeoutError,InterruptedError)):
        probe.batch(master,logger,slot,'608ZZ',call,guard)
    assert slots.snapshot()[slot]['fsm']==expected
    assert slots.snapshot()[slot]['count']==capacity
    assert master._corridor.locked_by is None
    assert calls[-1]==('LOAD_TO_AMR' if failed=='ESTOP' else failed)
    assert len(results)==1 and results[0][0][1]=='NG'
    assert events[-1]['event']=='MOCK_ABORT' and events[-1]['fail_code']=='COM_TIMEOUT'
