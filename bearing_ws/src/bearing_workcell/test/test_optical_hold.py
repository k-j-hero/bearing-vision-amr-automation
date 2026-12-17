"""Check the hold observer offline, without starting a ROS graph."""
from datetime import datetime, timedelta
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest


@pytest.fixture
def tool(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import verify_optical_hold
    return verify_optical_hold


def test_only_one_failed_feed_permitted(tool):
    rows = [dict(event=name, run_id='test', fail_code='NONE', meta=dict(target_part_type=tool.PART))
            for name in tool.EXPECTED]
    rows[-1].update(state='ERROR', fail_code=tool.FAULT)
    assert not tool.check_events(rows[:-1], 'test')
    assert tool.check_events(rows, 'test')
    for extra in ('CONVEYOR_STEP_DONE', 'PICK_PLACE_START', 'OPERATOR_PAUSE', 'GLOBAL_ESTOP'):
        with pytest.raises(ValueError):
            tool.check_events(rows+[dict(rows[0], event=extra)], 'test')
    rows[-1]['fail_code'] = 'COM_TIMEOUT'
    with pytest.raises(ValueError):
        tool.check_events(rows, 'test')


@pytest.fixture
def stopped_trace(tool, tmp_path):
    from controller_log import COLUMNS, SCOPE

    base = datetime.fromisoformat('2026-12-15T10:00:00+09:00')
    jig = tool.CFG['system']['jig_ver']
    note = 'dev_test Gazebo'
    end = 2 + tool.timeout('inspect_service')

    def event(t, name, state, code='NONE', ms=0, **meta):
        return dict(event=name, state=state, fail_code=code, step_ms=ms, meta=meta,
                    run_id='test', mode='sim', exp_tag='dev_test', jig_ver=jig,
                    timestamp=(base+timedelta(seconds=t)).isoformat())

    rows = [
        event(0, 'WORK_ORDER_APPLIED', 'IDLE', target_part_type=tool.PART, tray_capacity=6),
        event(0, 'OPERATOR_START', 'IDLE', target_fsm='ALL', note=note),
        event(1, 'CONVEYOR_STEP_DONE', 'IDLE', ms=1000, target_slot='SLOT_A', pocket_idx=0),
        event(1, 'INSPECT_START', 'INSPECT'),
        event(2, 'INSPECT_FAILED', 'ERROR', tool.FAULT, ms=500, glare_pixel_ratio=0.),
        event(end, 'BATCH_ABORT', 'WAIT_TRAY', 'COM_TIMEOUT', reason=note, slot=None),
        event(end, 'GLOBAL_ESTOP', 'ERROR', 'COM_TIMEOUT', reason=note),
        event(end, 'BATCH_ABORT', 'WAIT_TRAY', 'COM_TIMEOUT', reason='NODE_SHUTDOWN', slot=None),
    ]
    (tmp_path/'runs.csv').write_text(','.join(COLUMNS)+'\n'+
        f"test,dev_test,{jig},sim,CYCLE,{tool.PART},NG,2000,0,0,,,,{tool.FAULT},{rows[4]['timestamp']}\n")

    def audit(events, *, newline=True, **scope):
        text = '\n'.join(map(json.dumps, events))
        (tmp_path/'events.jsonl').write_text(text+'\n' if newline else text)
        return tool.central(tmp_path, 'test', **scope)

    return rows, audit, SCOPE


def test_hold_requires_the_stop_sequence_for_its_controller(stopped_trace):
    rows, audit, scope = stopped_trace
    legacy = rows[:5]+[rows[6]]
    assert audit(legacy) == audit(rows, controller_scope=scope) == rows[4]
    with pytest.raises(ValueError):
        audit(rows)
    for invalid in (None, 'unrestricted', scope):
        with pytest.raises(ValueError):
            audit(legacy, controller_scope=invalid)
    for broken in (rows[:-1], rows[:5]+rows[6:], rows+[rows[-1]], rows[:5]+rows[5:][::-1]):
        with pytest.raises(ValueError):
            audit(broken, controller_scope=scope)
    with pytest.raises(ValueError):
        audit(rows, newline=False, controller_scope=scope)


@pytest.mark.parametrize('index,changes', [
    (5, dict(state='LOAD_ERROR')), (5, dict(meta={'reason': 'dev_test Gazebo', 'slot': 'SLOT_A'})),
    (5, dict(meta={'reason': 'UNRELATED', 'slot': None})), (6, dict(state='IDLE')),
    (6, dict(event='OPERATOR_RESUME')), (6, dict(meta={'reason': 'OPERATOR_ESTOP'})),
    (7, dict(meta={'reason': 'NODE_SHUTDOWN'})), (7, dict(step_ms=1)), (7, dict(fail_code='NONE')),
    (7, dict(run_id='other')), (7, dict(mode='real')), (7, dict(exp_tag='baseline_sim')),
    (7, dict(timestamp='2026-12-15T10:00:00+09:00')), (5, dict(timestamp='2026-12-15T10:00:02+09:00')),
])
def test_hold_rejects_activity_or_invalid_shutdown(stopped_trace, index, changes):
    rows, audit, scope = stopped_trace
    rows[index].update(changes)
    with pytest.raises(ValueError):
        audit(rows, controller_scope=scope)


def test_uninterrupted_stationary_observation(tool):
    samples = [dict(elapsed_s=t, xyz_m=tool.bearing_position(1), registers=[0, 0],
                    joints_rad=tool.BENCH['park_rad'], feedback_age_s=0., pending=0)
               for t in np.linspace(0., tool.timeout('inspect_service'), 61)]
    tool.check_window(samples)
    for shortened in (samples[:-1], samples[::60], []):
        with pytest.raises(ValueError):
            tool.check_window(shortened)
    for fault in (dict(registers=[1, 1]), dict(pending=1), dict(feedback_age_s=tool.timeout('modbus_io')),
                  dict(xyz_m=[0, 0, 0]), dict(joints_rad=[0]*6)):
        with pytest.raises(ValueError):
            tool.check_window([samples[0], dict(samples[1], **fault), *samples[2:]])


def test_fresh_equal_pixels_allowed_but_not_reused_stamp_or_bad_hash(tool, tmp_path, monkeypatch):
    from bearing_workcell import inspection
    from bearing_workcell.settings import resolution
    width, height = resolution(False)
    _, encoded = cv2.imencode('.png', np.zeros((height, width, 3), np.uint8))
    digest = sha256(encoded).hexdigest()
    result = dict(part_type=tool.PART, verdict='NONE', fail_code=tool.FAULT,
                  pick_x_m=0., pick_y_m=0., pick_z_m=0., glare_pixel_ratio=0.)

    def inspect(image, info, scores, trace):
        trace.update(hold_reason='focus_uncertain', marker_focus=2.)
        return SimpleNamespace(**result)

    monkeypatch.setattr(inspection, 'inspect', inspect)

    def frame(name, stamp):
        (tmp_path/name).write_bytes(encoded.tobytes())
        camera = dict(width=width, height=height, stamp_ns=stamp, frame_id='camera_d435i_optical_frame')
        return dict(camera=camera, result=result.copy(), source_file=name, sha256=digest,
                    hold_reason='focus_uncertain', marker_focus=2.)

    other = frame('alternate.png', 2)
    data = dict(frame('source.png', 1), alternate=other, recapture='unconfirmed',
                recapture_block='second_uncertain')
    args = tmp_path/'inspection.json', data, 0, 3
    tool.replay(*args)
    for part in (other, data):
        for obj, key, bad in ((part['camera'], 'stamp_ns', 2 if part is data else 1),
                              (part, 'sha256', '0'*64), (part['result'], 'pick_x_m', .01),
                              (part, 'hold_reason', 'surface_uncertain')):
            with monkeypatch.context() as patch:
                patch.setitem(obj, key, bad)
                with pytest.raises(ValueError):
                    tool.replay(*args)


def test_observe_stops_only_after_hold(monkeypatch, tool):
    from queue import Queue
    from threading import Condition
    from unittest.mock import Mock

    import pymodbus.client

    ticks = [0.]
    actions = SimpleNamespace(events=Queue())
    arm = SimpleNamespace(received=0., position=tool.BENCH['park_rad'], condition=Condition())

    def advance(seconds):
        ticks[0] += seconds
        arm.received = ticks[0]

    monkeypatch.setattr(tool, 'monotonic', lambda: ticks[0])
    monkeypatch.setattr(tool, 'sleep', advance)
    observed = []
    rows = [dict(event=name, run_id='test', fail_code='NONE', meta=dict(target_part_type=tool.PART))
            for name in tool.EXPECTED]
    rows[-1].update(state='ERROR', fail_code=tool.FAULT)
    team = SimpleNamespace(events=lambda folder: rows if ticks[0] else rows[:-1])
    trial = Mock(arm=arm)
    trial.pos.return_value = np.asarray(tool.bearing_position(1))
    client = Mock(spec=['connect', 'read_holding_registers', 'close'])
    client.read_holding_registers.return_value = SimpleNamespace(isError=lambda: False, registers=[0, 0])
    monkeypatch.setattr(pymodbus.client, 'ModbusTcpClient', Mock(return_value=client))

    samples = tool.observe(team, trial, actions, lambda op: observed.append((op, ticks[0])), 'ut', 'test')
    assert observed == [('START', 0.), ('ESTOP', ticks[0])]
    assert samples[-1]['elapsed_s'] >= tool.timeout('inspect_service')
    trial.capture.assert_called_once_with('held')
    client.close.assert_called_once()
    client.read_holding_registers.side_effect = OSError()
    with pytest.raises(TimeoutError, match='COM_TIMEOUT'):
        tool.feedback(client)
