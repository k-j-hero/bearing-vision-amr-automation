"""Checks for the optional controller trial. No B packages or devices required."""
from copy import deepcopy
from pathlib import Path
from queue import Queue
from types import SimpleNamespace
from uuid import uuid4

import pytest
import yaml

from bearing_workcell.settings import CFG, timeout


@pytest.fixture(scope='module')
def tools():
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
        import verify_team_hil
        import team_test_operator
        import audit_team_hil
        yield SimpleNamespace(trial=verify_team_hil, operator=team_test_operator, audit=audit_team_hil)


def test_controller_profile_is_private_and_does_not_change_frozen_values(tools, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    folder = tmp_path/'logs/dev/test'
    folder.mkdir(parents=True)
    original = deepcopy(CFG)
    private = yaml.safe_load(tools.operator.profile(folder).read_text())
    assert private['network']['conveyor_modbus_host'] == 'localhost'
    assert private['system']['log_dir'] == str(folder/'central')
    assert CFG == original
    with pytest.raises(FileExistsError):
        tools.operator.profile(folder)
    with pytest.raises(ValueError):
        tools.operator.profile(tmp_path/'logs/exp/unsafe')
    monkeypatch.setitem(CFG['system'], 'mode', 'real')
    with pytest.raises(ValueError):
        tools.operator.profile(folder)


@pytest.mark.parametrize('bad', ['repeat', 'expired', 'interrupt', 'invalid'])
def test_first_goal_binds_controller_id_then_refuses_stale_execution(tools, bad):
    actions = SimpleNamespace(events=Queue(), ticket=None)
    ticket = uuid4().hex
    msg = dict(event='execute', ticket=ticket, remaining_s=timeout('pick_place_action'))
    actions.events.put(msg)
    assert tools.trial.next_request(actions, [], None, 0) == msg and actions.ticket == ticket
    again = dict(msg, ticket=uuid4().hex)
    again.update({'repeat':dict(ticket=ticket), 'expired':dict(remaining_s=0.),
                  'interrupt':dict(event='interrupt'), 'invalid':dict(ticket='bad')}[bad])
    actions.events.put(again)
    with pytest.raises((RuntimeError, ValueError)):
        tools.trial.next_request(actions, [dict(action=dict(goal_uuid=ticket))], None, 0)
    assert actions.ticket == ticket


@pytest.mark.parametrize('wrong', ['quality', 'pocket', 'order', 'summary', 'position', 'time', 'repeat'])
def test_wrong_size_routes_to_ng_without_relabeling_the_inspection(tools, wrong):
    from bearing_interfaces.action import PickPlace
    from bearing_workcell.hil_action import part_height
    x,y,z = CFG['workspace_offsets_m']['conveyor_pick_zone']
    goal = PickPlace.Goal(part_type='607ZZ', verdict='NG', target_slot='NG_ZONE', pocket_idx=-1,
                          pick_mode='DETERMINISTIC', pick_x_m=x, pick_y_m=y, pick_z_m=z+part_height('607ZZ'))
    spec = ('608ZZ','SLOT_A',-1,'607ZZ',False)
    def row(event, ms=0, **meta):
        return dict(event=event, run_id='r', fail_code='NONE', meta=meta, step_ms=ms)

    events = [
        row('CONVEYOR_STEP_DONE', 2500, target_slot='SLOT_A', pocket_idx=1),
        row('INSPECT_START'),
        row('INSPECT_DONE', 185, part_type='607ZZ', verdict='OK', glare_pixel_ratio=0.,
            pick_xyz=[goal.pick_x_m, goal.pick_y_m, goal.pick_z_m]),
        row('PICK_PLACE_START', target_slot='NG_ZONE', pocket_idx=-1),
        dict(row('ACTION_MOVE_PLACE'), state='PLACE_NG'), row('CYCLE_COMPLETE', 11000)]
    elapsed, response = tools.trial.inspection(events, 'r', goal, spec)
    assert response['verdict']=='OK' and elapsed==2500
    cycle = dict(response=response, part='607ZZ', slot='NG_ZONE', pocket=-1, feed_ms=elapsed, serial=3,
                 run_id='r', action=dict(step_ms=11000,place_err_mm=.0041))
    logged = dict(record_type='CYCLE', run_id='r', part_type='607ZZ', verdict='NG', fail_code='NONE',
                  place_err_mm='0.004', total_ms='14000')
    tools.audit.compare_cycle(cycle,logged,events)
    if wrong=='quality':
        events[2]['meta']['verdict']='NG'
    elif wrong=='pocket':
        events[3]['meta']['pocket_idx']=0
    elif wrong=='order':
        events[2]['run_id']='unexpected'
    elif wrong=='summary':
        logged['verdict']='OK'
    elif wrong=='position':
        events[2]['meta']['pick_xyz'][0] += .01
    elif wrong=='time':
        events[-1]['step_ms']+=1
    else:
        events.append(events[-1])
    with pytest.raises(ValueError):
        tools.audit.compare_cycle(cycle,logged,events)


def test_inspection_hold_is_reported_before_transport_timeout(tools, monkeypatch):
    failure = dict(state='ERROR', event='INSPECT_FAILED', fail_code='VIS_GLARE_FAIL')
    monkeypatch.setattr(tools.trial, 'events', lambda _: [failure])
    actions = SimpleNamespace(events=Queue(), ticket=None)
    with pytest.raises(RuntimeError, match='VIS_GLARE_FAIL: INSPECT_FAILED'):
        tools.trial.next_request(actions, [], None, 0)
    assert actions.ticket is None
