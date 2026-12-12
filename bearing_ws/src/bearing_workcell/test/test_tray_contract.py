"""Freeze the shared layout and keep the independent suction fixture separate."""
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from bearing_workcell import dobot_hil
from bearing_workcell.fixture import world
from bearing_workcell.handoff_fixture import verify_suction_datums
from bearing_workcell.settings import OFFSETS
from bearing_workcell.tray import T, TrayProfile, pockets


@pytest.mark.parametrize('profile,dx,dy,slot_mm,deck_mm', [
    (TrayProfile.TEAM, 32, 32, 210, 230),
    (TrayProfile.SUCTION, 36, 58, 198, 218),
])
def test_pocket_order_and_contact_heights(profile, dx, dy, slot_mm, deck_mm):
    grid = np.array(profile.pockets())*1000
    np.testing.assert_allclose(grid, [(x, y) for y in (-dy/2, dy/2) for x in (-dx, 0, dx)])
    assert profile.pockets() == pockets(profile is TrayProfile.SUCTION)
    for slot in ('slot_a_origin', 'slot_b_origin'):
        support = OFFSETS['table_height_abs'] + OFFSETS[slot][2]
        assert (support + profile.contact_m)*1000 == pytest.approx(slot_mm)
    assert (dobot_hil.DECK[2] + profile.contact_m)*1000 == pytest.approx(deck_mm)


def test_profile_selection_does_not_treat_reference_as_truthy_suction(monkeypatch):
    with pytest.raises(ValueError):
        pockets('reference')
    monkeypatch.setitem(T, 'suction_row_pitch_m', .032)
    with pytest.raises(ValueError, match='Suction pad'):
        TrayProfile.SUCTION.pockets()
    monkeypatch.setitem(T, 'height_m', T['handle_contact_m'])
    with pytest.raises(ValueError, match='handle'):
        _ = TrayProfile.SUCTION.contact_m


@pytest.mark.parametrize('options', [
    dict(route_fixture=True, suction=True),
    dict(route_fixture=True, suction=False, loaded=True),
    dict(route_fixture=True, suction=False, trial_count=6),
    dict(trial_count=6, suction=False),
])
def test_incompatible_tray_modes_stop_before_generating_a_world(tmp_path, options):
    with pytest.raises(ValueError, match='tray:='):
        world(False, tmp_path, '608ZZ', **options)
    assert not list(tmp_path.iterdir())


@pytest.fixture
def moving_tray(tmp_path):
    scene = ET.fromstring(world(False, tmp_path, '608ZZ', trial_count=6))
    model = scene.find("world/model[@name='trial_slot_a']")
    origin = np.fromstring(model.findtext('pose'), sep=' ')[:3]
    positions = {'trial_slot_a': origin}
    for link in model.findall('link'):
        if link.get('name') != 'plate':
            local = np.fromstring(link.findtext('pose'), sep=' ')[:3]
            positions['trial_slot_a::'+link.get('name')] = origin + local
    return positions


def test_generated_suction_tray_exposes_complete_matching_datums(moving_tray):
    verify_suction_datums(moving_tray.__getitem__, dobot_hil.SLOT)


@pytest.mark.parametrize('datum', ['pad', 'pocket_5'])
def test_mixed_geometry_blocks_handover_before_a_goal_is_sent(moving_tray, datum, monkeypatch, tmp_path):
    pos = moving_tray['trial_slot_a::'+datum]
    if datum == 'pad':
        pos[2] = dobot_hil.SLOT[2] + TrayProfile.TEAM.contact_m
    else:
        pos[:2] = dobot_hil.SLOT[:2] + TrayProfile.TEAM.pockets()[5]
    trial = Mock(trace=tmp_path)
    trial.pos.side_effect = lambda name: moving_tray.get(name, np.zeros(3))
    trial.verify_frame.return_value = (None, {})
    monkeypatch.setattr(dobot_hil.cv2, 'imwrite', lambda *args: True)
    handover = object.__new__(dobot_hil.DobotHIL)
    handover.trial = trial
    handover.client = Mock()
    with pytest.raises(RuntimeError, match=datum):
        handover.handoff()
    handover.client.send_goal_async.assert_not_called()
    trial.join.assert_not_called()


def test_team_action_server_blocks_test_fixture_before_spawn():
    trial = Mock(guarded=True)
    trial.node.get_service_names_and_types.return_value = [(dobot_hil.ACTION+'/_action/send_goal', [])]
    with pytest.raises(RuntimeError, match='already exists'):
        dobot_hil.DobotHIL(trial)
    trial.call.assert_not_called()
    trial.node.create_publisher.assert_not_called()


@pytest.mark.parametrize('slot', ['SLOT_A', 'SLOT_B'])
def test_fixed_grid_rejects_displaced_or_rotated_origin(slot):
    from gazebo_msgs.srv import GetEntityState
    from bearing_workcell.pick_action import PickFailure
    from bearing_workcell.route_action import RouteTrial

    trial = object.__new__(RouteTrial)
    response = GetEntityState.Response(success=True)
    trial.call = Mock(return_value=response)
    pose = response.state.pose
    pos = pose.position
    pos.x, pos.y, pos.z = OFFSETS[slot.lower() + '_origin']
    pos.z += OFFSETS['table_height_abs']
    pose.orientation.w = 1.
    trial.verify_grid(slot)
    assert trial.call.call_args.args[1].name == 'route_'+slot.lower()+'_origin'
    pos.x += .001
    with pytest.raises(PickFailure):
        trial.verify_grid(slot)
    pos.x -= .001
    pose.orientation.z, pose.orientation.w = 1., 0.
    with pytest.raises(PickFailure):
        trial.verify_grid(slot)
    pose.orientation.z = 0.
    with pytest.raises(PickFailure):
        trial.verify_grid(slot)
