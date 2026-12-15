"""Freeze the team datums for the open print, both fixtures and the virtual handoff."""
from unittest.mock import Mock
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import numpy as np
import pytest

from bearing_workcell import dobot_hil
from bearing_workcell.fixture import world
from bearing_workcell.handoff_fixture import verify_team_datums
from bearing_workcell.settings import BENCH, OFFSETS
from bearing_workcell.tray import T, TrayProfile, pockets, save_3mf, save_tray


@pytest.mark.parametrize('part,clearance,exposed', [
    ('608ZZ', .55, 1.), ('607ZZ', 2.05, 0.), ('606ZZ', 3., 0.),
])
def test_measured_fit_in_mm(part, clearance, exposed):
    _, od, thickness, _ = BENCH['bearings'][part]
    assert T['pocket_diameter_m']*1000 == pytest.approx(23.)
    assert 5.5 <= T['collar_height_m']*1000 <= 6.
    assert (T['pocket_diameter_m']-od)*500 == pytest.approx(clearance)
    assert (thickness-T['collar_height_m'])*1000 == pytest.approx(exposed)


@pytest.mark.parametrize('coupon', [False, True])
def test_printed_pocket_bore_depth_and_top_chamfer(tmp_path, coupon):
    stl, mf = tmp_path/'tray.stl', tmp_path/'tray.3mf'
    save_tray(stl, print_mm=True, coupon=coupon)
    save_3mf(mf, coupon=coupon)
    faces = np.fromfile(stl, offset=84, dtype=[('normal','<f4',3), ('xyz','<f4',(3,3)), ('id','<u2')])
    with ZipFile(mf) as archive:
        model = ET.fromstring(archive.read('3D/3dmodel.model'))
    assert model.get('unit') == 'millimeter'
    points = np.array([[float(v.get(k)) for k in 'xyz'] for v in model.iterfind('.//{*}vertex')])
    indices = [[int(t.get(k)) for k in ('v1','v2','v3')] for t in model.iterfind('.//{*}triangle')]
    np.testing.assert_allclose(faces['xyz'], points[np.array(indices)], atol=1e-5)
    np.testing.assert_allclose(np.ptp(points, axis=0), (38 if coupon else 125, 90, 8.3))
    for x, y in pockets():
        if coupon and x:
            continue
        relative = points[:, :2] - np.array([x, y])*1000
        radius = np.linalg.norm(relative, axis=1)
        ring = radius < 13.31
        # The 1 mm entry chamfer widens the mouth, not the 23 mm bore.
        assert np.min(np.abs(relative[ring, 1])) == pytest.approx(7.)
        assert np.min(radius[ring]) == pytest.approx(11.5, abs=1e-5)
        floor = np.min(points[ring, 2])
        rim = np.max(points[ring, 2])
        assert floor == pytest.approx(2.4)
        assert rim-floor == pytest.approx(5.9)
        assert np.min(radius[ring & (points[:, 2] == rim)]) == pytest.approx(12.5, abs=1e-5)


@pytest.mark.parametrize('options', [
    dict(suction=False, route_fixture=True), dict(suction=False),
    dict(suction=True, trial_count=6), dict(suction=True, loaded=True),
])
def test_all_gazebo_pockets_share_depth_and_finger_clearance(tmp_path, options):
    scene = ET.fromstring(world(False, tmp_path, '608ZZ', **options))
    assert not any(c.get('name').endswith(('_pad', 'suction')) for c in scene.iter('collision'))
    for frame in scene.iterfind(".//link[@name='pad']"):
        assert frame.find('collision') is None and frame.find('visual') is None
    profile = TrayProfile.SUCTION if options['suction'] else TrayProfile.TEAM
    for slot in ('slot_a_origin', 'slot_b_origin'):
        moving = options.get('trial_count') and slot == 'slot_a_origin'
        model = 'trial_slot_a' if moving else 'route_'+slot if options.get('route_fixture') else 'test_cell'
        link = scene.find(f"world/model[@name='{model}']/link")
        x, y, z = OFFSETS[slot] if model == 'test_cell' else (0., 0., 0.)
        floor = z + T['floor_m'] + (OFFSETS['table_height_abs'] if model == 'test_cell' else 0.)
        prefix = slot+'_' if model == 'test_cell' else ''
        for i, (dx, dy) in enumerate(profile.pockets()):
            for j in range(12):
                wall = link.find(f"collision[@name='{prefix}guide_{i}_{j}']")
                u, v, w, _, _, yaw = np.fromstring(wall.findtext('pose'), sep=' ')
                width, span, height = np.fromstring(wall.findtext('geometry/box/size'), sep=' ')
                assert height == pytest.approx(T['collar_height_m'])
                assert w-height/2 == pytest.approx(floor)
                assert np.hypot(u-x-dx, v-y-dy)-width/2 == pytest.approx(T['pocket_diameter_m']/2)
                corner = (width*abs(np.sin(yaw)) + span*abs(np.cos(yaw)))/2
                assert abs(v-y-dy)-corner >= T['slot_width_m']/2 - 1e-12


@pytest.mark.parametrize('profile', list(TrayProfile))
def test_pocket_order_and_contact_heights(profile):
    grid = np.array(profile.pockets())*1000
    np.testing.assert_allclose(grid, [(x, y) for y in (-16, 16) for x in (-32, 0, 32)])
    assert profile.pockets() == pockets(profile is TrayProfile.SUCTION) == pockets()
    for slot in ('slot_a_origin', 'slot_b_origin'):
        support = OFFSETS['table_height_abs'] + OFFSETS[slot][2]
        assert (support + profile.contact_m)*1000 == pytest.approx(210)
    assert (dobot_hil.DECK[2] + profile.contact_m)*1000 == pytest.approx(230)


@pytest.mark.parametrize('slot,dy', [('slot_a_origin', -70), ('slot_b_origin', 70)])
@pytest.mark.parametrize('returning', [False, True])
def test_team_dobot_waypoints_match_both_directions(slot, dy, returning):
    # Part B uses local X/Y but absolute Z in its default waypoint table.
    source, dest = dobot_hil.TABLE + OFFSETS[slot], dobot_hil.DECK
    expected = [(195, dy, z) for z in (250, 210, 250)] + [
        (-30, 245, z) for z in (270, 230, 270)]
    if returning:
        source, dest, expected = dest, source, expected[::-1]
    targets = np.array(dobot_hil.handover_targets(source, dest))
    np.testing.assert_allclose((targets - [*dobot_hil.MOUNT[:2], 0])*1000, expected)
    for target in targets:
        dobot_hil.solve(target)


def test_profile_selection_does_not_treat_reference_as_truthy_suction(monkeypatch):
    with pytest.raises(ValueError):
        pockets('reference')
    for key, value in [('suction_col_pitch_m', .036), ('suction_row_pitch_m', .058),
                       ('pad_diameter_m', .028)]:
        with monkeypatch.context() as patch:
            patch.setitem(T, key, value)
            with pytest.raises(ValueError, match='Legacy'):
                pockets()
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


def test_generated_team_tray_exposes_complete_matching_datums(moving_tray):
    verify_team_datums(moving_tray.__getitem__, dobot_hil.SLOT)


@pytest.mark.parametrize('datum', ['pad', 'pocket_5'])
def test_mixed_geometry_blocks_handover_before_a_goal_is_sent(moving_tray, datum, monkeypatch, tmp_path):
    pos = moving_tray['trial_slot_a::'+datum]
    if datum == 'pad':
        pos[2] = dobot_hil.SLOT[2] + .018  # old fixed pad
    else:
        pos[:2] = dobot_hil.SLOT[:2] + [.036, .029]  # old 36 x 58 grid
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
