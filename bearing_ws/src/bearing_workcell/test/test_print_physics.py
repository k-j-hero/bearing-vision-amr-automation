"""Check the headless experiment definitions without starting Gazebo in CI."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest


@pytest.fixture
def physics(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import print_physics
    return print_physics


def test_actual_and_taught_positions_are_distinct(physics):
    real, taught = physics.install(dx=.5, dy=-.5, dz=.5, yaw=.5, bore=22.95, ex=.15)
    assert len(taught) == 12
    for name, row in taught.items():
        assert real['pockets'][name]['x_mm'] == pytest.approx(row['x_mm']+.15)
        assert row['seat_z_mm'] == pytest.approx(12.6 if name.startswith('SLOT_A') else 11.6)
        assert row['bore_mm'] == 22.95
    assert len(list(physics.layouts())) == 31


def test_ode_fixture_and_dynamic_links(physics):
    world = ET.fromstring(physics.world(physics.install()[0], '608ZZ')).find('world')
    assert world.find('physics').get('type') == 'ode'
    assert world.find('physics/max_step_size').text == str(physics.DT)
    objects = {node.get('name'):node for node in world.findall('model')}
    assert sum(name.startswith('prior_') for name in objects) == 12
    assert len([k for k in objects if k.startswith('arm_')]) == 6
    for k, item in objects.items():
        if k.startswith('arm_'):
            assert item.findtext('link/kinematic') == 'true'
            assert item.findtext('static') == 'false'
    for k in ('tray_a','tray_b'):
        link = objects[k].find('link')
        assert link.find('collision[@name="handle_lip"]') is not None
        for i in range(6):
            assert link.find(f'collision[@name="seat_{i}"]') is not None
            assert link.find(f'collision[@name="rim_{i}_0"]') is not None
    assert objects['payload'].find('static') is None
    assert float(objects['payload'].findtext('link/inertial/mass')) == pytest.approx(.0129)
    assert not world.findall('.//plugin')


def test_contact_phases_do_not_hide_recontact(physics, tmp_path):
    from audit_print_physics import contacts
    job = dict(start=dict(close=2,lift=5,carry=8,open=12,withdraw=20),length=30,prior='prior_b_3')
    part = 'payload::body::part'
    finger = 'arm_fixed::link::section_0'
    seat = 'tray_b::body::seat_3'
    lines = [(1,part,'belt::body::tread'),(2,part,finger),(11,seat,part),(12,finger,part),
             (16,part,seat),(17,'tray_b::body::rim_3_1',part),(18,part,'tray_b::body::seat_4'),
             (20,part,finger),(21,'prior_b_1::body::prior',finger)]
    path = tmp_path/'sample.contacts'
    path.write_text(''.join(f'{i} {a} {b} 0.00001\n' for i,a,b in lines))
    events = contacts(path,job)
    assert set(events) == {'belt','grip','other_part_contact','opening','seat','rim',
                           'finger_return','arm_obstacle'}
    assert events['other_part_contact']['pairs'] == 2
    assert events['finger_return']['first'] == 20
    assert events['seat']['first'] == 16
    assert events['rim']['max_depth_mm'] == pytest.approx(.01)


def test_reject_unordered_or_nonfinite_contact(physics, tmp_path):
    from audit_print_physics import contacts
    path = tmp_path/'sample.contacts'
    for lines in ('2 a b 0\n1 b a 0\n','2 a b nan\n','100 a b 0\n'):
        path.write_text(lines)
        with pytest.raises(ValueError, match='Bad contact'):
            contacts(path,dict(start={},length=100,prior='prior_a_5'))


def test_hold_comparison_changes_time_only(physics):
    import numpy as np
    from compare_print_hold import HOLD, extend
    source = np.arange(9*7,dtype=float).reshape(9,7)
    job = dict(start=dict(lift=1,insert=3,open=5,withdraw=7),length=9)
    revised, cmd = extend(job,source)
    assert HOLD == 50 and revised['start'] == dict(lift=1,insert=3,hold=5,open=55,withdraw=57)
    np.testing.assert_array_equal(cmd[:5],source[:5])
    np.testing.assert_array_equal(cmd[5:55],np.repeat(source[4:5],50,axis=0))
    np.testing.assert_array_equal(cmd[55:],source[5:])
    assert job['length'] == 9
    with pytest.raises(ValueError, match='already present'):
        extend(revised, cmd)


def test_release_in_ordinary_gazebo_job(physics, tmp_path):
    import numpy as np
    from bearing_workcell.tray_policy import HOLD_MS, MAX_XY_ERROR_MM
    from print_routes import grasp, NOMINAL
    actual, taught = physics.install(ex=MAX_XY_ERROR_MM)
    hold, bias, _, _ = grasp(NOMINAL['608ZZ'], 6.9)
    case = physics.retarget(dict(pocket='SLOT_A/0', spec='608ZZ', target_mm=None,
                                 hold_rad=hold, bias_mm=bias), taught)
    from unittest.mock import patch
    with patch('print_physics.dump') as store:
        fields = physics.write_job(tmp_path,0,case,actual).split()
    report = store.call_args.args[1]
    start = report['start']['hold']
    release = report['start']['open']
    assert int(fields[4]) == release == start+50
    assert (release-start)*physics.DT*1000 == HOLD_MS == 50
    command = np.fromfile(tmp_path/'0.fk').reshape(report['length'],-1)
    assert np.all(command[start:release] == command[start-1])
    assert not np.all(command[release] == command[start-1])
    residuals = [row for name,row,*_ in physics.layouts() if name.startswith('residual')]
    assert len(residuals) == 4
    assert all(np.hypot(row['ex'],row['ey']) == MAX_XY_ERROR_MM == .3 for row in residuals)


def test_boundary_stress_keeps_same_taught_centres(physics):
    import math
    from bearing_workcell.tray_policy import MAX_XY_ERROR_MM
    layouts = {name: (offsets, ticks, shift) for name, offsets, ticks, shift
               in physics.layouts(with_boundary=True)}
    assert len(layouts) == 39
    for i in range(8):
        small, ticks, shift = layouts[f'mixed{i}']
        large, rounded, extra = layouts[f'boundary{i}']
        assert rounded and ticks and extra == shift == 0.
        actual, taught = physics.install(**large)
        assert taught == physics.install(**small)[1]
        assert actual['pockets'] != taught
        assert large['bore'] == 22.95
        assert math.hypot(large['ex'], large['ey']) == pytest.approx(MAX_XY_ERROR_MM)
        for k in ('ex', 'ey'):
            assert large[k] == pytest.approx(2*small[k])


@pytest.mark.parametrize('layout,pocket', [
    ('boundary0', 'SLOT_A/1'), ('boundary3', 'SLOT_B/1'), ('boundary6', 'SLOT_B/3')])
def test_synchronized_pitch_through_release(physics, layout, pocket):
    import numpy as np
    from bearing_workcell.field_arm import _TICK
    from bearing_workcell.tray_policy import MAX_XY_ERROR_MM
    from check_route_transfer import path
    from print_arm import _samples
    from print_routes import NOMINAL, grasp
    offsets = next(o for n, o, *_ in physics.layouts(with_boundary=True) if n == layout)
    taught = physics.install(**offsets)[1]
    diameter = NOMINAL['608ZZ']
    _, bias, *_ = grasp(diameter, 6.9)
    case = physics.retarget(dict(pocket=pocket, spec='608ZZ', target_mm=None), taught)
    phases, q = _samples(case['path'], physics.DT, tick_diameter=diameter)
    start, release, withdraw, end = (phases.index(k) for k in ('insert', 'open', 'withdraw', 'raise'))
    ticks = np.rint(q/_TICK)
    np.testing.assert_allclose(q, ticks*_TICK)
    assert np.abs(np.diff(ticks[start-1:end+1], axis=0)).max() <= 1
    stroke = ticks[start:end]
    assert np.ptp(stroke[:, 1:4].sum(axis=1)) == 0
    assert np.max(np.abs(np.diff(stroke, axis=0))) == 1
    np.testing.assert_array_equal(ticks[release-1], ticks[release])
    np.testing.assert_array_equal(ticks[withdraw-1], ticks[withdraw])
    for lo, hi, direction in ((start, release, 1), (withdraw, end, -1)):
        delta = np.diff(ticks[lo:hi, 1:4], axis=0)
        assert np.all(direction*delta*[1, 1, -1] >= 0)
    tcp, rot = path(q[start:release], rotation=True)
    center = tcp*1000-rot[:, :, 0]*bias
    assert np.all(np.diff(center[:, 2]) <= 0)
    radial = np.linalg.norm(center[:, :2]-case['target_mm'][:2], axis=1)
    assert radial.max()+MAX_XY_ERROR_MM < (offsets['bore']-diameter)/2


def test_other_bearings_and_transport_keep_original_ticks(physics):
    import numpy as np
    from bearing_workcell.field_arm import _TICK
    from print_routes import NOMINAL, print_ticks
    sample = np.array([[.1, .11, .3, .4, .5, .1], [.1, .15, .31, .32, .5, .1]])
    expected = np.rint(sample/_TICK)*_TICK
    for spec in ('606ZZ', '607ZZ'):
        np.testing.assert_array_equal(print_ticks(sample, 'insert', NOMINAL[spec]), expected)
    np.testing.assert_array_equal(print_ticks(sample, 'carry', NOMINAL['608ZZ']), expected)
    with pytest.raises(ValueError, match='Non-monotone'):
        print_ticks(sample[::-1], 'insert', NOMINAL['608ZZ'])


def test_insertion_envelope_detects_transient_excursion_and_tilt(physics):
    import numpy as np
    from audit_print_physics import insertion_envelope
    site = dict(x_mm=0., y_mm=0., rim_z_mm=18., bore_mm=22.95)
    xyz = np.array([[2., 0., 26.], [.54, 0., 21.], [0., 0., 19.]])
    axis = np.ones(3)
    assert insertion_envelope(xyz[:1], axis[:1], site, .0219, .0069) == (None, None)
    worst, margin = insertion_envelope(xyz, axis, site, .0219, .0069)
    assert worst == .54 and margin < 0
    xyz[1, 0] = .5
    assert insertion_envelope(xyz, axis, site, .0219, .0069)[1] > 0
    axis[1] = np.cos(.01)
    assert insertion_envelope(xyz, axis, site, .0219, .0069)[1] < 0


def test_complete_stress_matrix_and_blind_commands(physics):
    from audit_print_physics import check_matrix
    rows = [dict(layout=name, spec=spec, pocket=key, fk_sha256=f'{spec}-{key}')
            for name, *_ in physics.layouts(with_boundary=True)
            for spec in physics.BENCH['bearings']
            for key in physics.reference()
            if name not in ('miss', 'blocked') or (spec == '608ZZ' and key == 'SLOT_A/0')]
    assert len(rows) == 1334
    check_matrix({'all': rows})
    with pytest.raises(ValueError, match='Incomplete'):
        check_matrix({'all': rows[1:]})
    with pytest.raises(ValueError, match='Duplicate'):
        check_matrix({'all': rows+[rows[0]]})
    next(r for r in rows if r['layout'] == 'boundary0')['fk_sha256'] = 'altered'
    with pytest.raises(ValueError, match='Physical residual'):
        check_matrix({'all': rows})
