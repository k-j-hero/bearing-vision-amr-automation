"""Part A stationary surrogate dimensions, free release and delayed drift."""
from math import pi
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from bearing_workcell.dobot_hil import deck_model
from bearing_workcell.settings import BENCH


def test_support_contact_and_clear_opening():
    deck = ET.fromstring(deck_model()).find('model')
    assert deck.findtext('static') == 'true'
    assert not deck.findall('joint')
    link = deck.find('link')
    floor = link.find("collision[@name='deck']")
    assert np.fromstring(floor.findtext('pose'), sep=' ')[2] == pytest.approx(-.003)
    assert np.fromstring(floor.findtext('geometry/box/size'), sep=' ')[2] == pytest.approx(.006)
    ode = floor.find('surface/contact/ode')
    assert float(ode.findtext('kp')) == 1e6
    assert float(ode.findtext('kd')) == 10.
    assert not link.findall('.//friction')
    for axis, half in enumerate((.064, .0465)):
        for sign in (-1, 1):
            for suffix in ('', '_entry'):
                obj = link.find(f"collision[@name='rail_{axis}_{sign}{suffix}']")
                size = np.fromstring(obj.findtext('geometry/box/size'), sep=' ')
                pose = np.fromstring(obj.findtext('pose'), sep=' ')
                pitch = pose[4]
                assert pitch == pytest.approx(pi/4 if suffix else 0.)
                assert pose[5] == pytest.approx(axis*pi/2)
                radius = (size[0]*np.cos(pitch) + size[2]*np.sin(pitch))/2
                assert sign*pose[axis] - radius == pytest.approx(half)
                if suffix:
                    assert pose[2] + radius == pytest.approx(.012)
                else:
                    assert pose[2] - size[2]/2 == pytest.approx(0.)


@pytest.mark.parametrize('key,value', [
    ('opening_m', [.125, .093]), ('opening_m', [.128, .099]),
    ('bevel_m', .008), ('support_kp', float('nan')), ('support_kd', 0.),
])
def test_invalid_deck_parameters_rejected(monkeypatch, key, value):
    monkeypatch.setitem(BENCH['deck_fixture'], key, value)
    with pytest.raises(ValueError, match='deck'):
        deck_model()


@pytest.mark.parametrize('fault', ['none', 'delayed', 'part', 'radial', 'raised', 'restart', 'clock_jump'])
def test_post_action_observer_checks_peak_and_relative_positions(monkeypatch, fault):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import check_deck_hold as hold
    from unittest.mock import Mock
    stamps = (i/20 for i in range(1201) if not (fault == 'clock_jump' and 4 < i/20 < 16))

    def pose(node, client, entity, reference='world'):
        q = np.array([0., 0., 0., 1.])
        if entity == 'part_a_tb3_deck_hil':
            return hold.TARGET, q, 0.
        if entity == 'trial_slot_a':
            t = next(stamps)
            offset = .004 if t == 21 and fault == 'delayed' else .0003
            return hold.TARGET+[offset, 0, 0], q, (0. if fault == 'restart' and t == 21 else t)
        assert reference.startswith('trial_slot_a::pocket_')
        if fault == 'radial':
            return np.array([.0004, .0004, 0.]), q, 0.
        if fault == 'raised':
            return np.array([0., 0., .00031]), q, 0.
        return np.array([0., 0., .004 if fault == 'part' else 0.]), q, 0.
    monkeypatch.setattr(hold, 'read_pose', pose)
    monkeypatch.setattr(hold, 'sleep', lambda _: None)
    if fault == 'restart':
        with pytest.raises(ValueError, match='restarted'):
            hold.observe(None, Mock())
        return
    result = hold.observe(None, Mock())
    assert result['passed'] is (fault == 'none')
    assert result['sampling_complete'] is (fault != 'clock_jump')
    assert result['max_sample_gap_s'] == pytest.approx(12. if fault == 'clock_jump' else .05)
    assert result['tray_position_passed'] is (fault != 'delayed')
    assert result['parts_retained'] is (fault not in ('part', 'radial', 'raised'))
    assert [c['requested_s'] for c in result['checkpoints']] == [0, 5, 15, 30, 60]
