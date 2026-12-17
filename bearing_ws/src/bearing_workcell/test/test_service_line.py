"""Reject double counting and incomplete data in the controller timing review."""
from pathlib import Path

import pytest


@pytest.fixture
def tool(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import analyze_service_line
    return analyze_service_line


def test_cycle_components_close_once(tool):
    stages = tool.split_cycle(13050, 2500, 200, 10200)
    assert stages == dict(feed=2500, inspect=200, pick_place=10200, other=150)
    assert sum(stages.values()) == 13050
    with pytest.raises(ValueError, match='Overlapping'):
        tool.split_cycle(12700, 2500, 200, 10200)


def test_exposures_are_nested_inside_one_service_response(tool):
    row = dict(result=dict(fail_code='NONE', step_ms=260),
               frame_wait_ms=20.2, inference_and_geometry_ms=80)
    assert not tool.exposure_times(row)['retry']
    row.update(recapture='confirmed', alternate=dict(frame_wait_ms=40.3, inference_and_geometry_ms=117))
    assert tool.exposure_times(row) == dict(retry=True, frame_wait_ms=60.5,
                                             inference_and_geometry_ms=197)
    row['result']['step_ms'] = 240
    with pytest.raises(ValueError, match='exceeds'):
        tool.exposure_times(row)
    del row['alternate']
    with pytest.raises(ValueError, match='Incomplete'):
        tool.exposure_times(row)


@pytest.mark.parametrize('invalid', [float('nan'), float('inf'), -1, True])
def test_exposure_clock_must_be_valid(tool, invalid):
    row = dict(result=dict(fail_code='NONE', step_ms=200), frame_wait_ms=invalid,
               inference_and_geometry_ms=115)
    with pytest.raises(ValueError, match='Invalid'):
        tool.exposure_times(row)
