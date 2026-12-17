"""Offline analysis and training validate the shared settings before touching any output."""
from pathlib import Path
from runpy import run_path
import sys

import pytest


@pytest.mark.parametrize('tool', ['compare_belt_views', 'train_sim'])
@pytest.mark.parametrize('destination', ['logs/exp/session', 'logs/dev/../exp/session', 'logs/dev/link/session'])
def test_standalone_output_stays_in_dev(tmp_path, monkeypatch, tool, destination):
    monkeypatch.chdir(tmp_path)
    official = tmp_path/'logs/exp'
    official.mkdir(parents=True)
    (tmp_path/'logs/dev').mkdir()
    (tmp_path/'logs/dev/link').symlink_to(official)
    path = Path(__file__).resolve().parents[1]/'tools'/f'{tool}.py'
    args = [str(path), destination]
    if tool == 'train_sim':
        args.append('unused.pt')
    monkeypatch.setattr(sys, 'argv', args)
    # A ROS-free interpreter cannot load the package index or the ROS settings module.
    monkeypatch.setitem(sys.modules, 'bearing_workcell.settings', None)
    with pytest.raises(ValueError, match='logs/dev'):
        run_path(str(path))['main']()
    assert not list(official.iterdir())
