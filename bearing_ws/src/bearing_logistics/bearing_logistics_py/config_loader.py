"""Shared config.yaml loader for bearing_logistics (ROS 2 & pure-Python test compatible)."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any, Dict, Optional

import yaml


def resolve_config_path(explicit_path: Optional[str] = None) -> Path:
    """Resolve bearing_interfaces/config/config.yaml across ROS 2 install and source tree."""
    if explicit_path:
        path = Path(explicit_path).expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(f"Explicit config file not found: {path}")
        return path

    env_path = os.environ.get("BEARING_CONFIG_PATH")
    if env_path:
        path = Path(env_path).expanduser().resolve()
        if path.is_file():
            return path

    # 1. ROS 2 installed share directory (when running via colcon install)
    try:
        from ament_index_python.packages import get_package_share_directory

        share_cfg = Path(get_package_share_directory("bearing_interfaces")) / "config" / "config.yaml"
        if share_cfg.is_file():
            return share_cfg
    except Exception:
        pass

    # 2. Source-tree relative fallback (works in pure-Python pytest without ROS 2)
    here = Path(__file__).resolve()
    for parent in here.parents:
        candidate = parent / "bearing_interfaces" / "config" / "config.yaml"
        if candidate.is_file():
            return candidate
        candidate_ws = parent / "bearing_ws" / "src" / "bearing_interfaces" / "config" / "config.yaml"
        if candidate_ws.is_file():
            return candidate_ws

    raise FileNotFoundError("Unable to locate bearing_interfaces/config/config.yaml")


def load_config(explicit_path: Optional[str] = None) -> Dict[str, Any]:
    """Load and validate the frozen project config.yaml."""
    cfg_path = resolve_config_path(explicit_path)
    with cfg_path.open("r", encoding="utf-8") as fp:
        data = yaml.safe_load(fp)
    if not isinstance(data, dict):
        raise ValueError(f"Invalid config.yaml structure in {cfg_path}")
    return data
