"""
Robot description loader (config/robots.yaml).

    from nova2_slave_control import robot_config
    robot_config.arm("right")["ip"]
    robot_config.ip("left")
    robot_config.port("motion")
    robot_config.limit("speed_factor_max")

The file is found in this order: $NOVA2_ROBOTS, the installed package share,
the source tree. Values are cached; call reload() after changing the file.
"""

import os
from pathlib import Path

import yaml


ARM_NAMES = ("right", "left")
_cache = None


def _candidates():
    env = os.environ.get("NOVA2_ROBOTS")
    if env:
        yield Path(env)
    try:
        from ament_index_python.packages import get_package_share_directory
        yield Path(get_package_share_directory("nova2_slave_control")) / "config" / "robots.yaml"
    except Exception:
        pass
    yield Path(__file__).resolve().parent.parent / "config" / "robots.yaml"


def config_path():
    for path in _candidates():
        if path.exists():
            return path
    raise FileNotFoundError("robots.yaml not found (set NOVA2_ROBOTS or build the workspace)")


def load():
    global _cache
    if _cache is None:
        with open(config_path(), encoding="utf-8") as stream:
            _cache = yaml.safe_load(stream)
    return _cache


def reload():
    global _cache
    _cache = None
    return load()


def arm(name):
    if name not in ARM_NAMES:
        raise ValueError(f"Unknown arm: {name}")
    return load()["arms"][name]


def ip(name):
    return arm(name)["ip"]


def arms_ips():
    return {name: ip(name) for name in ARM_NAMES}


def port(kind):
    return int(load()["ports"][kind])


def limit(key):
    return load()["limits"][key]


def tool_design():
    """Instrument box design values (robots.yaml `tool_design`), {} when absent."""
    return load().get("tool_design") or {}
