"""Load config/params.yaml (plain dicts)."""

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
CONFIG_PATH = ROOT / "config" / "params.yaml"


def load(path=CONFIG_PATH):
    with open(path, encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def tip_error(cfg, arm):
    """Tip-error allowance (mm) for an arm: the CAD allowance until its TCP is verified on the robot."""
    return cfg["tip_error"]["verified" if cfg["arms"][arm]["tcp_status"] == "verified" else "cad"]
