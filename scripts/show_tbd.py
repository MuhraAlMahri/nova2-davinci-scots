#!/usr/bin/env python3
"""List every config value still marked '# TBD' (placeholders to measure, then edit config/params.yaml and rerun)."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from nova2scots import config  # noqa: E402

entries = config.tbd_entries()
for line, key, text in entries:
    value, _, note = text.split(":", 1)[1].partition("#")
    print(f"  config/params.yaml:{line:<4d} {key:32s} {value.strip():24s} #{note.rstrip()}")
print(f"{len(entries)} placeholder values")
