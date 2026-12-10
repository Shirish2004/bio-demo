from __future__ import annotations

import json
import os
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

from ..core.config import Config

PREFIX = "CLEARANCE "
TIMEOUT_S = 120.0


@dataclass(frozen=True)
class Clearance:
    clearance_m: float
    nearest: list[str]
    footprint_half_m: list[float]


def parse_clearance(stdout: str) -> Clearance | None:
    for line in stdout.splitlines():
        if line.startswith(PREFIX):
            d = json.loads(line[len(PREFIX):])
            return Clearance(float(d["clearance_m"]), list(d["nearest"]), list(d["footprint_half_m"]))
    return None


def casework_clearance(cfg: Config) -> Clearance | None:
    root = Path(cfg.path("."))
    send = Path(os.environ["ISAACSIM_PATH"]) / "skills" / "isaac-sim-remote" / "scripts" / "isaacsim_send.py"
    cmd = [sys.executable, str(send), "--timeout", str(int(TIMEOUT_S)), "--file",
           str(root / "isaac" / "footprint_clearance.py"), "--arg", f"project_root={root}"]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=TIMEOUT_S + 10.0)
    except subprocess.TimeoutExpired:
        return None
    return parse_clearance(out.stdout)
