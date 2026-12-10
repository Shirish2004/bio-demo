from __future__ import annotations

import argparse
import sys
import time

from ..core.config import load_config
from ..core.logging import TrialLogger
from .io import RosRuntime
from .stations import STATIONS, go_to_station


def main() -> int:
    parser = argparse.ArgumentParser(description="Drive to a work station with Nav2")
    parser.add_argument("station", choices=STATIONS)
    args, _ = parser.parse_known_args()
    cfg = load_config()
    run_name = time.strftime("nav-%Y%m%d-%H%M%S") + f"-{args.station}"
    log = TrialLogger(cfg.path(f"outputs/{run_name}"), run_name)
    rt = RosRuntime("bio_demo_navigate")
    try:
        return 0 if go_to_station(rt, cfg, args.station, log) else 1
    finally:
        rt.close()


if __name__ == "__main__":
    sys.exit(main())
