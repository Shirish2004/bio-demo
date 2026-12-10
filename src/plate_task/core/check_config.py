from __future__ import annotations

import sys

from .config import ConfigError, hood_clearances, load_config, tag_servo_budget
from .frames import m_to_mm


def main() -> int:
    try:
        cfg = load_config()
    except ConfigError as e:
        print(f"✗ config: {e}")
        return 1
    for name, value in hood_clearances(cfg.scene).items():
        print(f"· hood clearance {name}: {m_to_mm(value):.1f} mm")
    budget = tag_servo_budget(cfg)
    print(f"✓ tag servo budget {m_to_mm(budget.value):.1f} mm <= {m_to_mm(budget.limit):.1f} mm")
    print(f"✓ config: {cfg.root / 'configs'} (mode {cfg.modes.place_mode})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
