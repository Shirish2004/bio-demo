from __future__ import annotations

import dataclasses
import json
import sys
import time
from enum import Enum
from pathlib import Path
from typing import Any, Callable, TextIO

import numpy as np

from .types import StageResult, Status

START, OK, FAIL, RETRY, INFO = "▶", "✓", "✗", "↻", "·"
STATUS_SYMBOL = {Status.OK: OK, Status.RETRY: RETRY, Status.ABORT: FAIL}


def to_jsonable(value: Any) -> Any:
    if isinstance(value, Enum):
        return value.value
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {f.name: to_jsonable(getattr(value, f.name)) for f in dataclasses.fields(value)}
    if isinstance(value, dict):
        return {str(k): to_jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [to_jsonable(v) for v in value]
    return value


class TrialLogger:
    def __init__(self, run_dir: Path, run_name: str, stream: TextIO = sys.stdout,
                 clock: Callable[[], float] = time.time) -> None:
        self.run_dir = Path(run_dir)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.run_name = run_name
        self.jsonl_path = self.run_dir / "events.jsonl"
        self._stream = stream
        self._clock = clock

    def _write(self, record: dict[str, Any]) -> None:
        with self.jsonl_path.open("a") as f:
            f.write(json.dumps(to_jsonable(record), ensure_ascii=False) + "\n")

    def _say(self, t: float, symbol: str, source: str, message: str) -> None:
        stamp = time.strftime("%H:%M:%S", time.localtime(t))
        self._stream.write(f"{stamp} {symbol} {source}: {message}\n")
        self._stream.flush()

    def event(self, source: str, message: str, symbol: str = INFO, **fields: Any) -> None:
        t = self._clock()
        self._say(t, symbol, source, message)
        self._write({"t": t, "run": self.run_name, "kind": "event", "source": source,
                     "message": message, **fields})

    def stage(self, stage: str, result: StageResult[Any], started_at: float,
              files: dict[str, str] | None = None) -> None:
        t = self._clock()
        self._say(t, STATUS_SYMBOL[result.status], stage, result.reason or result.status.value)
        self._write({"t": t, "run": self.run_name, "kind": "stage", "stage": stage,
                     "started_at": started_at, "duration_s": t - started_at,
                     "status": result.status, "reason": result.reason,
                     "diagnostics": result.diagnostics, "files": files or {}})

    def trial(self, seed: int, mode: str, task_success: bool, success: bool,
              errors: dict[str, float], files: dict[str, str] | None = None) -> None:
        t = self._clock()
        self._say(t, OK if success else FAIL, "trial",
                  f"seed {seed} mode {mode} success={success} task_success={task_success}")
        self._write({"t": t, "run": self.run_name, "kind": "trial", "seed": seed, "mode": mode,
                     "task_success": task_success, "success": success, "errors": errors,
                     "files": files or {}})
