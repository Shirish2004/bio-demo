from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Generic, Protocol, Sequence, TypeVar

T = TypeVar("T")
I_contra = TypeVar("I_contra", contravariant=True)
O = TypeVar("O")


class Status(str, Enum):
    OK = "ok"
    RETRY = "retry"
    ABORT = "abort"


@dataclass(frozen=True)
class GateCheck:
    name: str
    value: float
    limit: float
    passed: bool
    unit: str

    def as_dict(self) -> dict[str, Any]:
        return {"name": self.name, "value": self.value, "limit": self.limit,
                "passed": self.passed, "unit": self.unit}


def gate_max(name: str, value: float, limit: float, unit: str) -> GateCheck:
    return GateCheck(name, float(value), float(limit), bool(value <= limit), unit)


def gate_min(name: str, value: float, limit: float, unit: str) -> GateCheck:
    return GateCheck(name, float(value), float(limit), bool(value >= limit), unit)


def failed(checks: Sequence[GateCheck]) -> list[GateCheck]:
    return [c for c in checks if not c.passed]


@dataclass(frozen=True)
class StageResult(Generic[T]):
    status: Status
    reason: str
    data: T | None = None
    diagnostics: dict[str, Any] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return self.status is Status.OK

    @classmethod
    def success(cls, data: T | None = None, reason: str = "",
                diagnostics: dict[str, Any] | None = None) -> StageResult[T]:
        return cls(Status.OK, reason, data, diagnostics or {})

    @classmethod
    def retry(cls, reason: str, data: T | None = None,
              diagnostics: dict[str, Any] | None = None) -> StageResult[T]:
        return cls(Status.RETRY, reason, data, diagnostics or {})

    @classmethod
    def abort(cls, reason: str, data: T | None = None,
              diagnostics: dict[str, Any] | None = None) -> StageResult[T]:
        return cls(Status.ABORT, reason, data, diagnostics or {})

    @classmethod
    def from_gates(cls, checks: Sequence[GateCheck], data: T | None = None,
                   on_fail: Status = Status.ABORT,
                   diagnostics: dict[str, Any] | None = None) -> StageResult[T]:
        diag = dict(diagnostics or {})
        diag["gates"] = [c.as_dict() for c in checks]
        bad = failed(checks)
        if not bad:
            return cls(Status.OK, "all gates passed", data, diag)
        reason = "; ".join(f"{c.name}={c.value:.4g}{c.unit} (limit {c.limit:.4g}{c.unit})" for c in bad)
        return cls(on_fail, f"gate failed: {reason}", data, diag)


class Stage(Protocol[I_contra, O]):
    name: str

    def run(self, inputs: I_contra) -> StageResult[O]: ...
