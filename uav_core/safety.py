from dataclasses import dataclass, field
from typing import Dict, List, Optional

OK = "ok"
CRITICAL = "critical"


@dataclass(frozen=True)
class SafetyConfig:
    timeouts: Dict[str, float]
    critical_distance: float
    stop_distance: float

    def __post_init__(self):
        if not 0 < self.critical_distance < self.stop_distance:
            raise ValueError("expected 0 < critical_distance < stop_distance")
        if any(value <= 0 for value in self.timeouts.values()):
            raise ValueError("timeouts must be positive")


@dataclass
class SafetyReport:
    level: str
    reasons: List[str] = field(default_factory=list)
    min_range: Optional[float] = None
    stale: List[str] = field(default_factory=list)

    def to_dict(self) -> dict:
        return {"level": self.level, "reasons": self.reasons, "stale": self.stale,
                "min_range": None if self.min_range is None else round(self.min_range, 3)}


class SafetyEvaluator:

    def __init__(self, config: SafetyConfig):
        self.config = config
        self.last_seen: Dict[str, float] = {}
        self.min_range: Optional[float] = None

    def mark(self, source: str, now: float):
        self.last_seen[source] = now

    def stale_sources(self, now: float) -> List[str]:
        stale = []
        for source, timeout in self.config.timeouts.items():
            seen = self.last_seen.get(source)
            if seen is None or now - seen > timeout:
                stale.append(source)
        return stale

    def evaluate(self, now: float, in_flight: bool) -> SafetyReport:
        stale = self.stale_sources(now)
        reasons = [f"no_{source}" for source in stale]
        if self.min_range is not None and self.min_range < self.config.critical_distance:
            reasons.append("obstacle_too_close")
        level = CRITICAL if (in_flight and reasons) else OK
        return SafetyReport(level, reasons, self.min_range, stale)


def obstacle_ahead(range_in_cone: Optional[float], stop_distance: float) -> bool:
    return range_in_cone is not None and range_in_cone < stop_distance
