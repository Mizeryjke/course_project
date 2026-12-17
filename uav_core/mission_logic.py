from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional, Sequence, Tuple

from .mission import WaypointTracker, offsets_to_targets

Point = Tuple[float, float]


class State(str, Enum):
    WAIT_SYSTEM = "WAIT_SYSTEM"
    PREARM = "PREARM"
    SET_GUIDED = "SET_GUIDED"
    ARM = "ARM"
    TAKEOFF = "TAKEOFF"
    CLIMB = "CLIMB"
    NAVIGATE = "NAVIGATE"
    HOLD = "HOLD"
    LAND = "LAND"
    WAIT_LANDED = "WAIT_LANDED"
    DONE = "DONE"


AIRBORNE = (State.CLIMB, State.NAVIGATE, State.HOLD)

CALL = "call"
GOAL = "goal"
EVENT = "event"
FINISH = "finish"


@dataclass
class Action:
    kind: str
    name: str = ""
    value: object = None


@dataclass(frozen=True)
class MissionConfig:
    takeoff_altitude: float = 2.0
    tolerance: float = 0.20
    hold_time: float = 1.0
    offset_sign: float = 1.0
    landing_altitude: float = 0.3
    startup_timeout: float = 180.0
    takeoff_timeout: float = 40.0
    segment_timeout: float = 90.0
    mission_timeout: float = 600.0
    replan_timeout: float = 15.0
    landing_timeout: float = 60.0
    retry_period: float = 2.0
    max_service_failures: int = 3


@dataclass
class MissionInputs:
    now: float
    system_ready: bool = False
    armed: bool = False
    flying: bool = False
    position: Optional[Point] = None
    altitude: Optional[float] = None
    safety_level: str = "ok"
    safety_reasons: Sequence[str] = ()
    planner_goal: Optional[int] = None
    planner_found: Optional[bool] = None
    planner_reason: str = ""


@dataclass
class MissionLogic:
    offsets: Sequence[Point]
    config: MissionConfig = field(default_factory=MissionConfig)

    def __post_init__(self):
        self.state = State.WAIT_SYSTEM
        self.targets: List[Point] = []
        self.tracker: Optional[WaypointTracker] = None
        self.failure: Optional[str] = None
        self.pending: Optional[str] = None
        self.failures = 0
        self.started_at: Optional[float] = None
        self.state_since: Optional[float] = None
        self.last_attempt: Optional[float] = None
        self.takeoff_at: Optional[float] = None
        self.landed_at: Optional[float] = None
        self.no_path_since: Optional[float] = None
        self.finished = False
        self._outbox: List[Action] = []
        self._now = 0.0

    @property
    def waypoint_index(self) -> Optional[int]:
        return None if self.tracker is None or self.tracker.finished else self.tracker.current_index

    def _event(self, event: str, **data):
        self._outbox.append(Action(EVENT, event, data))

    def _go(self, state: State):
        if state != self.state:
            self._event("state", previous=self.state.value, current=state.value)
        self.state = state
        self.state_since = self._now
        self.pending = None
        self.failures = 0
        self.last_attempt = None

    def _fail(self, reason: str, armed: bool):
        if self.failure is None:
            self.failure = reason
            self._event("failure", reason=reason, state=self.state.value)
        if self.state in (State.LAND, State.WAIT_LANDED, State.DONE):
            return
        self._go(State.LAND if armed else State.DONE)

    def _call(self, name: str, value=None):
        self.pending = name
        self.last_attempt = self._now
        self._outbox.append(Action(CALL, name, value))

    def _ready_to_call(self) -> bool:
        if self.pending is not None:
            return False
        return self.last_attempt is None or self._now - self.last_attempt >= self.config.retry_period

    def _publish_goal(self):
        index = self.tracker.current_index
        self._outbox.append(Action(GOAL, str(index), self.targets[index]))
        self.no_path_since = None

    def on_service_result(self, name: str, ok: bool, detail: str = "", armed: bool = False):
        if self.pending is None or name != self.pending:
            return
        self.pending = None
        self._event("service", service=name, ok=ok, detail=detail)
        if ok:
            transitions = {"prearm": State.SET_GUIDED, "guided": State.ARM, "arm": State.TAKEOFF,
                           "land": State.WAIT_LANDED}
            if name == "takeoff":
                self.takeoff_at = self._now
                self._go(State.CLIMB)
            elif name in transitions:
                self._go(transitions[name])
            return
        self.failures += 1
        if name == "prearm":
            return
        if name == "land":
            if self.failures >= self.config.max_service_failures:
                self.failure = self.failure or "land_service_failed"
                self._go(State.DONE)
            return
        if self.failures >= self.config.max_service_failures:
            self._fail(f"{name}_service_failed", armed=armed or name == "takeoff")

    def step(self, inputs: MissionInputs) -> List[Action]:
        self._now = inputs.now
        if self.started_at is None:
            self.started_at = inputs.now
            self.state_since = inputs.now
        self._check_global(inputs)
        handler = getattr(self, f"_state_{self.state.value.lower()}")
        handler(inputs)
        actions, self._outbox = self._outbox, []
        return actions

    def _check_global(self, inputs: MissionInputs):
        if self.state in AIRBORNE:
            if not inputs.armed:
                self.failure = self.failure or "unexpected_disarm"
                self._event("failure", reason="unexpected_disarm", state=self.state.value)
                self._go(State.DONE)
                return
            if inputs.safety_level == "critical":
                self._fail("safety:" + ",".join(inputs.safety_reasons), armed=True)
                return
            if self.takeoff_at is not None and inputs.now - self.takeoff_at > self.config.mission_timeout:
                self._fail("mission_timeout", armed=True)

    def _elapsed(self) -> float:
        return self._now - self.state_since

    def _state_wait_system(self, inputs: MissionInputs):
        if inputs.now - self.started_at > self.config.startup_timeout:
            self._fail("startup_timeout", armed=False)
            return
        if inputs.system_ready and inputs.position is not None:
            self.targets = offsets_to_targets(inputs.position, self.offsets, self.config.offset_sign)
            self.tracker = WaypointTracker(list(self.targets), self.config.tolerance)
            self._event("route", start=list(inputs.position), targets=[list(t) for t in self.targets])
            self._go(State.PREARM)

    def _state_prearm(self, inputs: MissionInputs):
        if inputs.now - self.started_at > self.config.startup_timeout:
            self._fail("prearm_timeout", armed=False)
        elif self._ready_to_call():
            self._call("prearm")

    def _state_set_guided(self, inputs: MissionInputs):
        if self._ready_to_call():
            self._call("guided")

    def _state_arm(self, inputs: MissionInputs):
        if self._ready_to_call():
            self._call("arm")

    def _state_takeoff(self, inputs: MissionInputs):
        if self._elapsed() > self.config.takeoff_timeout:
            self._fail("takeoff_timeout", armed=inputs.armed)
        elif self._ready_to_call():
            self._call("takeoff", self.config.takeoff_altitude)

    def _state_climb(self, inputs: MissionInputs):
        if inputs.altitude is not None and inputs.altitude >= 0.9 * self.config.takeoff_altitude:
            self._event("takeoff_complete", altitude=inputs.altitude)
            self._go(State.NAVIGATE)
            self._publish_goal()
        elif self._elapsed() > self.config.takeoff_timeout:
            self._fail("takeoff_timeout", armed=True)

    def _state_navigate(self, inputs: MissionInputs):
        index = self.tracker.current_index
        if inputs.position is not None and self.tracker.update(inputs.position):
            result = self.tracker.results[-1]
            self._event("waypoint_reached", index=index, target=list(result.target),
                        actual=list(result.actual), error=result.error)
            self._go(State.HOLD)
            return
        if self._elapsed() > self.config.segment_timeout:
            self._fail(f"segment_timeout:{index}", armed=True)
            return
        if inputs.planner_goal == index and inputs.planner_found is False:
            if self.no_path_since is None:
                self.no_path_since = inputs.now
            elif inputs.now - self.no_path_since > self.config.replan_timeout:
                self._fail(f"no_path:{inputs.planner_reason}", armed=True)
        elif inputs.planner_goal == index and inputs.planner_found:
            self.no_path_since = None

    def _state_hold(self, inputs: MissionInputs):
        if self._elapsed() < self.config.hold_time:
            return
        if self.tracker.finished:
            self._event("route_complete", results=len(self.tracker.results))
            self._go(State.LAND)
        else:
            self._go(State.NAVIGATE)
            self._publish_goal()

    def _state_land(self, inputs: MissionInputs):
        if self._ready_to_call():
            self._call("land")

    def _state_wait_landed(self, inputs: MissionInputs):
        on_ground = not inputs.flying and (inputs.altitude is None
                                           or inputs.altitude < self.config.landing_altitude)
        if not inputs.armed or on_ground:
            self.landed_at = inputs.now
            self._event("landed")
            self._go(State.DONE)
        elif self._elapsed() > self.config.landing_timeout:
            self.failure = self.failure or "landing_timeout"
            self._go(State.DONE)

    def _state_done(self, inputs: MissionInputs):
        if self.finished:
            return
        self.finished = True
        self._outbox.append(Action(FINISH, value=self.summary()))

    def summary(self) -> dict:
        results = self.tracker.results if self.tracker else []
        success = self.failure is None and self.tracker is not None and self.tracker.finished
        duration = None
        if self.takeoff_at is not None and self.landed_at is not None:
            duration = self.landed_at - self.takeoff_at
        return {
            "success": success,
            "failure": self.failure,
            "targets": [list(t) for t in self.targets],
            "reached": len(results),
            "waypoint_errors": [round(r.error, 4) for r in results],
            "mission_duration_s": None if duration is None else round(duration, 2),
        }
