from dataclasses import dataclass
import math
from typing import Optional, Protocol, Sequence

@dataclass(frozen=True)
class Pose:
    position: tuple[float, float, float]
    quaternion: tuple[float, float, float, float]  # wxyz
    frame: str = "robot_base"

    def __post_init__(self):
        if len(self.position) != 3 or len(self.quaternion) != 4 or not self.frame:
            raise ValueError("Invalid pose shape/frame")
        if not all(math.isfinite(v) for v in (*self.position, *self.quaternion)):
            raise ValueError("Nonfinite pose")
        n = math.hypot(*self.quaternion)
        if abs(n-1) > 1e-4:
            raise ValueError("Quaternion must be normalized wxyz")

@dataclass(frozen=True)
class Target:
    leaf_id: str
    approach: Pose
    measurement: Pose
    retreat: Pose
    observed_at: float
    valid_until: float
    source: str = "mock"

    def __post_init__(self):
        if not self.leaf_id or not all(math.isfinite(x) for x in (self.observed_at,self.valid_until)) or self.valid_until <= self.observed_at:
            raise ValueError("Invalid target identity or timestamps")
        if len({p.frame for p in (self.approach,self.measurement,self.retreat)}) != 1:
            raise ValueError("Target frames differ")

@dataclass(frozen=True)
class Reading:
    value: float
    unit: str
    source: str
    is_mock: bool
    fresh_measurement: bool
    confidence: Optional[float] = None
    image_path: str = ""

    def __post_init__(self):
        if not math.isfinite(self.value) or not self.unit or not self.source:
            raise ValueError("Invalid reading")
        if self.confidence is not None and (not math.isfinite(self.confidence) or not 0 <= self.confidence <= 1):
            raise ValueError("Invalid confidence")
        if self.is_mock and self.fresh_measurement:
            raise ValueError("Mock cannot prove a fresh physical measurement")

class Clock(Protocol):
    def now(self) -> float: ...
    def monotonic(self) -> float: ...

class Motion(Protocol):
    def start(self, goal: Pose | str) -> str: ...
    def poll(self, handle: str) -> str: ...  # executing/reached/failed/canceled
    def cancel(self, handle: str) -> None: ...

class Head(Protocol):
    def start(self, closed: bool) -> str: ...
    def poll(self, handle: str) -> str: ...
    def cancel(self, handle: str) -> None: ...

class Perception(Protocol):
    def observe(self) -> Sequence[Target]: ...

class Readout(Protocol):
    def start(self, attempt_id: str) -> str: ...
    def poll(self, handle: str) -> Optional[Reading]: ...
    def cancel(self, handle: str) -> None: ...
