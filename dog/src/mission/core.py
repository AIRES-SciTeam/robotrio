from __future__ import annotations

from typing import TYPE_CHECKING, Dict
from dataclasses import dataclass, field

if TYPE_CHECKING:
    from runner.camera_handler import CameraHandler
    from xgolib import XGO_DOG

@dataclass
class MissionContext:
    dog: XGO_DOG
    camera: CameraHandler
    cargo_vars : Dict[str, float]
    cargo_id : int | None = field(init=False, default=None)

    walls : Dict[str, float] | None

