from __future__ import annotations

from typing import TYPE_CHECKING, Dict
from dataclasses import dataclass, field

if TYPE_CHECKING:
    from logging import Logger
    from runner.camera_handler import CameraHandler
    from xgolib import XGO_DOG

@dataclass
class MissionContext:
    dog: XGO_DOG
    camera: CameraHandler
    logger: Logger
    cargo_vars : Dict[str, float]
    cargo_id : int | None = field(init=False, default=None)
    target_camera_mm: tuple[float, float, float] | None = field(init=False, default=None)
    current_pitch_deg: float | None = field(init=False, default=None)
    current_height_mm: float | None = field(init=False, default=None)
    observation_pitch_deg: int | None = field(init=False, default=None)
    observation_tags: tuple[str, ...] | None = field(init=False, default=None)

    walls : Dict[str, float] | None

