"""Карта меток и локализация робота и груза в координатах отдельных зон.

У каждой зоны свои начало координат и оси. Pose2D описывает плоское
преобразование parent -> child: x/y в мм, yaw в радианах. Относительные
позы тегов в системе камеры должны быть подготовлены модулем зрения;
WorldModel преобразует их в позы объектов внутри зоны.
Время наблюдения задаётся по time.monotonic().
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable
import math
import time


TagId = str  # Например, "tag36h11:10".


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True, slots=True)
class Pose2D:
    x_mm: float
    y_mm: float
    yaw_rad: float

    def compose(self, other: Pose2D) -> Pose2D:
        """Составляет преобразования parent -> self и self -> other."""
        cosine = math.cos(self.yaw_rad)
        sine = math.sin(self.yaw_rad)
        return Pose2D(
            self.x_mm + cosine * other.x_mm - sine * other.y_mm,
            self.y_mm + sine * other.x_mm + cosine * other.y_mm,
            _wrap_angle(self.yaw_rad + other.yaw_rad),
        )

    def inverse(self) -> Pose2D:
        """Возвращает обратное преобразование child -> parent."""
        cosine = math.cos(self.yaw_rad)
        sine = math.sin(self.yaw_rad)
        return Pose2D(
            -cosine * self.x_mm - sine * self.y_mm,
            sine * self.x_mm - cosine * self.y_mm,
            _wrap_angle(-self.yaw_rad),
        )


@dataclass(frozen=True, slots=True)
class PoseEstimate:
    pose: Pose2D
    zone: str
    observed_at: float

    def is_fresh(self, max_age_s: float, *, now: float | None = None) -> bool:
        """Проверяет, не старше ли оценка заданного срока."""
        if max_age_s < 0:
            raise ValueError("max_age_s must be non-negative")
        if now is None:
            now = time.monotonic()
        return 0 <= now - self.observed_at <= max_age_s


@dataclass(frozen=True, slots=True)
class Landmark:
    tag_id: TagId
    pose: Pose2D
    zone: str
    size_mm: float


@dataclass(frozen=True, slots=True)
class CargoTag:
    tag_id: TagId
    pose_in_cargo: Pose2D
    size_mm: float


class WorldModel:
    """Обновляет локальные позы по известным меткам и хранит их свежесть."""

    def __init__(
        self,
        landmarks: Iterable[Landmark] = (),
        cargo_tags: Iterable[CargoTag] = (),
        *,
        camera_in_robot: Pose2D = Pose2D(0, 0, 0),
    ) -> None:
        # T_robot_camera: положение оптического центра камеры относительно корпуса.
        self.camera_in_robot = camera_in_robot
        self.landmarks: dict[TagId, Landmark] = {}
        for landmark in landmarks:
            if landmark.tag_id in self.landmarks:
                raise ValueError(f"Duplicate landmark tag: {landmark.tag_id}")
            if landmark.size_mm <= 0:
                raise ValueError(f"Invalid tag size: {landmark.tag_id}")
            self.landmarks[landmark.tag_id] = landmark

        self.cargo_tags: dict[TagId, CargoTag] = {}
        for cargo_tag in cargo_tags:
            if cargo_tag.tag_id in self.landmarks or cargo_tag.tag_id in self.cargo_tags:
                raise ValueError(f"Duplicate tag: {cargo_tag.tag_id}")
            if cargo_tag.size_mm <= 0:
                raise ValueError(f"Invalid cargo tag size: {cargo_tag.tag_id}")
            self.cargo_tags[cargo_tag.tag_id] = cargo_tag

        self.robot_pose: PoseEstimate | None = None
        self.cargo_pose: PoseEstimate | None = None

    @property
    def current_zone(self) -> str | None:
        return None if self.robot_pose is None else self.robot_pose.zone

    def get_landmark(self, tag_id: TagId) -> Landmark | None:
        return self.landmarks.get(tag_id)

    def landmarks_in_zone(self, zone: str) -> list[Landmark]:
        return [landmark for landmark in self.landmarks.values() if landmark.zone == zone]

    def update_robot_pose(self, pose: Pose2D, zone: str, observed_at: float) -> bool:
        """Принимает готовую оценку, например от одометрии."""
        if self.robot_pose is not None and observed_at < self.robot_pose.observed_at:
            return False
        self.robot_pose = PoseEstimate(pose, zone, observed_at)
        return True

    def update_robot_from_tag(
        self, tag_id: TagId, tag_in_camera: Pose2D, observed_at: float
    ) -> bool:
        """Вычисляет T_zone_robot по позе неподвижного тега T_camera_tag."""
        landmark = self.landmarks.get(tag_id)
        if landmark is None:
            return False
        robot_in_zone = (
            landmark.pose.compose(tag_in_camera.inverse())
            .compose(self.camera_in_robot.inverse())
        )
        return self.update_robot_pose(robot_in_zone, landmark.zone, observed_at)

    def update_cargo_pose(self, pose: Pose2D, zone: str, observed_at: float) -> bool:
        if self.cargo_pose is not None and observed_at < self.cargo_pose.observed_at:
            return False
        self.cargo_pose = PoseEstimate(pose, zone, observed_at)
        return True

    def update_cargo_from_tag(
        self,
        tag_id: TagId,
        tag_in_camera: Pose2D,
        observed_at: float,
        *,
        max_robot_age_s: float = 0.5,
    ) -> bool:
        """Вычисляет позу груза по его тегу и свежей позе робота."""
        cargo_tag = self.cargo_tags.get(tag_id)
        robot = self.get_robot_pose(max_robot_age_s, now=observed_at)
        if cargo_tag is None or robot is None:
            return False
        cargo_in_zone = (
            robot.pose.compose(self.camera_in_robot)
            .compose(tag_in_camera)
            .compose(cargo_tag.pose_in_cargo.inverse())
        )
        return self.update_cargo_pose(cargo_in_zone, robot.zone, observed_at)

    def get_robot_pose(self, max_age_s: float, *, now: float | None = None) -> PoseEstimate | None:
        if self.robot_pose is not None and self.robot_pose.is_fresh(max_age_s, now=now):
            return self.robot_pose
        return None

    def get_cargo_pose(self, max_age_s: float, *, now: float | None = None) -> PoseEstimate | None:
        if self.cargo_pose is not None and self.cargo_pose.is_fresh(max_age_s, now=now):
            return self.cargo_pose
        return None
