from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Mapping
import math
import time

import numpy as np
from pupil_apriltags import Detection


TagId = str  # Например, "tag36h11:10".


@dataclass(frozen=True, slots=True)
class Pose2D:
    x_mm: float
    y_mm: float
    yaw_rad: float

    @staticmethod
    def average(estimations: Iterable[Pose2D]) -> Pose2D:
        poses = list(estimations)
        if not poses:
            raise ValueError("Cannot average an empty list of poses")
        sine = sum(math.sin(pose.yaw_rad) for pose in poses)
        cosine = sum(math.cos(pose.yaw_rad) for pose in poses)
        if math.hypot(sine, cosine) < 1e-9:
            raise ValueError("Pose headings cancel each other")
        n = len(poses)
        return Pose2D(
            sum(pose.x_mm for pose in poses) / n,
            sum(pose.y_mm for pose in poses) / n,
            math.atan2(sine, cosine),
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
    size_mm: float


class WorldModel:
    """Локализует робота и груз по детекциям одного кадра.

    Для Landmark.pose задано положение центра вертикального тега в зоне.
    Его yaw указывает направление наружной нормали тега. CargoTag описывает
    тег, положение которого считается положением груза. Все размеры в мм.
    """

    def __init__(
        self,
        landmarks: Iterable[Landmark] = (),
        cargo_tags: Iterable[CargoTag] = (),
        *,
        camera_in_robot: Pose2D = Pose2D(0, 0, 0),
    ) -> None:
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
        self.tag_sizes_mm = {
            **{tag_id: tag.size_mm for tag_id, tag in self.landmarks.items()},
            **{tag_id: tag.size_mm for tag_id, tag in self.cargo_tags.items()},
        }

    @property
    def current_zone(self) -> str | None:
        return None if self.robot_pose is None else self.robot_pose.zone

    def update_from_camera(self, camera, *, max_frame_age_s: float = 0.5) -> bool:
        """Берёт один свежий кадр и обновляет модель по всем известным тегам."""
        if max_frame_age_s < 0:
            raise ValueError("max_frame_age_s must be non-negative")
        frame, age_s = camera.get_frame_snapshot()
        if frame is None or age_s is None or age_s > max_frame_age_s:
            return False
        detections = camera.get_poses(self.tag_sizes_mm, frame=frame)
        return self.update(detections, time.monotonic() - age_s)

    def update(
        self,
        detections: Mapping[TagId, Detection],
        received_at: float,
    ) -> bool:
        """Выбирает зону по числу меток и усредняет оценки в её координатах.

        При равенстве голосов сохраняет прошлую зону, если она среди лидеров.
        Без однозначной зоны не меняет модель. Возвращает True при обновлении
        позы робота. Детекции должны относиться к одному и тому же кадру;
        pose_t ожидается в мм, как после CameraHandler.get_poses().
        """
        robot_by_zone: dict[str, list[Pose2D]] = {}
        cargo_detections: list[tuple[np.ndarray, np.ndarray]] = []
        for tag_id, detection in detections.items():
            transform = _detection_transform(detection)
            if transform is None:
                continue
            rotation, translation = transform
            landmark = self.landmarks.get(tag_id)
            if landmark is not None:
                pose = self._robot_pose_from_landmark(landmark, rotation, translation)
                robot_by_zone.setdefault(landmark.zone, []).append(pose)
            elif tag_id in self.cargo_tags:
                cargo_detections.append((rotation, translation))

        if not robot_by_zone:
            return False
        highest = max(len(poses) for poses in robot_by_zone.values())
        leaders = [zone for zone, poses in robot_by_zone.items() if len(poses) == highest]
        zone = self.current_zone if self.current_zone in leaders else None
        if zone is None:
            if len(leaders) != 1:
                return False
            zone = leaders[0]

        try:
            robot_pose = Pose2D.average(robot_by_zone[zone])
        except ValueError:
            return False
        if self.robot_pose is not None and received_at < self.robot_pose.observed_at:
            return False
        self.robot_pose = PoseEstimate(robot_pose, zone, received_at)

        cargo_poses = [
            self._cargo_pose_from_detection(robot_pose, rotation, translation)
            for rotation, translation in cargo_detections
        ]
        if cargo_poses and (self.cargo_pose is None or received_at >= self.cargo_pose.observed_at):
            try:
                self.cargo_pose = PoseEstimate(Pose2D.average(cargo_poses), zone, received_at)
            except ValueError:
                pass
        return True

    def _robot_pose_from_landmark(
        self, landmark: Landmark, rotation: np.ndarray, translation: np.ndarray
    ) -> Pose2D:
        # T_zone_camera = T_zone_tag * inverse(T_camera_tag).
        zone_tag_rotation = _tag_rotation(landmark.pose.yaw_rad)
        zone_camera_rotation = zone_tag_rotation @ rotation.T
        zone_camera_position = (
            np.array([landmark.pose.x_mm, landmark.pose.y_mm, 0.0])
            - zone_camera_rotation @ translation
        )
        robot_camera_rotation = _robot_camera_rotation(self.camera_in_robot.yaw_rad)
        zone_robot_rotation = zone_camera_rotation @ robot_camera_rotation.T
        zone_robot_position = zone_camera_position - zone_robot_rotation @ np.array(
            [self.camera_in_robot.x_mm, self.camera_in_robot.y_mm, 0.0]
        )
        return Pose2D(
            float(zone_robot_position[0]), float(zone_robot_position[1]),
            math.atan2(zone_robot_rotation[1, 0], zone_robot_rotation[0, 0]),
        )

    def _cargo_pose_from_detection(
        self, robot_pose: Pose2D, rotation: np.ndarray, translation: np.ndarray
    ) -> Pose2D:
        zone_robot_rotation = _rotation_z(robot_pose.yaw_rad)
        robot_camera_rotation = _robot_camera_rotation(self.camera_in_robot.yaw_rad)
        zone_camera_rotation = zone_robot_rotation @ robot_camera_rotation
        zone_camera_position = (
            np.array([robot_pose.x_mm, robot_pose.y_mm, 0.0])
            + zone_robot_rotation @ np.array(
                [self.camera_in_robot.x_mm, self.camera_in_robot.y_mm, 0.0]
            )
        )
        zone_tag_rotation = zone_camera_rotation @ rotation
        zone_tag_position = zone_camera_position + zone_camera_rotation @ translation
        normal = zone_tag_rotation[:, 2]
        return Pose2D(
            float(zone_tag_position[0]), float(zone_tag_position[1]),
            math.atan2(float(normal[1]), float(normal[0])),
        )


def _detection_transform(detection: Detection) -> tuple[np.ndarray, np.ndarray] | None:
    if detection.pose_R is None or detection.pose_t is None:
        return None
    rotation = np.asarray(detection.pose_R, dtype=float)
    translation = np.asarray(detection.pose_t, dtype=float).reshape(-1)
    if (rotation.shape != (3, 3) or translation.shape != (3,)
            or not np.isfinite(rotation).all() or not np.isfinite(translation).all()
            or translation[2] <= 0):
        return None
    return rotation, translation


def _rotation_z(yaw: float) -> np.ndarray:
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return np.array([[cosine, -sine, 0], [sine, cosine, 0], [0, 0, 1]])


def _tag_rotation(yaw: float) -> np.ndarray:
    # Оси тега: X вправо на изображении, Y вниз, Z наружу из плоскости тега.
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return np.array([[sine, 0, cosine], [-cosine, 0, sine], [0, -1, 0]])


def _robot_camera_rotation(yaw: float) -> np.ndarray:
    # Оси камеры: X вправо, Y вниз, Z вперёд относительно корпуса робота.
    return _rotation_z(yaw) @ _tag_rotation(0)
