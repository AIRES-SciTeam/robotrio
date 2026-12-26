"""Базовый контракт навыков миссии."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import StrEnum
from typing import TYPE_CHECKING
import math
import time

import numpy as np

if TYPE_CHECKING:
    from .core import MissionContext


# region Ошибки скилла
class SkillErrorType(StrEnum):
    """Как супервизор должен реагировать на неудачу навыка."""
    RETRYABLE = "retryable"
    CRITICAL = "critical"

@dataclass(frozen=True, slots=True)
class SkillError:
    """Неудача навыка с типом и понятным описанием причины."""
    kind: SkillErrorType
    description: str

    def __str__(self) -> str:
        return self.description
# endregion


# region Скилл
@dataclass(frozen=True, slots=True)
class SkillResult:
    """Результат выполнения: успех без ошибки или неудача с ошибкой."""
    error: SkillError | None = None
    @property
    def success(self) -> bool:
        return self.error is None

class Skill(ABC):
    """Навык, который выполняет один шаг миссии и сообщает его результат."""
    @abstractmethod
    def execute(self, context: MissionContext) -> SkillResult:
        """Выполнить навык с текущим контекстом миссии."""
# endregion


# region Захват груза
class PickupCargo(Skill):
    """Захватывает уже выровненный груз и проверяет результат.

    ``context.cargo_id`` задаёт выбранный тег, а ``context.cargo_vars`` — размеры
    тегов в мм в формате CameraHandler. Выбор цели и выравнивание здесь не выполняются.
    """
    _ARM_MATRIX = np.array([
        [0.61951821, -0.00891379],
        [-0.1621911, 0.76268587],
    ])
    _ARM_OFFSET = np.array([75.08762923, 22.50635963])
    _CLAW_MOTOR_INDEX = 12
    _STEP_COOLDOWN = 0.6

    def __init__(self, *, closed_threshold_deg: float = 60.0):
        if (not isinstance(closed_threshold_deg, (int, float))
                or not math.isfinite(closed_threshold_deg)
                or not -65 <= closed_threshold_deg <= 65):
            raise ValueError("closed_threshold_deg must be between -65 and 65")
        self._closed_threshold_deg = closed_threshold_deg

    def execute(self, context: MissionContext) -> SkillResult:
        try:
            return self._execute(context)
        except Exception as error:
            return SkillResult(SkillError(
                SkillErrorType.CRITICAL, f"Неожиданная ошибка захвата: {error}"
            ))

    def _execute(self, context: MissionContext) -> SkillResult:
        # Берём детекции груза с текущего кадра
        cargo_id = context.cargo_id
        if cargo_id is None:
            return SkillResult(SkillError(SkillErrorType.CRITICAL, "Не выбран тег груза"))
        tag = f"tag36h11:{cargo_id}"
        size = context.cargo_vars.get(tag)
        if size is None:
            return SkillResult(SkillError(
                SkillErrorType.CRITICAL, f"Размер тега {tag} отсутствует в контексте"
            ))
        try:
            detections = context.camera.get_poses({tag: size})
        except Exception as error:
            return SkillResult(SkillError(SkillErrorType.RETRYABLE, f"Ошибка камеры: {error}"))

        # Проверяем позицию груза
        detection = (detections or {}).get(tag)
        if detection is None or detection.pose_t is None:
            return SkillResult(SkillError(SkillErrorType.RETRYABLE, f"Тег {tag} не виден"))
        try:
            position = np.asarray(detection.pose_t, dtype=float).reshape(-1)
        except (TypeError, ValueError):
            return SkillResult(SkillError(SkillErrorType.RETRYABLE, f"Некорректная поза тега {tag}"))
        if (position.shape != (3,) or not np.isfinite(position).all()
                or position[2] <= 0):
            return SkillResult(SkillError(SkillErrorType.RETRYABLE, f"Некорректная поза тега {tag}"))

        # Хватаем
        arm_x, arm_z = np.array([position[2], -position[1]]) @ self._ARM_MATRIX + self._ARM_OFFSET
        dog = context.dog
        try:
            # Раскрыть
            dog.claw(30)
            time.sleep(self._STEP_COOLDOWN)

            # Нацелить 
            dog.arm(float(arm_x), float(arm_z))
            time.sleep(self._STEP_COOLDOWN)

            # Схватить
            dog.claw(255)
            time.sleep(self._STEP_COOLDOWN)

            # Проверить захват
            dog.claw(255)
            time.sleep(self._STEP_COOLDOWN)
            
            motors = dog.read_motor()
            attempt = 1
            while attempt <= 5 and (motors is None or len(motors) != 15):
                motors = dog.read_motor()
                attempt += 1
                
            if motors is None or len(motors) != 15:
                return SkillResult(SkillError(SkillErrorType.CRITICAL, "Ошибка API чтения моторов"))
            
            claw_angle = float(motors[self._CLAW_MOTOR_INDEX])
            if not math.isfinite(claw_angle):
                return SkillResult(SkillError(
                    SkillErrorType.CRITICAL, "Угол захвата не является конечным числом"
                ))
        except Exception as error:
            return SkillResult(SkillError(SkillErrorType.CRITICAL, f"Ошибка захвата: {error}"))
        finally:
            dog.arm(0, 100)

        if claw_angle >= self._closed_threshold_deg:
            return SkillResult(SkillError(
                SkillErrorType.RETRYABLE,
                f"Захват полностью закрылся ({claw_angle:.1f}°): груз не удержан",
            ))
        return SkillResult()
# endregion


# region Выравнивание на груз
class AlignCargo(Skill):
    """Центрирует выбранный тег груза по горизонтали перед захватом."""

    _BODY_Y_LIMIT = 18.0
    _SIDE_STEP_SPEED = 5
    _SIDE_STEP_SECONDS = 1.0
    _MAX_SIDE_STEPS = 8
    _MAX_OBSERVATIONS = 30
    _X_TOLERANCE_MM = 1.0
    _SETTLE_SECONDS = 2.0

    def execute(self, context: MissionContext) -> SkillResult:
        try:
            return self._execute(context)
        except Exception as error:
            return SkillResult(SkillError(
                SkillErrorType.CRITICAL, f"Ошибка выравнивания на груз: {error}"
            ))

    def _execute(self, context: MissionContext) -> SkillResult:
        cargo_id = context.cargo_id
        if cargo_id is None:
            return SkillResult(SkillError(SkillErrorType.CRITICAL, "Не выбран тег груза"))
        tag = f"tag36h11:{cargo_id}"
        size = context.cargo_vars.get(tag)
        if size is None:
            return SkillResult(SkillError(
                SkillErrorType.CRITICAL, f"Размер тега {tag} отсутствует в контексте"
            ))

        dog = context.dog
        body_y = 0.0
        side_steps = 0
        side_step_pending = False
        try:
            # Подготовить положение корпуса
            dog.stop()
            dog.translation("y", body_y)
            dog.translation("z", 60)
            time.sleep(self._SETTLE_SECONDS)

            for _ in range(self._MAX_OBSERVATIONS):
                # Измерить смещение выбранного тега
                try:
                    detections = context.camera.get_poses({tag: size})
                except Exception as error:
                    return SkillResult(SkillError(
                        SkillErrorType.RETRYABLE, f"Ошибка камеры: {error}"
                    ))
                detection = (detections or {}).get(tag)
                if detection is None or detection.pose_t is None:
                    return SkillResult(SkillError(SkillErrorType.RETRYABLE, f"Тег {tag} не виден"))
                try:
                    position = np.asarray(detection.pose_t, dtype=float).reshape(-1)
                except (TypeError, ValueError):
                    return SkillResult(SkillError(
                        SkillErrorType.RETRYABLE, f"Некорректная поза тега {tag}"
                    ))
                if (position.shape != (3,) or not np.isfinite(position).all()
                        or position[2] <= 0):
                    return SkillResult(SkillError(
                        SkillErrorType.RETRYABLE, f"Некорректная поза тега {tag}"
                    ))

                x_offset = float(position[0])
                # Проверить центрирование
                if abs(x_offset) <= self._X_TOLERANCE_MM:
                    return SkillResult()

                required_y = body_y - x_offset
                # Сделать боковой шаг, если смещения корпуса недостаточно
                if side_step_pending or abs(required_y) > self._BODY_Y_LIMIT:
                    if side_steps >= self._MAX_SIDE_STEPS:
                        return SkillResult(SkillError(
                            SkillErrorType.RETRYABLE, "Исчерпан лимит боковых шагов"
                        ))
                    if body_y != 0:
                        side_step_pending = True
                        dog.translation("y", 0)
                        body_y = 0.0
                        time.sleep(self._SETTLE_SECONDS)
                        continue
                    speed = float(np.copysign(self._SIDE_STEP_SPEED, required_y))
                    try:
                        dog.move_y(speed, self._SIDE_STEP_SECONDS)
                    finally:
                        dog.stop()
                    side_steps += 1
                    side_step_pending = False
                    time.sleep(self._SETTLE_SECONDS)
                    continue

                # Точно подвести корпус к центру тега
                step = float(np.clip(-0.5 * x_offset, -3, 3))
                new_y = float(np.clip(body_y + step, -self._BODY_Y_LIMIT, self._BODY_Y_LIMIT))
                if new_y == body_y:
                    return SkillResult(SkillError(
                        SkillErrorType.RETRYABLE, "Достигнут предел смещения корпуса по Y"
                    ))
                dog.translation("y", new_y)
                body_y = new_y
                time.sleep(self._SETTLE_SECONDS)

            return SkillResult(SkillError(
                SkillErrorType.RETRYABLE, "Не удалось выровнять груз за 30 наблюдений"
            ))
        finally:
            dog.stop()
# endregion




