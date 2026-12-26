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
    NOT_FOUND = "not_found"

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
    value: object | None = None
    @property
    def success(self) -> bool:
        return self.error is None

class Skill(ABC):
    """Навык, который выполняет один шаг миссии и сообщает его результат."""
    @abstractmethod
    def execute(self, context: MissionContext, *args, **kwargs) -> SkillResult:
        """Выполнить навык с контекстом и необходимыми ему входными данными."""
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
            dog.arm(-25, 75)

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

# region Выгрузка груза
class UnloadCargo(Skill):
    """Выкладывает груз и проверяет, что захват после этого закрывается полностью."""

    _PITCH_DEG = 10
    _ARM_DROP_POSITION = (90, 60)
    _ARM_HOME_POSITION = (-25, 75)
    _CLAW_MOTOR_INDEX = 12
    _STEP_COOLDOWN = 0.6
    _RELEASE_SECONDS = 3.0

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
                SkillErrorType.CRITICAL, f"Ошибка выгрузки груза: {error}"
            ))

    def _execute(self, context: MissionContext) -> SkillResult:
        dog = context.dog
        try:
            # Наклониться и подвести руку к месту выгрузки
            dog.stop()
            dog.attitude("p", self._PITCH_DEG)
            time.sleep(self._STEP_COOLDOWN)
            dog.arm(*self._ARM_DROP_POSITION)
            time.sleep(self._STEP_COOLDOWN)

            # Отпустить груз и дождаться его падения
            dog.claw(30)
            time.sleep(self._RELEASE_SECONDS)

            # Отвести руку, чтобы при проверке не захватить груз повторно
            dog.arm(*self._ARM_HOME_POSITION)
            time.sleep(self._STEP_COOLDOWN)

            # Закрыть пустой захват и прочитать его положение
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
        finally:
            try:
                dog.arm(*self._ARM_HOME_POSITION)
            finally:
                try:
                    dog.attitude("p", 0)
                finally:
                    dog.stop()

        if claw_angle < self._closed_threshold_deg:
            return SkillResult(SkillError(
                SkillErrorType.RETRYABLE,
                f"Захват не закрылся полностью ({claw_angle:.1f}°): груз мог остаться в клешне",
            ))
        return SkillResult()
# endregion


# region Поворот
class TurnDog(Skill):
    """Поворачивает робота на заданный угол, сверяясь с yaw из IMU."""

    _CCW_SPEED = 7
    _CW_SPEED = -6
    _STEP_SECONDS = 0.5
    _SHORT_STEP_SECONDS = 0.2
    _SETTLE_SECONDS = 0.2
    _TOLERANCE_DEG = 5.0
    _TIMEOUT_SECONDS = 60.0
    _MAX_STEPS = 120
    _MAX_STALLED_STEPS = 4

    def __init__(self, angle_deg: float, direction: str):
        if (not isinstance(angle_deg, (int, float)) or not math.isfinite(angle_deg)
                or not 0 <= angle_deg <= 360):
            raise ValueError("angle_deg must be between 0 and 360")
        if direction not in ("ccw", "cw"):
            raise ValueError("direction must be 'ccw' or 'cw'")
        self._angle_deg = float(angle_deg)
        self._direction = direction

    def execute(self, context: MissionContext) -> SkillResult:
        try:
            return self._execute(context)
        except Exception as error:
            return SkillResult(SkillError(
                SkillErrorType.CRITICAL, f"Ошибка поворота: {error}"
            ))

    def _execute(self, context: MissionContext) -> SkillResult:
        if self._angle_deg == 0:
            return SkillResult()

        dog = context.dog
        target_delta = math.radians(self._angle_deg)
        if self._direction == "cw":
            target_delta = -target_delta
        progress = 0.0
        stalled_steps = 0
        try:
            dog.stop()
            previous_yaw = self._read_yaw(dog)
            if previous_yaw is None:
                return SkillResult(SkillError(SkillErrorType.RETRYABLE, "Не удалось прочитать yaw из IMU"))

            started_at = time.monotonic()
            for _ in range(self._MAX_STEPS):
                remaining = target_delta - progress
                if abs(remaining) <= math.radians(self._TOLERANCE_DEG):
                    return SkillResult()
                if time.monotonic() - started_at >= self._TIMEOUT_SECONDS:
                    return SkillResult(SkillError(SkillErrorType.RETRYABLE, "Истекло время поворота"))

                # Поворачивать короткими шагами, уменьшая шаг возле цели
                speed = self._CCW_SPEED if remaining > 0 else self._CW_SPEED
                duration = (self._SHORT_STEP_SECONDS if abs(remaining) < math.radians(15)
                            else self._STEP_SECONDS)
                try:
                    dog.turn(speed)
                    time.sleep(duration)
                finally:
                    dog.stop()
                time.sleep(self._SETTLE_SECONDS)

                # Накапливать изменение yaw с учётом перехода через ±180°
                yaw = self._read_yaw(dog)
                if yaw is None:
                    return SkillResult(SkillError(SkillErrorType.RETRYABLE, "Потеряны данные IMU"))
                delta = (yaw - previous_yaw + math.pi) % (2 * math.pi) - math.pi
                progress += delta
                previous_yaw = yaw
                stalled_steps = stalled_steps + 1 if abs(delta) < math.radians(1) else 0
                if stalled_steps >= self._MAX_STALLED_STEPS:
                    return SkillResult(SkillError(
                        SkillErrorType.RETRYABLE, "Робот не поворачивается по данным IMU"
                    ))

            return SkillResult(SkillError(SkillErrorType.RETRYABLE, "Исчерпан лимит шагов поворота"))
        finally:
            dog.stop()

    @staticmethod
    def _read_yaw(dog) -> float | None:
        try:
            imu = dog.read_imu()
            if imu is None or len(imu) != 9:
                return None
            yaw = float(imu[8])
            return yaw if math.isfinite(yaw) else None
        except Exception:
            return None
# endregion


# region Шаг к заданной позе
@dataclass(frozen=True, slots=True)
class MotionPose:
    """Поза в координатах движения: X вперёд, Y влево, yaw в градусах."""
    x_mm: float
    y_mm: float
    yaw_deg: float


class StepTowardPose(Skill):
    """Делает один ограниченный по времени шаг к заданной позе.

    Текущая и целевая позы должны быть рассчитаны планировщиком в одной
    системе координат движения. Скилл не ищет теги и не обновляет позу.
    """
    _MIN_MOVE_DISTANCE_MM = 170.0
    _DOUBLING_DISTANCE_MM = 170.0
    _MIN_TURN_ANGLE_DEG = 15.0
    _DOUBLING_ANGLE_DEG = 45.0

    def __init__(
        self,
        *,
        forward_speed: float = 10.0,
        side_speed: float = 5.0,
        turn_speed: float = 7.0,
        min_step_seconds: float = 0.3,
        max_step_seconds: float = 6.0,
    ):
        for name, value in (
            ("forward_speed", forward_speed),
            ("side_speed", side_speed),
            ("turn_speed", turn_speed),
            ("min_step_seconds", min_step_seconds),
            ("max_step_seconds", max_step_seconds),
        ):
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be a positive finite number")
        if max_step_seconds < min_step_seconds:
            raise ValueError("max_step_seconds must be at least min_step_seconds")
        self._forward_speed = float(forward_speed)
        self._side_speed = float(side_speed)
        self._turn_speed = float(turn_speed)
        self._min_step_seconds = float(min_step_seconds)
        self._max_step_seconds = float(max_step_seconds)

    def execute(
        self,
        context: MissionContext,
        current: MotionPose,
        target: MotionPose,
        *,
        position_tolerance_mm: float = 10.0,
        yaw_tolerance_deg: float = 5.0,
    ) -> SkillResult:
        try:
            return self._execute(
                context, current, target,
                position_tolerance_mm=position_tolerance_mm,
                yaw_tolerance_deg=yaw_tolerance_deg,
            )
        except Exception as error:
            return SkillResult(SkillError(SkillErrorType.CRITICAL, f"Ошибка шага к цели: {error}"))

    def _execute(
        self,
        context: MissionContext,
        current: MotionPose,
        target: MotionPose,
        *,
        position_tolerance_mm: float,
        yaw_tolerance_deg: float,
    ) -> SkillResult:
        values = (current.x_mm, current.y_mm, current.yaw_deg,
                  target.x_mm, target.y_mm, target.yaw_deg,
                  position_tolerance_mm, yaw_tolerance_deg)
        if any(not isinstance(value, (int, float)) or not math.isfinite(value) for value in values):
            return SkillResult(SkillError(SkillErrorType.CRITICAL, "Поза или допуск содержат некорректное число"))
        if position_tolerance_mm < 0 or not 0 <= yaw_tolerance_deg <= 180:
            return SkillResult(SkillError(SkillErrorType.CRITICAL, "Некорректный допуск цели"))

        dx = target.x_mm - current.x_mm
        dy = target.y_mm - current.y_mm
        distance_mm = math.hypot(dx, dy)
        yaw_error_deg = (target.yaw_deg - current.yaw_deg + 180) % 360 - 180

        # Сначала направить корпус, затем сокращать расстояние до цели
        if abs(yaw_error_deg) > yaw_tolerance_deg:
            duration = self._duration(
                abs(yaw_error_deg), self._MIN_TURN_ANGLE_DEG, self._DOUBLING_ANGLE_DEG,
            )
            command = "turn"
            speed = math.copysign(self._turn_speed, yaw_error_deg)
        elif distance_mm > position_tolerance_mm:
            yaw_rad = math.radians(current.yaw_deg)
            forward_mm = math.cos(yaw_rad) * dx + math.sin(yaw_rad) * dy
            left_mm = -math.sin(yaw_rad) * dx + math.cos(yaw_rad) * dy
            duration = self._duration(
                distance_mm, self._MIN_MOVE_DISTANCE_MM, self._DOUBLING_DISTANCE_MM,
            )
            if abs(forward_mm) >= abs(left_mm):
                command = "move_x"
                speed = math.copysign(self._forward_speed, forward_mm)
            else:
                command = "move_y"
                speed = math.copysign(self._side_speed, left_mm)
        else:
            context.dog.stop()
            return SkillResult()

        dog = context.dog
        try:
            dog.stop()
            getattr(dog, command)(speed)
            time.sleep(duration)
        finally:
            dog.stop()
        return SkillResult()

    def _duration(self, error: float, minimum_error: float, doubling_error: float) -> float:
        exponent = min(
            max(0.0, (error - minimum_error) / doubling_error),
            math.log2(self._max_step_seconds / self._min_step_seconds),
        )
        return min(self._max_step_seconds, self._min_step_seconds * 2.0 ** exponent)
# endregion


# region Поиск тегов
class SearchTags(Skill):
    """Ищет любой или все заданные теги за один оборот на месте.

    ``SkillResult.value`` содержит ID найденных тегов в порядке запроса.
    В режиме ``require_all`` все теги должны присутствовать в одном кадре.
    """

    _SETTLE_SECONDS = 1.0
    _MAX_FRAME_AGE_SECONDS = 0.5
    _MAX_SEARCH_SECONDS = 90.0
    _MAX_STEPS = 120
    _MAX_STALLED_STEPS = 4
    _FULL_TURN_TOLERANCE_DEG = 2.0

    def __init__(
        self,
        tags: list[str] | tuple[str, ...],
        *,
        require_all: bool = False,
        direction: str = "cw",
        turn_speed: float = 6.0,
        turn_seconds: float = 1.5,
    ):
        if isinstance(tags, (str, bytes)) or not tags:
            raise ValueError("tags must be a non-empty list of tag IDs")
        tag_ids = tuple(dict.fromkeys(tags))
        if any(not isinstance(tag, str) or not tag.partition(":")[0]
               or not tag.partition(":")[2].isdecimal() for tag in tag_ids):
            raise ValueError("each tag must have the form 'family:id'")
        if not isinstance(require_all, bool):
            raise ValueError("require_all must be a boolean")
        if direction not in ("cw", "ccw"):
            raise ValueError("direction must be 'cw' or 'ccw'")
        if not isinstance(turn_speed, (int, float)) or not math.isfinite(turn_speed) or turn_speed <= 0:
            raise ValueError("turn_speed must be a positive finite number")
        if not isinstance(turn_seconds, (int, float)) or not math.isfinite(turn_seconds) or turn_seconds <= 0:
            raise ValueError("turn_seconds must be a positive finite number")
        self._tag_ids = tag_ids
        self._camera_tags = {tag: 1.0 for tag in tag_ids}
        self._require_all = require_all
        self._direction = direction
        self._turn_speed = float(turn_speed)
        self._turn_seconds = float(turn_seconds)

    def execute(self, context: MissionContext) -> SkillResult:
        try:
            return self._execute(context)
        except Exception as error:
            return SkillResult(SkillError(SkillErrorType.CRITICAL, f"Ошибка поиска тегов: {error}"))

    def _execute(self, context: MissionContext) -> SkillResult:
        dog = context.dog
        seen: set[str] = set()
        direction_sign = 1 if self._direction == "ccw" else -1
        try:
            dog.stop()

            # Проверить текущий кадр до начала поворота
            detected, error = self._observe(context.camera)
            if error is not None:
                return SkillResult(error, self._found_in_order(seen))
            seen.update(detected)
            if self._enough_found(detected):
                return SkillResult(value=self._found_in_order(seen))

            previous_yaw = self._read_yaw(dog)
            if previous_yaw is None:
                return SkillResult(SkillError(
                    SkillErrorType.RETRYABLE, "Не удалось прочитать yaw из IMU"
                ), self._found_in_order(seen))

            progress = 0.0
            stalled_steps = 0
            started_at = time.monotonic()
            for _ in range(self._MAX_STEPS):
                if time.monotonic() - started_at >= self._MAX_SEARCH_SECONDS:
                    return SkillResult(SkillError(
                        SkillErrorType.RETRYABLE, "Истекло время поиска тегов"
                    ), self._found_in_order(seen))

                # Поворачиваться короткими шагами и останавливаться для наблюдения
                try:
                    dog.turn(direction_sign * self._turn_speed)
                    time.sleep(self._turn_seconds)
                finally:
                    dog.stop()
                time.sleep(self._SETTLE_SECONDS)

                detected, error = self._observe(context.camera)
                if error is not None:
                    return SkillResult(error, self._found_in_order(seen))
                seen.update(detected)
                if self._enough_found(detected):
                    return SkillResult(value=self._found_in_order(seen))

                # Суммировать изменение yaw с учётом перехода через ±180°
                yaw = self._read_yaw(dog)
                if yaw is None:
                    return SkillResult(SkillError(
                        SkillErrorType.RETRYABLE, "Потеряны данные IMU"
                    ), self._found_in_order(seen))
                delta = (yaw - previous_yaw + math.pi) % (2 * math.pi) - math.pi
                progress = max(0.0, progress + direction_sign * delta)
                previous_yaw = yaw
                stalled_steps = stalled_steps + 1 if abs(delta) < math.radians(1) else 0
                if progress >= math.radians(360 - self._FULL_TURN_TOLERANCE_DEG):
                    return SkillResult(SkillError(
                        SkillErrorType.NOT_FOUND, "Искомые теги не найдены за полный оборот"
                    ), self._found_in_order(seen))
                if stalled_steps >= self._MAX_STALLED_STEPS:
                    return SkillResult(SkillError(
                        SkillErrorType.RETRYABLE, "Робот не поворачивается по данным IMU"
                    ), self._found_in_order(seen))

            return SkillResult(SkillError(
                SkillErrorType.RETRYABLE, "Исчерпан лимит шагов поиска"
            ), self._found_in_order(seen))
        finally:
            dog.stop()

    def _observe(self, camera) -> tuple[set[str], SkillError | None]:
        try:
            frame, age_seconds = camera.get_frame_snapshot()
            if frame is None or age_seconds is None or age_seconds > self._MAX_FRAME_AGE_SECONDS:
                return set(), SkillError(SkillErrorType.RETRYABLE, "Нет свежего кадра камеры")
            poses = camera.get_poses(self._camera_tags, frame=frame)
            return set(poses or {}).intersection(self._camera_tags), None
        except Exception as error:
            return set(), SkillError(SkillErrorType.RETRYABLE, f"Ошибка камеры: {error}")

    def _enough_found(self, detected: set[str]) -> bool:
        return all(tag in detected for tag in self._tag_ids) if self._require_all else bool(detected)

    def _found_in_order(self, seen: set[str]) -> tuple[str, ...]:
        return tuple(tag for tag in self._tag_ids if tag in seen)

    @staticmethod
    def _read_yaw(dog) -> float | None:
        try:
            imu = dog.read_imu()
            if imu is None or len(imu) != 9:
                return None
            yaw = float(imu[8])
            return yaw if math.isfinite(yaw) else None
        except Exception:
            return None
# endregion

