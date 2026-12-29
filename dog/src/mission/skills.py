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


MISSION_HEIGHT_MM = 60.0
FORWARD_SPEED = 25.0
SIDE_SPEED = 18.0
TURN_SPEED = 10.0
FORWARD_COMPENSATION_TURN = -10.0
PITCH_SETTLE_SECONDS = 0.5
STOP_SETTLE_SECONDS = 0.5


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
    def describe(self, context: MissionContext, *args, **kwargs) -> str:
        """Краткое описание действия для видеопотока миссии."""
        return type(self).__name__

    @abstractmethod
    def execute(self, context: MissionContext, *args, **kwargs) -> SkillResult:
        """Выполнить навык с контекстом и необходимыми ему входными данными."""
# endregion


# region Наблюдение тегов
@dataclass(slots=True)
class TagObservation:
    poses: dict
    pitch_deg: int
    at_zero: dict
    at_twenty: dict | None


def observe_tag_poses(context: MissionContext, sizes: dict, required, *, label: str,
                      reuse_pitch: bool = False) -> TagObservation:
    """Ищет теги при p=0/20; при слежении сохраняет найденный наклон."""
    tags = tuple(sizes)
    preferred = (getattr(context, "observation_pitch_deg", None)
                 if reuse_pitch and getattr(context, "observation_tags", None) == tags else None)
    pitches = ((preferred, 20 if preferred == 0 else 0)
               if preferred in (0, 20) else (0, 20))
    context.logger.debug("%s: порядок наклонов %s, слежение=%s",
                         label, pitches, reuse_pitch)
    at_zero = {}
    at_twenty = None
    last_poses = {}
    last_pitch = 0
    for pitch in pitches:
        context.logger.info("%s: проверяю %s при Z=%.0f мм, p=%d°",
                            label, tuple(sizes), MISSION_HEIGHT_MM, pitch)
        context.dog.stop()
        context.logger.debug("%s: робот остановлен, выдержка %.1f с до настройки позы",
                             label, STOP_SETTLE_SECONDS)
        time.sleep(STOP_SETTLE_SECONDS)
        posture_changed = False
        if getattr(context, "current_height_mm", None) != MISSION_HEIGHT_MM:
            context.dog.translation("z", MISSION_HEIGHT_MM)
            context.current_height_mm = MISSION_HEIGHT_MM
            posture_changed = True
        if getattr(context, "current_pitch_deg", None) != pitch:
            context.dog.attitude("p", pitch)
            context.current_pitch_deg = pitch
            posture_changed = True
        if posture_changed:
            context.logger.debug("%s: поза изменена, выдержка %.1f с до кадра",
                                 label, PITCH_SETTLE_SECONDS)
            time.sleep(PITCH_SETTLE_SECONDS)
        frame, age = context.camera.get_frame_snapshot()
        context.logger.debug("%s: p=%d°, возраст кадра=%s с", label, pitch, age)
        if frame is None or age is None or age > 0.5:
            raise RuntimeError(f"Нет свежего кадра камеры при p={pitch}°, возраст={age}")
        if hasattr(context.camera, "get_all_poses"):
            poses = context.camera.get_all_poses(sizes, frame=frame) or {}
        else:
            poses = {tag: [pose] for tag, pose in
                     (context.camera.get_poses(sizes, frame=frame) or {}).items()}
        last_poses, last_pitch = poses, pitch
        if pitch == 0:
            at_zero = poses
        else:
            at_twenty = poses
        context.logger.debug("%s: p=%d°, детекции=%s", label, pitch,
                             {tag: len(items) for tag, items in poses.items()})
        if required(poses):
            context.logger.info("%s: требуемые теги найдены при p=%d°", label, pitch)
            context.observation_pitch_deg = pitch
            context.observation_tags = tags
            return TagObservation(poses, pitch, at_zero, at_twenty)
    context.observation_pitch_deg = None
    context.observation_tags = None
    context.logger.info("%s: требуемые теги не найдены при проверенных наклонах %s", label, pitches)
    return TagObservation(last_poses, last_pitch, at_zero, at_twenty)
# endregion


# region Положение корпуса
class SetPosture(Skill):
    """Задаёт высоту, наклон и при необходимости боковой сдвиг корпуса."""

    def __init__(self, height_mm: float, pitch_deg: float, *, center_y: bool = False):
        if not all(isinstance(v, (int, float)) and math.isfinite(v)
                   for v in (height_mm, pitch_deg)):
            raise ValueError("height and pitch must be finite numbers")
        self.height_mm = float(height_mm)
        self.pitch_deg = float(pitch_deg)
        self.center_y = center_y

    def describe(self, context: MissionContext, *args, **kwargs) -> str:
        return f"Корпус Z={self.height_mm:g} мм, наклон={self.pitch_deg:g}°"

    def execute(self, context: MissionContext) -> SkillResult:
        try:
            context.dog.stop()
            if self.center_y:
                context.dog.translation("y", 0)
            context.dog.translation("z", self.height_mm)
            context.current_height_mm = self.height_mm
            context.dog.attitude("p", self.pitch_deg)
            context.current_pitch_deg = self.pitch_deg
            return SkillResult()
        except Exception as error:
            context.logger.exception("SetPosture: ошибка установки положения корпуса")
            return SkillResult(SkillError(SkillErrorType.CRITICAL, str(error)))
# endregion


# region Захват груза
def _cargo_poses(context, tag, size):
    """Сохраняет повторные ID и выбирает наиболее горизонтальную грань груза."""
    def score(detection):
        rotation = np.asarray(detection.pose_R, dtype=float)
        return abs(float(rotation[1, 2])) if rotation.shape == (3, 3) else -1.0
    observed = observe_tag_poses(context, {tag: size},
                                 lambda poses: bool(poses.get(tag)),
                                 label=f"Груз {tag}", reuse_pitch=True)
    poses = observed.poses.get(tag, [])
    return max(poses, key=score) if poses else None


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
    _STEP_COOLDOWN = 1.2

    def describe(self, context: MissionContext, *args, **kwargs) -> str:
        return f"Беру груз {context.cargo_id}"

    def __init__(self, *, closed_threshold_deg: float = 60.0):
        if (not isinstance(closed_threshold_deg, (int, float))
                or not math.isfinite(closed_threshold_deg)
                or not -65 <= closed_threshold_deg <= 65):
            raise ValueError("closed_threshold_deg must be between -65 and 65")
        self._closed_threshold_deg = closed_threshold_deg

    def execute(self, context: MissionContext) -> SkillResult:
        context.logger.debug("PickupCargo: запуск, cargo_id=%s, порог=%.1f°",
                             context.cargo_id, self._closed_threshold_deg)
        try:
            return self._execute(context)
        except Exception as error:
            context.logger.exception("PickupCargo: неожиданная ошибка")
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
        context.logger.debug("PickupCargo: запрос позы %s, размер=%r мм", tag, size)
        try:
            detection = _cargo_poses(context, tag, size)
        except Exception as error:
            context.logger.warning("PickupCargo: камера не вернула позу %s: %s", tag, error)
            return SkillResult(SkillError(SkillErrorType.RETRYABLE, f"Ошибка камеры: {error}"))

        # Проверяем позицию груза
        if detection is None or detection.pose_t is None:
            return SkillResult(SkillError(SkillErrorType.RETRYABLE, f"Тег {tag} не виден"))
        try:
            position = np.asarray(detection.pose_t, dtype=float).reshape(-1)
        except (TypeError, ValueError):
            return SkillResult(SkillError(SkillErrorType.RETRYABLE, f"Некорректная поза тега {tag}"))
        if (position.shape != (3,) or not np.isfinite(position).all()
                or position[2] <= 0):
            return SkillResult(SkillError(SkillErrorType.RETRYABLE, f"Некорректная поза тега {tag}"))
        context.logger.debug("PickupCargo: тег %s относительно камеры X=%.1f Y=%.1f Z=%.1f мм",
                             tag, *position)

        # Хватаем
        arm_x, arm_z = np.array([position[2], -position[1]]) @ self._ARM_MATRIX + self._ARM_OFFSET
        context.logger.info("PickupCargo: цель руки X=%.1f Z=%.1f мм", arm_x, arm_z)
        dog = context.dog
        try:
            # Раскрыть
            context.logger.debug("PickupCargo: раскрыть захват, claw(30)")
            dog.claw(30)
            time.sleep(self._STEP_COOLDOWN)

            # Нацелить 
            context.logger.debug("PickupCargo: подвести руку, arm(%.1f, %.1f)", arm_x, arm_z)
            dog.arm(float(arm_x), float(arm_z))
            time.sleep(self._STEP_COOLDOWN)

            # Схватить
            context.logger.debug("PickupCargo: закрыть захват, claw(255)")
            dog.claw(255)
            time.sleep(self._STEP_COOLDOWN)

            # Проверить захват
            context.logger.debug("PickupCargo: повторить закрытие захвата, claw(255)")
            dog.claw(255)
            time.sleep(self._STEP_COOLDOWN)
            
            motors = dog.read_motor()
            attempt = 1
            while attempt <= 5 and (motors is None or len(motors) != 15):
                context.logger.debug("PickupCargo: чтение моторов %d не удалось, повтор", attempt)
                motors = dog.read_motor()
                attempt += 1
                
            if motors is None or len(motors) != 15:
                return SkillResult(SkillError(SkillErrorType.CRITICAL, "Ошибка API чтения моторов"))
            
            claw_angle = float(motors[self._CLAW_MOTOR_INDEX])
            if not math.isfinite(claw_angle):
                return SkillResult(SkillError(
                    SkillErrorType.CRITICAL, "Угол захвата не является конечным числом"
                ))
            context.logger.debug("PickupCargo: мотор 51=%.1f°, порог полного закрытия=%.1f°",
                                 claw_angle, self._closed_threshold_deg)
        except Exception as error:
            context.logger.exception("PickupCargo: ошибка команды роботу или чтения мотора")
            return SkillResult(SkillError(SkillErrorType.CRITICAL, f"Ошибка захвата: {error}"))
        finally:
            context.logger.debug("PickupCargo: отвести руку в (-25, 50)")
            dog.arm(-25, 70)

        if claw_angle >= self._closed_threshold_deg:
            context.logger.warning("PickupCargo: захват пуст, мотор 51=%.1f°", claw_angle)
            return SkillResult(SkillError(
                SkillErrorType.RETRYABLE,
                f"Захват полностью закрылся ({claw_angle:.1f}°): груз не удержан",
            ))
        context.logger.info("PickupCargo: груз удерживается, мотор 51=%.1f°", claw_angle)
        return SkillResult()
# endregion


# region Выравнивание на груз
class AlignCargo(Skill):
    """Центрирует выбранный тег груза по горизонтали перед захватом."""

    _BODY_Y_LIMIT = 18.0
    _SIDE_STEP_SPEED = SIDE_SPEED
    _SIDE_STEP_SECONDS = 1.0
    _MAX_SIDE_STEPS = 8
    _MAX_OBSERVATIONS = 30
    _X_TOLERANCE_MM = 1.0
    _SETTLE_SECONDS = 2.0

    def describe(self, context: MissionContext, *args, **kwargs) -> str:
        return f"Выравниваюсь на груз {context.cargo_id}"

    def execute(self, context: MissionContext) -> SkillResult:
        context.logger.debug("AlignCargo: запуск, cargo_id=%s, допуск X=%.1f мм",
                             context.cargo_id, self._X_TOLERANCE_MM)
        try:
            return self._execute(context)
        except Exception as error:
            context.logger.exception("AlignCargo: неожиданная ошибка")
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
        context.logger.debug("AlignCargo: отслеживать %s, размер=%r мм", tag, size)

        dog = context.dog
        body_y = 0.0
        side_steps = 0
        side_step_pending = False
        try:
            # Подготовить положение корпуса
            dog.stop()
            dog.translation("y", body_y)
            dog.translation("z", 60)
            context.current_height_mm = 60.0
            context.logger.info("AlignCargo: корпус Y=%.1f мм, Z=60; начинаю выравнивание", body_y)
            time.sleep(self._SETTLE_SECONDS)

            for observation in range(1, self._MAX_OBSERVATIONS + 1):
                # Измерить смещение выбранного тега
                try:
                    detection = _cargo_poses(context, tag, size)
                except Exception as error:
                    context.logger.warning("AlignCargo: ошибка камеры на наблюдении %d: %s",
                                           observation, error)
                    return SkillResult(SkillError(
                        SkillErrorType.RETRYABLE, f"Ошибка камеры: {error}"
                    ))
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
                context.logger.debug(
                    "AlignCargo: наблюдение %d/%d, тег X=%.1f мм, корпус Y=%.1f мм, боковых шагов=%d",
                    observation, self._MAX_OBSERVATIONS, x_offset, body_y, side_steps,
                )
                # Проверить центрирование
                if abs(x_offset) <= self._X_TOLERANCE_MM:
                    context.logger.info("AlignCargo: выравнивание достигнуто, |X|=%.1f мм", abs(x_offset))
                    return SkillResult()

                required_y = body_y - x_offset
                context.logger.debug("AlignCargo: требуемое смещение корпуса Y=%.1f мм", required_y)
                # Сделать боковой шаг, если смещения корпуса недостаточно
                if side_step_pending or abs(required_y) > self._BODY_Y_LIMIT:
                    if side_steps >= self._MAX_SIDE_STEPS:
                        return SkillResult(SkillError(
                            SkillErrorType.RETRYABLE, "Исчерпан лимит боковых шагов"
                        ))
                    if body_y != 0:
                        side_step_pending = True
                        context.logger.info("AlignCargo: вернуть корпус Y в 0 перед боковым шагом")
                        dog.translation("y", 0)
                        body_y = 0.0
                        time.sleep(self._SETTLE_SECONDS)
                        continue
                    speed = float(np.copysign(self._SIDE_STEP_SPEED, required_y))
                    context.logger.info("AlignCargo: боковой шаг speed=%.1f, время=%.1f с",
                                        speed, self._SIDE_STEP_SECONDS)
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
                context.logger.info("AlignCargo: сместить корпус Y с %.1f до %.1f мм", body_y, new_y)
                dog.translation("y", new_y)
                body_y = new_y
                time.sleep(self._SETTLE_SECONDS)

            return SkillResult(SkillError(
                SkillErrorType.RETRYABLE, "Не удалось выровнять груз за 30 наблюдений"
            ))
        finally:
            context.logger.debug("AlignCargo: остановить движение")
            dog.stop()
# endregion

# region Выгрузка груза
class UnloadCargo(Skill):
    """Выкладывает груз и проверяет, что захват после этого закрывается полностью."""

    _PITCH_DEG = 10
    _ARM_DROP_POSITION = (100, -50)
    _ARM_HOME_POSITION = (-25, 75)
    _CLAW_MOTOR_INDEX = 12
    _STEP_COOLDOWN = 0.6
    _RELEASE_SECONDS = 3.0

    def describe(self, context: MissionContext, *args, **kwargs) -> str:
        return "Выгружаю груз"

    def __init__(self, *, closed_threshold_deg: float = 60.0):
        if (not isinstance(closed_threshold_deg, (int, float))
                or not math.isfinite(closed_threshold_deg)
                or not -65 <= closed_threshold_deg <= 65):
            raise ValueError("closed_threshold_deg must be between -65 and 65")
        self._closed_threshold_deg = closed_threshold_deg

    def execute(self, context: MissionContext) -> SkillResult:
        context.logger.debug("UnloadCargo: запуск, порог закрытия=%.1f°", self._closed_threshold_deg)
        try:
            return self._execute(context)
        except Exception as error:
            context.logger.exception("UnloadCargo: ошибка выполнения")
            return SkillResult(SkillError(
                SkillErrorType.CRITICAL, f"Ошибка выгрузки груза: {error}"
            ))

    def _execute(self, context: MissionContext) -> SkillResult:
        dog = context.dog
        try:
            # Наклониться и подвести руку к месту выгрузки
            dog.stop()
            context.logger.info("UnloadCargo: наклон p=%d°, рука=%s",
                                self._PITCH_DEG, self._ARM_DROP_POSITION)
            dog.attitude("p", self._PITCH_DEG)
            context.current_pitch_deg = self._PITCH_DEG
            time.sleep(self._STEP_COOLDOWN)
            dog.arm(*self._ARM_DROP_POSITION)
            time.sleep(self._STEP_COOLDOWN)

            # Отпустить груз и дождаться его падения
            context.logger.info("UnloadCargo: раскрыть захват, ждать %.1f с", self._RELEASE_SECONDS)
            dog.claw(30)
            time.sleep(self._RELEASE_SECONDS)

            # Отвести руку, чтобы при проверке не захватить груз повторно
            context.logger.debug("UnloadCargo: отвести руку в %s", self._ARM_HOME_POSITION)
            dog.arm(*self._ARM_HOME_POSITION)
            time.sleep(self._STEP_COOLDOWN)

            # Закрыть пустой захват и прочитать его положение
            context.logger.debug("UnloadCargo: закрыть захват для проверки")
            dog.claw(255)
            time.sleep(self._STEP_COOLDOWN)
            motors = dog.read_motor()
            attempt = 1
            while attempt <= 5 and (motors is None or len(motors) != 15):
                context.logger.debug("UnloadCargo: чтение моторов %d не удалось, повтор", attempt)
                motors = dog.read_motor()
                attempt += 1
            if motors is None or len(motors) != 15:
                return SkillResult(SkillError(SkillErrorType.CRITICAL, "Ошибка API чтения моторов"))
            claw_angle = float(motors[self._CLAW_MOTOR_INDEX])
            if not math.isfinite(claw_angle):
                return SkillResult(SkillError(
                    SkillErrorType.CRITICAL, "Угол захвата не является конечным числом"
                ))
            context.logger.debug("UnloadCargo: мотор 51=%.1f°, порог=%.1f°",
                                 claw_angle, self._closed_threshold_deg)
        finally:
            context.logger.debug("UnloadCargo: вернуть руку и наклон, остановить движение")
            try:
                dog.arm(*self._ARM_HOME_POSITION)
            finally:
                try:
                    dog.attitude("p", 0)
                    context.current_pitch_deg = 0.0
                finally:
                    dog.stop()

        if claw_angle < self._closed_threshold_deg:
            context.logger.warning("UnloadCargo: груз мог остаться в клешне, мотор 51=%.1f°",
                                   claw_angle)
            return SkillResult(SkillError(
                SkillErrorType.RETRYABLE,
                f"Захват не закрылся полностью ({claw_angle:.1f}°): груз мог остаться в клешне",
            ))
        context.logger.info("UnloadCargo: захват пуст, мотор 51=%.1f°", claw_angle)
        return SkillResult()
# endregion


# region Поворот
class TurnDog(Skill):
    """Поворачивает по времени: калибровка 10° за 2 с при speed=12."""

    # На реальном роботе turn(-speed) поворачивает влево, turn(+speed) — вправо.
    _DEFAULT_SPEED = TURN_SPEED
    _STEP_SECONDS = 2.0
    _SHORT_STEP_SECONDS = 1.0
    _SETTLE_SECONDS = 0.2
    _TIMEOUT_SECONDS = 100.0
    _MAX_STEPS = 120
    _DEGREES_PER_SECOND_AT_SPEED_12 = 5.0

    def __init__(self, angle_deg: float, direction: str, *, speed: float | None = None):
        if (not isinstance(angle_deg, (int, float)) or not math.isfinite(angle_deg)
                or not 0 <= angle_deg <= 360):
            raise ValueError("angle_deg must be between 0 and 360")
        if direction not in ("ccw", "cw"):
            raise ValueError("direction must be 'ccw' or 'cw'")
        self._angle_deg = float(angle_deg)
        self._direction = direction
        if speed is not None and (not isinstance(speed, (int, float))
                                  or not math.isfinite(speed) or speed <= 0):
            raise ValueError("speed must be a positive finite number")
        self._speed = float(speed) if speed is not None else None

    def describe(self, context: MissionContext, *args, **kwargs) -> str:
        return f"Поворачиваю {self._direction} на {self._angle_deg:g}°"

    def execute(self, context: MissionContext) -> SkillResult:
        speed = self._speed if self._speed is not None else self._DEFAULT_SPEED
        context.logger.info("TurnDog: цель %.1f° %s, скорость=%.1f, расчёт %.2f°/с "
                            "(калибровка %.1f°/с при speed=12)",
                            self._angle_deg, self._direction,
                            speed, self._DEGREES_PER_SECOND_AT_SPEED_12 * speed / 12.0,
                            self._DEGREES_PER_SECOND_AT_SPEED_12)
        try:
            return self._execute(context)
        except Exception as error:
            context.logger.exception("TurnDog: ошибка выполнения")
            return SkillResult(SkillError(
                SkillErrorType.CRITICAL, f"Ошибка поворота: {error}"
            ))

    def _execute(self, context: MissionContext) -> SkillResult:
        if self._angle_deg == 0:
            context.logger.debug("TurnDog: нулевой угол, движение не требуется")
            return SkillResult()

        dog = context.dog
        speed_magnitude = self._speed if self._speed is not None else self._DEFAULT_SPEED
        speed = -speed_magnitude if self._direction == "ccw" else speed_magnitude
        angular_rate = self._DEGREES_PER_SECOND_AT_SPEED_12 * speed_magnitude / 12.0
        progress = 0.0
        try:
            dog.stop()
            dog.translation("z", MISSION_HEIGHT_MM)
            context.current_height_mm = MISSION_HEIGHT_MM
            started_at = time.monotonic()
            for step in range(1, self._MAX_STEPS + 1):
                remaining = self._angle_deg - progress
                if step > 1 and remaining <= angular_rate * self._SHORT_STEP_SECONDS / 2:
                    context.logger.info("TurnDog: команда завершена за %d шагов, расчётный угол=%.1f°",
                                        step - 1, progress)
                    return SkillResult()
                if time.monotonic() - started_at >= self._TIMEOUT_SECONDS:
                    context.logger.warning("TurnDog: тайм-аут, расчётный поворот=%.1f° из %.1f°",
                                           progress, self._angle_deg)
                    return SkillResult(SkillError(SkillErrorType.RETRYABLE, "Истекло время поворота"))

                # Импульс короче секунды не задаём: робот на него не реагирует.
                duration = min(self._STEP_SECONDS,
                               max(self._SHORT_STEP_SECONDS, remaining / angular_rate))
                context.logger.debug("TurnDog: шаг %d, расчётно осталось=%.1f°, speed=%.1f, "
                                     "скорость=%.2f°/с, время=%.2f с",
                                     step, remaining, speed, angular_rate, duration)
                try:
                    dog.turn(speed)
                    time.sleep(duration)
                finally:
                    dog.stop()
                progress += angular_rate * duration
                context.logger.debug("TurnDog: расчётно пройдено %.1f° из %.1f°",
                                     progress, self._angle_deg)
                time.sleep(self._SETTLE_SECONDS)

            return SkillResult(SkillError(SkillErrorType.RETRYABLE, "Исчерпан лимит шагов поворота"))
        finally:
            context.logger.debug("TurnDog: остановить движение")
            dog.stop()

# endregion


# region Шаг к заданной позе
@dataclass(frozen=True, slots=True)
class MotionPose:
    """Поза в координатах движения: X вперёд, Y влево, yaw в градусах."""
    x_mm: float
    y_mm: float
    yaw_deg: float


class StepTowardPose(Skill):
    """Доворачивается к точке и делает один шаг вперёд.

    Позы заданы в одной системе: X вперёд, Y влево, yaw в градусах.
    Успех означает выполнение шага; новую позу измеряет планировщик.
    """
    _HEADING_TOLERANCE_DEG = 5.0
    _MIN_DISTANCE_MM = 100.0
    _MAX_DISTANCE_MM = 200.0

    def __init__(
        self,
        *,
        forward_speed: float = FORWARD_SPEED,
        turn_speed: float = TURN_SPEED,
        min_step_seconds: float = 1.0,
        max_step_seconds: float = 3.0,
        label: str | None = None,
    ):
        for name, value in (
            ("forward_speed", forward_speed), ("turn_speed", turn_speed),
            ("min_step_seconds", min_step_seconds), ("max_step_seconds", max_step_seconds),
        ):
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be a positive finite number")
        if max_step_seconds < min_step_seconds:
            raise ValueError("max_step_seconds must be at least min_step_seconds")
        self._forward_speed = float(forward_speed)
        self._turn_speed = float(turn_speed)
        self._min_step_seconds = float(min_step_seconds)
        self._max_step_seconds = float(max_step_seconds)
        self._label = label

    def describe(self, context: MissionContext, *args, **kwargs) -> str:
        return self._label or "Иду к заданной точке"

    def execute(
        self,
        context: MissionContext,
        current: MotionPose,
        target: MotionPose,
        *,
        position_tolerance_mm: float = 10.0,
    ) -> SkillResult:
        try:
            return self._execute(context, current, target, position_tolerance_mm)
        except Exception as error:
            context.logger.exception("StepTowardPose: ошибка выполнения")
            return SkillResult(SkillError(SkillErrorType.CRITICAL, f"Ошибка шага к цели: {error}"))

    def _execute(self, context, current, target, tolerance):
        context.logger.debug("StepTowardPose: current=%r target=%r допуск=%r мм "
                             "speed=%.1f, время=%.1f..%.1f с, наведение=%.1f°",
                             current, target, tolerance, self._forward_speed,
                             self._min_step_seconds, self._max_step_seconds,
                             self._HEADING_TOLERANCE_DEG)
        values = (current.x_mm, current.y_mm, current.yaw_deg,
                  target.x_mm, target.y_mm, target.yaw_deg, tolerance)
        if any(not isinstance(value, (int, float)) or not math.isfinite(value) for value in values):
            return SkillResult(SkillError(SkillErrorType.CRITICAL, "Поза или допуск содержат некорректное число"))
        if tolerance < 0:
            return SkillResult(SkillError(SkillErrorType.CRITICAL, "Отрицательный допуск цели"))
        dx, dy = target.x_mm - current.x_mm, target.y_mm - current.y_mm
        distance = math.hypot(dx, dy)
        context.logger.debug("StepTowardPose: dx=%.1f dy=%.1f, расстояние=%.1f мм", dx, dy, distance)
        if distance <= tolerance:
            context.logger.info("StepTowardPose: точка в допуске %.1f мм", tolerance)
            context.dog.stop()
            return SkillResult(value=True)

        heading = math.degrees(math.atan2(dy, dx))
        heading_error = (heading - current.yaw_deg + 180) % 360 - 180
        context.logger.debug("StepTowardPose: направление=%.1f°, ошибка=%.1f°", heading, heading_error)
        if abs(heading_error) > self._HEADING_TOLERANCE_DEG:
            context.logger.info("StepTowardPose: доворачиваюсь на %.1f° %s",
                                abs(heading_error), "ccw" if heading_error > 0 else "cw")
            turn = TurnDog(abs(heading_error), "ccw" if heading_error > 0 else "cw",
                           speed=self._turn_speed)
            result = turn.execute(context)
            if not result.success:
                return result
        else:
            context.logger.debug("StepTowardPose: направление уже в допуске %.1f°",
                                 self._HEADING_TOLERANCE_DEG)

        fraction = min(1.0, max(0.0, (distance - self._MIN_DISTANCE_MM) /
                                (self._MAX_DISTANCE_MM - self._MIN_DISTANCE_MM)))
        duration = self._min_step_seconds + fraction * (self._max_step_seconds - self._min_step_seconds)
        context.logger.info("StepTowardPose: move_x(%.1f) на %.2f с, расстояние до цели %.1f мм",
                            self._forward_speed, duration, distance)
        try:
            context.dog.stop()
            context.dog.translation("z", MISSION_HEIGHT_MM)
            context.current_height_mm = MISSION_HEIGHT_MM
            context.dog.attitude("p", 0)
            context.current_pitch_deg = 0.0
            time.sleep(PITCH_SETTLE_SECONDS)
            context.logger.info("StepTowardPose: компенсация увода вправо turn(%.1f) "
                                "на время шага", FORWARD_COMPENSATION_TURN)
            context.dog.turn(FORWARD_COMPENSATION_TURN)
            context.dog.move_x(self._forward_speed)
            time.sleep(duration)
        finally:
            context.dog.stop()
        return SkillResult(value=False)
# endregion


# region Шаг без разворота корпуса
class MoveAlongBody(Skill):
    """Один короткий шаг по оси корпуса без изменения направления камеры."""

    def __init__(self, axis: str, speed: float, *, seconds: float = 1.0,
                 label: str | None = None):
        if axis not in ("x", "y"):
            raise ValueError("axis must be 'x' or 'y'")
        if not isinstance(speed, (int, float)) or not math.isfinite(speed) or speed == 0:
            raise ValueError("speed must be finite and nonzero")
        if not isinstance(seconds, (int, float)) or not math.isfinite(seconds) or seconds <= 0:
            raise ValueError("seconds must be positive and finite")
        self.axis = axis
        self.speed = float(speed)
        self.seconds = float(seconds)
        self.label = label or f"Шаг по оси {axis}"

    def describe(self, context: MissionContext, *args, **kwargs) -> str:
        return self.label

    def execute(self, context: MissionContext) -> SkillResult:
        result = SkillResult()
        try:
            context.logger.info("MoveAlongBody: move_%s(%.1f) на %.2f с, без поворота",
                                self.axis, self.speed, self.seconds)
            context.dog.stop()
            context.dog.translation("z", MISSION_HEIGHT_MM)
            context.current_height_mm = MISSION_HEIGHT_MM
            if self.axis == "x":
                context.dog.attitude("p", 0)
                context.current_pitch_deg = 0.0
                time.sleep(PITCH_SETTLE_SECONDS)
                if self.speed > 0:
                    context.logger.info("MoveAlongBody: компенсация увода вправо "
                                        "turn(%.1f) на время шага",
                                        FORWARD_COMPENSATION_TURN)
                    context.dog.turn(FORWARD_COMPENSATION_TURN)
            getattr(context.dog, f"move_{self.axis}")(self.speed)
            time.sleep(self.seconds)
        except Exception as error:
            context.logger.exception("MoveAlongBody: ошибка движения")
            result = SkillResult(SkillError(
                SkillErrorType.CRITICAL, f"Ошибка шага без поворота: {error}"
            ))
        try:
            context.dog.stop()
        except Exception as error:
            context.logger.exception("MoveAlongBody: не удалось остановить робота")
            return SkillResult(SkillError(
                SkillErrorType.CRITICAL, f"Не удалось остановить робота: {error}"
            ))
        return result
# endregion


# region Поиск тегов
class SearchTags(Skill):
    """Ищет любой или все заданные теги за расчётный оборот на месте.

    ``SkillResult.value`` содержит ID найденных тегов в порядке запроса.
    В режиме ``require_all`` все теги должны присутствовать в одном кадре.
    """

    _SETTLE_SECONDS = 1.0
    _MAX_SEARCH_SECONDS = 150.0
    _MAX_STEPS = 120
    _FULL_TURN_TOLERANCE_DEG = 2.0

    def describe(self, context: MissionContext, *args, **kwargs) -> str:
        return "Ищу теги " + ", ".join(self._tag_ids)

    def __init__(
        self,
        tags: list[str] | tuple[str, ...],
        *,
        require_all: bool = False,
        direction: str = "cw",
        turn_speed: float = TURN_SPEED,
        turn_seconds: float = 2.0,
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
        if not isinstance(turn_seconds, (int, float)) or not math.isfinite(turn_seconds) or turn_seconds < 1:
            raise ValueError("turn_seconds must be at least one second")
        self._tag_ids = tag_ids
        self._camera_tags = {tag: 1.0 for tag in tag_ids}
        self._require_all = require_all
        self._direction = direction
        self._turn_speed = float(turn_speed)
        self._turn_seconds = float(turn_seconds)

    def execute(self, context: MissionContext) -> SkillResult:
        context.logger.info("SearchTags: ищу %s, режим=%s, направление=%s, speed=%.1f, шаг=%.1f с",
                            self._tag_ids, "все в одном кадре" if self._require_all else "любой",
                            self._direction, self._turn_speed, self._turn_seconds)
        try:
            return self._execute(context)
        except Exception as error:
            context.logger.exception("SearchTags: ошибка выполнения")
            return SkillResult(SkillError(SkillErrorType.CRITICAL, f"Ошибка поиска тегов: {error}"))

    def _execute(self, context: MissionContext) -> SkillResult:
        dog = context.dog
        seen: set[str] = set()
        direction_sign = -1 if self._direction == "ccw" else 1
        try:
            dog.stop()

            # Проверить текущий кадр до начала поворота
            detected, error = self._observe(context)
            if error is not None:
                return SkillResult(error, self._found_in_order(seen))
            seen.update(detected)
            context.logger.debug("SearchTags: текущий кадр, обнаружены=%s", sorted(detected))
            if self._enough_found(detected):
                context.logger.info("SearchTags: теги найдены до поворота: %s", self._found_in_order(seen))
                return SkillResult(value=self._found_in_order(seen))

            progress = 0.0
            angular_rate = (TurnDog._DEGREES_PER_SECOND_AT_SPEED_12
                            * self._turn_speed / 12.0)
            context.logger.debug("SearchTags: расчётная скорость %.2f°/с", angular_rate)
            started_at = time.monotonic()
            for step in range(1, self._MAX_STEPS + 1):
                if time.monotonic() - started_at >= self._MAX_SEARCH_SECONDS:
                    context.logger.warning("SearchTags: тайм-аут после поворота %.1f°",
                                           progress)
                    return SkillResult(SkillError(
                        SkillErrorType.RETRYABLE, "Истекло время поиска тегов"
                    ), self._found_in_order(seen))

                # Поворачиваться короткими шагами и останавливаться для наблюдения
                remaining = 360.0 - progress
                duration = min(self._turn_seconds, max(1.0, remaining / angular_rate))
                context.logger.debug("SearchTags: шаг %d, turn(speed=%.1f), время=%.1f с, "
                                     "расчётно осталось %.1f°",
                                     step, direction_sign * self._turn_speed, duration, remaining)
                try:
                    dog.turn(direction_sign * self._turn_speed)
                    time.sleep(duration)
                finally:
                    dog.stop()
                time.sleep(self._SETTLE_SECONDS)
                progress += angular_rate * duration

                detected, error = self._observe(context)
                if error is not None:
                    return SkillResult(error, self._found_in_order(seen))
                seen.update(detected)
                context.logger.debug("SearchTags: шаг %d, в кадре=%s, за поиск=%s",
                                     step, sorted(detected), self._found_in_order(seen))
                if self._enough_found(detected):
                    context.logger.info("SearchTags: нужные теги найдены за %d шагов: %s",
                                        step, self._found_in_order(seen))
                    return SkillResult(value=self._found_in_order(seen))

                context.logger.debug("SearchTags: расчётно пройдено %.1f°", progress)
                if progress >= 360.0 - self._FULL_TURN_TOLERANCE_DEG:
                    context.logger.warning("SearchTags: расчётный полный оборот, критерий не выполнен; увидены=%s",
                                           self._found_in_order(seen))
                    return SkillResult(SkillError(
                        SkillErrorType.NOT_FOUND, "Искомые теги не найдены за расчётный полный оборот"
                    ), self._found_in_order(seen))

            return SkillResult(SkillError(
                SkillErrorType.RETRYABLE, "Исчерпан лимит шагов поиска"
            ), self._found_in_order(seen))
        finally:
            context.logger.debug("SearchTags: остановить движение")
            dog.stop()

    def _observe(self, context) -> tuple[set[str], SkillError | None]:
        try:
            observed = observe_tag_poses(
                context, self._camera_tags,
                lambda poses: self._enough_found(set(poses).intersection(self._camera_tags)),
                label="SearchTags",
            )
            return set(observed.poses).intersection(self._camera_tags), None
        except Exception as error:
            return set(), SkillError(SkillErrorType.RETRYABLE, f"Ошибка камеры: {error}")

    def _enough_found(self, detected: set[str]) -> bool:
        return all(tag in detected for tag in self._tag_ids) if self._require_all else bool(detected)

    def _found_in_order(self, seen: set[str]) -> tuple[str, ...]:
        return tuple(tag for tag in self._tag_ids if tag in seen)

# endregion
