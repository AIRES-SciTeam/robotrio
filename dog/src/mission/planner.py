"""Пошаговое исполнение Mermaid-плана по наблюдаемым тегам."""

from __future__ import annotations

import math
import numpy as np

from .plan import MissionPlan
from .skills import (AlignCargo, MotionPose, MoveAlongBody, PickupCargo, SetPosture,
                     SkillError, SkillErrorType, SkillResult, StepTowardPose, TurnDog,
                     MISSION_HEIGHT_MM, FORWARD_SPEED, SIDE_SPEED, observe_tag_poses)

TAG_SIZE_MM = 27.0
CARGO_CENTER_TOLERANCE_MM = 10.0
CARGO_LATERAL_MM_PER_SECOND = 24.0
GATE_SEARCH_STEP_DEG = 20
GATE_PARTIAL_SEARCH_STEP_DEG = 10
GATE_SEARCH_MAX_STEPS = math.ceil(360 / GATE_SEARCH_STEP_DEG)
GATE_GROUPS = (
    ((22, 23), (24, 25), (26, 27), (28, 29)),
    ((32, 33), (34, 35), (36, 37), (38, 39)),
    ((44, 45), (46, 47), (48, 49)),
)


def _tag(number: int) -> str:
    return f"tag36h11:{number}"


def _error(kind, message):
    return SkillResult(SkillError(kind, message))


class PlanTransitionError(Exception):
    """Переход не описан в plan.mmd."""


class MissionPlanner:
    """Одна итерация делает не более одного шага движения и затем требует новый кадр."""

    def __init__(self, supervisor, *, skip_cargo_approach: bool = False):
        self.supervisor = supervisor
        self.context = supervisor.context
        self.plan = MissionPlan()
        self.skip_cargo_approach = skip_cargo_approach
        self.state = "START_BASE"
        self.first_boundary: int | None = None
        self.ccw_steps = 0
        self.passed_gate = [-1, -1, -1]
        self.gate_search_steps = [0, 0, 0]
        self.gate_search_degrees = [0, 0, 0]
        self.gate_52_search_degrees = 0
        self.gate_posture_ready = [False, False, False]
        self.gate_not_found_group: int | None = None
        self._last_observation_pitch = 0
        self.done = False

    def _transition(self, target: str):
        if not self.plan.allows(self.state, target):
            raise PlanTransitionError(f"Нет перехода в plan.mmd: {self.state} -> {target}")
        self.context.logger.info("План: %s -> %s", self.state, target)
        if target.startswith("SELECT_GATE_") and target != self.state:
            group = int(target[-1]) - 1
            self.gate_search_steps[group] = 0
            self.gate_search_degrees[group] = 0
            self.gate_posture_ready[group] = False
        self.state = target
        self.done = target == "[*]"
        self.context.target_camera_mm = None
        if hasattr(self.context.camera, "set_mission_view"):
            self.context.camera.set_mission_view(self.plan.labels.get(target, "Миссия выполнена"), None)

    def _observe(self, ids, *, required=None, fallback_merge=False,
                 fallback_single=False, reuse_pitch=False):
        sizes = {_tag(number): TAG_SIZE_MM for number in ids}
        if required is None:
            required = lambda poses: any(poses.values())
        observed = observe_tag_poses(self.context, sizes, required,
                                     label=f"План {self.state}", reuse_pitch=reuse_pitch)
        self._last_observation_pitch = observed.pitch_deg
        detections = observed.poses
        if fallback_merge and observed.at_twenty is not None and not required(detections):
            detections = {**observed.at_zero, **observed.at_twenty}
        if fallback_single and not required(detections):
            # Брать одну из поз целиком: теги разных кадров не образуют ворота.
            frames = [(0, observed.at_zero), (20, observed.at_twenty)]
            partial_frames = [
                (min(number for number in ids if poses.get(_tag(number))), pitch, poses)
                for pitch, poses in frames if poses
                and any(poses.get(_tag(number)) for number in ids)
            ]
            if partial_frames:
                _, self._last_observation_pitch, detections = min(partial_frames)
        self.context.logger.debug("План %s: детекции=%s", self.state,
                                  {tag: len(items) for tag, items in detections.items()})
        for tag, items in detections.items():
            for index, detection in enumerate(items):
                self.context.logger.debug("План %s: %s[%d] pose_t=%s pose_R=%s",
                                          self.state, tag, index,
                                          np.asarray(detection.pose_t).reshape(-1).tolist(),
                                          np.asarray(detection.pose_R).tolist())
        return detections

    @staticmethod
    def _position(detection):
        pose = np.asarray(detection.pose_t, dtype=float).reshape(-1)
        if pose.shape != (3,) or not np.isfinite(pose).all() or pose[2] <= 0:
            raise ValueError("Некорректная поза тега")
        return pose

    def _skill(self, skill_type, *args, skill_args=(), skill_kwargs=None, **kwargs):
        return self.supervisor.execute_skill(skill_type, *args,
                                             skill_args=skill_args, skill_kwargs=skill_kwargs,
                                             **kwargs)

    def _posture(self, height, pitch, *, center_y=False):
        self.context.target_camera_mm = None
        self.context.logger.debug("План %s: корпус Z=%.1f мм p=%.1f° center_y=%s",
                                  self.state, height, pitch, center_y)
        return self._skill(SetPosture, skill_args=(height, pitch),
                           skill_kwargs={"center_y": center_y})

    def _move_to_camera_point(self, position, label, *, max_step_seconds=None):
        camera_position = np.asarray(position, dtype=float).reshape(3).copy()
        if self._last_observation_pitch == 20:
            angle = math.radians(20)
            y, z = float(camera_position[1]), float(camera_position[2])
            camera_position[1] = math.cos(angle) * y + math.sin(angle) * z
            camera_position[2] = -math.sin(angle) * y + math.cos(angle) * z
            self.context.logger.debug("План %s: цель из p=20 пересчитана для p=0: %s мм",
                                      self.state, camera_position.tolist())
        if not np.isfinite(camera_position).all() or camera_position[2] <= 0:
            return _error(SkillErrorType.RETRYABLE,
                          "После пересчёта позы цель не находится впереди камеры")
        self.context.target_camera_mm = tuple(float(v) for v in camera_position)
        target = MotionPose(float(camera_position[2]), -float(camera_position[0]), 0.0)
        self.context.logger.info("План %s: %s; цель камеры X=%.1f Y=%.1f Z=%.1f мм; "
                                 "цель движения X=%.1f Y=%.1f мм",
                                 self.state, label, *self.context.target_camera_mm,
                                 target.x_mm, target.y_mm)
        skill_kwargs = {"label": label}
        if max_step_seconds is not None:
            skill_kwargs["max_step_seconds"] = max_step_seconds
        return self._skill(StepTowardPose, MotionPose(0.0, 0.0, 0.0), target,
                           skill_kwargs=skill_kwargs, position_tolerance_mm=10.0)

    def _cargo_detection(self):
        tag = _tag(self.context.cargo_id)
        detected = self._observe(
            (0, 1), required=lambda poses: bool(poses.get(tag)), reuse_pitch=True,
        )
        candidates = detected.get(tag, [])
        if not candidates:
            raise RuntimeError(f"Выбранный груз {tag} потерян; видны теги {list(detected)}")
        chosen = max(candidates, key=self._vertical_score)
        self.context.logger.debug("План %s: выбран %s из %d вхождений, score=%.3f",
                                  self.state, tag, len(candidates), self._vertical_score(chosen))
        return chosen

    @staticmethod
    def _vertical_score(detection):
        rotation = np.asarray(detection.pose_R, dtype=float)
        return abs(float(rotation[1, 2])) if rotation.shape == (3, 3) else -1.0

    def _level_xz(self, vector):
        """Горизонтальная проекция в системе камеры при p=0."""
        vector = np.asarray(vector, dtype=float).reshape(3)
        if not np.isfinite(vector).all():
            raise ValueError("Некорректный вектор тега груза")
        pitch = math.radians(self._last_observation_pitch)
        return np.array((float(vector[0]),
                         -math.sin(pitch) * float(vector[1])
                         + math.cos(pitch) * float(vector[2])))

    def step(self) -> SkillResult:
        try:
            return self._step()
        except PlanTransitionError as error:
            self.context.logger.exception("План %s: ошибка графа", self.state)
            return _error(SkillErrorType.CRITICAL, str(error))
        except (RuntimeError, ValueError) as error:
            self.context.logger.warning("План %s: %s", self.state, error)
            return _error(SkillErrorType.RETRYABLE, str(error))
        except Exception as error:
            self.context.logger.exception("План %s: неожиданная ошибка", self.state)
            return _error(SkillErrorType.CRITICAL, str(error))

    def _step(self) -> SkillResult:
        state = self.state
        self.context.logger.debug("План: состояние %s", state)
        if state == "START_BASE":
            result = self._posture(MISSION_HEIGHT_MM, 0, center_y=True)
            if result.success:
                self._transition("SEARCH_CARGO_CW")
            return result

        if state in ("SEARCH_CARGO_CW", "SEARCH_CARGO_CCW"):
            detected = self._observe(
                (0, 1, 10, 21),
                required=lambda poses: bool(poses.get(_tag(0)) or poses.get(_tag(1))),
                fallback_merge=True,
            )
            cargo = [d for tag in (_tag(0), _tag(1)) for d in detected.get(tag, [])]
            if cargo:
                self._transition("SELECT_CARGO_FACE")
                return SkillResult()
            boundaries = {n for n in (10, 21) if detected.get(_tag(n))}
            self.context.logger.debug("План %s: границы=%s, первая=%s, шагов CCW=%d",
                                      state, sorted(boundaries), self.first_boundary, self.ccw_steps)
            if state == "SEARCH_CARGO_CW":
                if boundaries:
                    self.first_boundary = min(boundaries)
                    self.ccw_steps = 0
                    self.context.logger.info("Поиск груза: граница %d, меняю CW на CCW",
                                             self.first_boundary)
                    self._transition("SEARCH_CARGO_CCW")
                else:
                    self._transition("SEARCH_STEP_CW")
            elif (self.ccw_steps > 0 and self.first_boundary is not None
                  and 31 - self.first_boundary in boundaries):
                self._transition("CARGO_NOT_FOUND")
            else:
                self._transition("SEARCH_STEP_CCW")
            return SkillResult()

        if state in ("SEARCH_STEP_CW", "SEARCH_STEP_CCW"):
            direction = "cw" if state.endswith("CW") and not state.endswith("CCW") else "ccw"
            result = self._skill(TurnDog, skill_args=(25, direction))
            if result.success:
                if direction == "ccw":
                    self.ccw_steps += 1
                self._transition("SEARCH_CARGO_CW" if direction == "cw" else "SEARCH_CARGO_CCW")
            return result

        if state == "CARGO_NOT_FOUND":
            return _error(SkillErrorType.NOT_FOUND, "Груз не найден между тегами 10 и 21")

        if state == "SELECT_CARGO_FACE":
            detected = self._observe(
                (0, 1), required=lambda poses: bool(poses.get(_tag(0)) or poses.get(_tag(1))),
            )
            candidates = [(number, d) for number in (0, 1)
                          for d in detected.get(_tag(number), [])]
            if not candidates:
                return _error(SkillErrorType.RETRYABLE, "Груз исчез из кадра")
            number, detection = max(candidates, key=lambda pair: self._vertical_score(pair[1]))
            if self._vertical_score(detection) < 0:
                return _error(SkillErrorType.RETRYABLE, "Нет ориентации тега груза")
            self.context.cargo_id = number
            self.context.logger.info("Выбран груз %d из %d вхождений, вертикальность=%.3f",
                                     number, len(candidates), self._vertical_score(detection))
            if self.skip_cargo_approach:
                position = self._position(detection)
                distance = float(np.linalg.norm(self._level_xz(position)))
                self.context.logger.info("Пропуск подхода к грузу %d: текущее расстояние %.1f мм",
                                         number, distance)
                if not 70 <= distance <= 100:
                    return _error(SkillErrorType.RETRYABLE,
                                  f"Для пропуска подхода поставьте груз на расстоянии 70–100 мм; "
                                  f"сейчас {distance:.1f} мм")
                self._transition("ALIGN_CARGO")
                return SkillResult()
            self._transition("PLAN_CARGO_CENTER")
            return SkillResult()

        if state == "PLAN_CARGO_CENTER":
            detection = self._cargo_detection()
            position = self._position(detection)
            self.context.logger.info("Груз %d: начинаю подход с центрированием тега; "
                                     "X=%.1f мм, Z=%.1f мм",
                                     self.context.cargo_id, position[0], position[2])
            self._transition("APPROACH_CARGO_FAR")
            return SkillResult()

        if state in ("APPROACH_CARGO_FAR", "APPROACH_CARGO_NEAR"):
            detection = self._cargo_detection()
            position = self._position(detection)
            leveled = self._level_xz(position)
            distance = float(np.linalg.norm(leveled))
            x_error = float(position[0])
            self.context.logger.info("План %s: тег груза X=%.1f мм, расстояние=%.1f мм; "
                                     "допуск центра %.1f мм",
                                     state, x_error, distance, CARGO_CENTER_TOLERANCE_MM)
            self.context.target_camera_mm = tuple(float(v) for v in position)
            if state == "APPROACH_CARGO_FAR" and distance <= 150:
                self._transition("APPROACH_CARGO_NEAR")
                return SkillResult()
            if distance < 70:
                self.context.logger.info("План %s: груз слишком близко, короткий шаг назад", state)
                return self._skill(MoveAlongBody, skill_args=("x", -FORWARD_SPEED),
                                   skill_kwargs={"seconds": 1.0,
                                                 "label": f"Отступаю от груза {self.context.cargo_id}"})
            if abs(x_error) > CARGO_CENTER_TOLERANCE_MM:
                speed = -SIDE_SPEED if x_error > 0 else SIDE_SPEED
                duration = min(1.0, max(0.5,
                                        abs(x_error) / CARGO_LATERAL_MM_PER_SECOND))
                self.context.logger.info("План %s: центрирую тег, move_y(%.1f) на %.2f с "
                                         "при X=%.1f мм", state, speed, duration, x_error)
                return self._skill(MoveAlongBody, skill_args=("y", speed),
                                   skill_kwargs={"seconds": duration,
                                                 "label": f"Центрирую тег груза {self.context.cargo_id}"})
            if 70 <= distance <= 100:
                self._transition("ALIGN_CARGO")
                return SkillResult()
            self.context.logger.info("План %s: тег по центру, шаг вперёд к грузу", state)
            return self._skill(MoveAlongBody, skill_args=("x", FORWARD_SPEED),
                               skill_kwargs={"seconds": 1.0,
                                             "label": f"Подхожу к грузу {self.context.cargo_id}"})

        if state == "ALIGN_CARGO":
            result = self._skill(AlignCargo)
            if result.success:
                self._transition("PICKUP_CARGO")
            return result
        if state == "PICKUP_CARGO":
            result = self._skill(PickupCargo)
            if result.success:
                self._transition("RESET_AFTER_PICKUP")
            elif result.error.kind == SkillErrorType.RETRYABLE:
                self._transition("ALIGN_CARGO")
                return SkillResult()
            return result
        if state == "RESET_AFTER_PICKUP":
            result = self._posture(MISSION_HEIGHT_MM, 0, center_y=True)
            if result.success:
                self._transition("SELECT_GATE_1")
            return result

        if state.startswith("SELECT_GATE_"):
            group = int(state[-1]) - 1
            if not self.gate_posture_ready[group]:
                result = self._posture(MISSION_HEIGHT_MM, 0)
                if result.success:
                    self.gate_posture_ready[group] = True
                return result
            remaining_pairs = GATE_GROUPS[group][self.passed_gate[group] + 1:]
            ids = [n for pair in remaining_pairs for n in pair]
            detected = self._observe(
                ids,
                required=lambda poses: any(
                    all(poses.get(_tag(number)) for number in pair)
                    for pair in remaining_pairs
                ),
                fallback_single=True,
            )
            self.context.logger.debug("План %s: уже пройдена пара с индексом %d",
                                      state, self.passed_gate[group])
            for index, pair in enumerate(GATE_GROUPS[group]):
                if index <= self.passed_gate[group]:
                    continue
                if all(detected.get(_tag(n)) for n in pair):
                    if index > self.passed_gate[group] + 1:
                        skipped = GATE_GROUPS[group][self.passed_gate[group] + 1:index]
                        self.context.logger.info("Участок %d: пропущены невидимые пары %s",
                                                 group + 1, skipped)
                        self.passed_gate[group] = index - 1
                    self.context.logger.info("Участок %d: выбрана пара %d-%d (приоритет %d)",
                                             group + 1, pair[0], pair[1], index + 1)
                    self._transition(f"GATE_{pair[0]}_{pair[1]}")
                    return SkillResult()
            partial = next((pair for index, pair in enumerate(GATE_GROUPS[group])
                            if index > self.passed_gate[group]
                            and any(detected.get(_tag(n)) for n in pair)), None)
            if partial is not None:
                # Чётный тег слева, нечётный справа: искать отсутствующий
                # тег в соответствующую сторону, не угадывая центр ворот.
                even, odd = partial
                direction = "cw" if detected.get(_tag(even)) else "ccw"
                angle = GATE_PARTIAL_SEARCH_STEP_DEG
                self.context.logger.info("Участок %d: из пары %d-%d виден только %d; "
                                         "ищу %d поворотом %s на %d°",
                                         group + 1, even, odd,
                                         even if direction == "cw" else odd,
                                         odd if direction == "cw" else even,
                                         direction, angle)
            else:
                direction = "cw"
                angle = GATE_SEARCH_STEP_DEG
                self.context.logger.info("Участок %d: пары ворот не видно; "
                                         "поисковый поворот %s на %d°",
                                         group + 1, direction, angle)
            if self.gate_search_degrees[group] >= 360:
                self.gate_not_found_group = group + 1
                self._transition("GATE_NOT_FOUND")
                return SkillResult()
            result = self._skill(TurnDog, skill_args=(angle, direction))
            if result.success:
                self.gate_search_steps[group] += 1
                self.gate_search_degrees[group] += angle
                self.context.logger.info("Участок %d: поисковый поворот %d завершён; "
                                         "сумма поворотов %d°/360°",
                                         group + 1, self.gate_search_steps[group],
                                         self.gate_search_degrees[group])
            return result

        if state == "GATE_NOT_FOUND":
            return _error(SkillErrorType.NOT_FOUND,
                          f"Не найдена полная пара ворот участка {self.gate_not_found_group} "
                          "за расчётный полный оборот")

        if state.startswith("GATE_"):
            first, second = map(int, state.split("_")[1:])
            group = 0 if first < 30 else 1 if first < 40 else 2 if first < 50 else 3
            detected = self._observe(
                (first, second),
                required=lambda poses: bool(poses.get(_tag(first)) and poses.get(_tag(second))),
                fallback_single=True,
            )
            if not detected.get(_tag(first)) or not detected.get(_tag(second)):
                if group == 3:
                    if self.gate_52_search_degrees >= 360:
                        return _error(SkillErrorType.NOT_FOUND,
                                      f"Не найдена полная пара {first}-{second} за расчётный полный оборот")
                    if detected.get(_tag(first)) or detected.get(_tag(second)):
                        direction = "cw" if detected.get(_tag(first)) else "ccw"
                        angle = GATE_PARTIAL_SEARCH_STEP_DEG
                    else:
                        direction = "cw"
                        angle = GATE_SEARCH_STEP_DEG
                    self.context.logger.info("Пара %d-%d неполная; видны %s, "
                                             "ищу поворотом %s на %d°",
                                             first, second, list(detected), direction, angle)
                    result = self._skill(TurnDog, skill_args=(angle, direction))
                    if result.success:
                        self.gate_52_search_degrees += angle
                    return result
                self.context.logger.info("Участок %d: пара %d-%d потеряна; заново выбираю "
                                         "наименьшую видимую пару", group + 1, first, second)
                self._transition(f"SELECT_GATE_{group + 1}")
                return SkillResult()
            a = self._position(detected[_tag(first)][0])
            b = self._position(detected[_tag(second)][0])
            midpoint = (a + b) / 2
            self.context.logger.debug("План %s: центр ворот X=%.1f Y=%.1f Z=%.1f мм",
                                      state, *midpoint)
            if math.hypot(float(midpoint[0]), float(midpoint[2])) <= 10:
                if group == 3:
                    self._transition("APPROACH_50")
                else:
                    index = GATE_GROUPS[group].index((first, second))
                    self.passed_gate[group] = index
                    next_after_last = ("APPROACH_30", "APPROACH_40", "GATE_52_53")
                    target = (next_after_last[group]
                              if index == len(GATE_GROUPS[group]) - 1 else f"SELECT_GATE_{group + 1}")
                    self._transition(target)
                return SkillResult()
            result = self._posture(MISSION_HEIGHT_MM, 0)
            if not result.success:
                return result
            return self._move_to_camera_point(midpoint, f"Иду к тегам {first}-{second}")

        if state in ("APPROACH_30", "APPROACH_40"):
            number = int(state.split("_")[1])
            detected = self._observe((number,), required=lambda poses: bool(poses.get(_tag(number))))
            if not detected.get(_tag(number)):
                return _error(SkillErrorType.RETRYABLE, f"Тег {number} не виден")
            position = self._position(detected[_tag(number)][0])
            self.context.logger.debug("План %s: тег %d X=%.1f Y=%.1f Z=%.1f мм",
                                      state, number, *position)
            if math.hypot(float(position[0]), float(position[2])) <= 50:
                self._transition(f"TURN_{number}")
                return SkillResult()
            result = self._posture(MISSION_HEIGHT_MM, 0)
            if not result.success:
                return result
            target = position.copy()
            target[2] = max(1.0, target[2] - 50.0)
            return self._move_to_camera_point(target, f"Иду к тегу {number}")

        if state in ("TURN_30", "TURN_40"):
            result = self._skill(TurnDog, skill_args=(90, "cw"))
            if result.success:
                self._transition("SELECT_GATE_2" if state == "TURN_30" else "SELECT_GATE_3")
            return result

        if state == "APPROACH_50":
            self.context.camera.set_mission_view("Ожидаю координаты и размер тега 50", None)
            return _error(SkillErrorType.NOT_FOUND,
                          "Для тега 50 ещё не заданы размер и целевая поза; выгрузка не запущена")
        if state == "UNLOAD_CARGO":
            result = self._skill(UnloadCargo)
            if result.success:
                self._transition("[*]")
            return result
        return _error(SkillErrorType.CRITICAL, f"Неизвестное состояние {state}")
