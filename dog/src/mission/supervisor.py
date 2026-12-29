"""Исполнение скиллов миссии и регистрация их результатов."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any
import time

from .skills import Skill, SkillError, SkillErrorType, SkillResult

if TYPE_CHECKING:
    from logging import Logger
    from .core import MissionContext


class MissionSupervisor:
    """Хранит контекст миссии и выполняет запрошенный скилл."""

    def __init__(self, logger: Logger, context: MissionContext):
        self.logger = logger
        self.context = context

    def execute_skill(
        self,
        skill_type: type[Skill],
        *args,
        skill_args: tuple[Any, ...] = (),
        skill_kwargs: dict[str, Any] | None = None,
        **kwargs,
    ) -> SkillResult:
        """Создать и выполнить скилл без повторных попыток.

        ``skill_args`` и ``skill_kwargs`` передаются конструктору, остальные
        аргументы — методу ``execute``. Ошибка создания скилла пробрасывается.
        """
        if not isinstance(skill_type, type) or not issubclass(skill_type, Skill):
            raise TypeError("skill_type must be a Skill subclass")
        name = skill_type.__name__
        self.logger.debug("Скилл %s: конструктор args=%r kwargs=%r; execute args=%r kwargs=%r",
                          name, skill_args, skill_kwargs, args, kwargs)
        try:
            skill = skill_type(*skill_args, **(skill_kwargs or {}))
        except Exception:
            self.logger.exception("Скилл %s: ошибка инициализации", name)
            raise

        started = time.monotonic()
        try:
            description = skill.describe(self.context, *args, **kwargs)
            self.logger.info("Скилл %s: запуск — %s", name, description)
            self.logger.debug("Скилл %s: цель камеры=%r мм", name,
                              self.context.target_camera_mm)
            if hasattr(self.context.camera, "set_mission_view"):
                self.context.camera.set_mission_view(
                    description,
                    self.context.target_camera_mm,
                )
            result = skill.execute(self.context, *args, **kwargs)
        except Exception as error:
            self.logger.exception("Скилл %s завершился исключением", name)
            result = SkillResult(SkillError(
                SkillErrorType.CRITICAL, f"Скилл {name} завершился исключением: {error}"
            ))

        if (not isinstance(result, SkillResult)
                or (result.error is not None and not isinstance(result.error, SkillError))):
            result = SkillResult(SkillError(
                SkillErrorType.CRITICAL, f"Скилл {name} вернул некорректный результат"
            ))

        if result.error is None:
            self.logger.info("Скилл %s: выполнен за %.2f с; результат=%r",
                             name, time.monotonic() - started, result.value)
        elif result.error.kind == SkillErrorType.CRITICAL:
            self.logger.error("Скилл %s: ошибка за %.2f с: %s (%s)",
                              name, time.monotonic() - started,
                              result.error.description, result.error.kind)
        else:
            self.logger.warning("Скилл %s: ошибка за %.2f с: %s (%s)",
                                name, time.monotonic() - started,
                                result.error.description, result.error.kind)
        return result

    def run_mission(self, *, max_steps: int = 500, max_retries: int = 5,
                    skip_cargo_approach: bool = False) -> SkillResult:
        """Исполняет план по одному наблюдаемому шагу, останавливаясь при ошибке."""
        from .planner import MissionPlanner

        try:
            planner = MissionPlanner(self, skip_cargo_approach=skip_cargo_approach)
        except Exception as error:
            self.logger.exception("Миссия: не удалось загрузить plan.mmd")
            return SkillResult(SkillError(
                SkillErrorType.CRITICAL, f"Не удалось загрузить план миссии: {error}"
            ))
        retries = 0
        try:
            try:
                self.logger.info('Миссия: подготовка — pace("slow"), высота корпуса 60 мм, p=0°')
                self.context.dog.pace("slow")
                self.logger.debug('Миссия: pace("slow") выполнен')
                self.context.dog.translation("z", 60)
                self.context.current_height_mm = 60.0
                self.logger.debug('Миссия: translation("z", 60) выполнен')
                self.context.dog.attitude("p", 0)
                self.context.current_pitch_deg = 0.0
                self.logger.debug('Миссия: attitude("p", 0) выполнен')
            except Exception as error:
                self.logger.exception("Миссия: ошибка подготовки робота")
                return SkillResult(SkillError(
                    SkillErrorType.CRITICAL, f"Не удалось подготовить робота к миссии: {error}"
                ))
            for step in range(max_steps):
                self.logger.info("Миссия: шаг %d, состояние %s", step + 1, planner.state)
                result = planner.step()
                if planner.done:
                    self.logger.info("Миссия выполнена")
                    return SkillResult(value=True)
                if result.success:
                    retries = 0
                    continue
                if result.error.kind != SkillErrorType.RETRYABLE:
                    self.logger.error("Миссия остановлена в %s: %s (%s)", planner.state,
                                      result.error.description, result.error.kind)
                    return result
                retries += 1
                self.logger.warning("Миссия: повтор %d/%d, %s", retries, max_retries,
                                    result.error.description)
                if retries >= max_retries:
                    self.logger.error("Миссия остановлена в %s: исчерпаны повторы, %s",
                                      planner.state, result.error.description)
                    return result
                time.sleep(0.2)
            self.logger.error("Миссия остановлена в %s: превышен лимит %d шагов",
                              planner.state, max_steps)
            return SkillResult(SkillError(SkillErrorType.CRITICAL,
                                          f"Превышен лимит {max_steps} шагов миссии в {planner.state}"))
        finally:
            try:
                self.context.dog.stop()
                self.logger.debug("Миссия: робот остановлен")
            except Exception:
                self.logger.exception("Миссия: не удалось остановить робота")
