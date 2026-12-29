from typing import Dict, Any
from pathlib import Path
import ast, shlex, importlib.util, sys, uuid
import threading
from prompt_toolkit import PromptSession
from prompt_toolkit.history import FileHistory
from prompt_toolkit.patch_stdout import StdoutProxy
from prompt_toolkit.styles import Style
from xgolib import XGO_DOG

from .logger_fabric import LoggerFabric, logging
from .camera_handler import CameraHandler
from .stderr_filter import filter_apriltag_stderr
from .telemetry import Telemetry


class _LockedDog:
    """
    Обеспечивает последовательный доступ к методам XGO_DOG.

    Передаёт вызовы исходному объекту под общей блокировкой, чтобы команды
    терминала, тестовые сценарии и телеметрия не обращались к UART
    одновременно. Невызываемые атрибуты возвращаются без изменений.
    """

    def __init__(self, dog):
        self._dog = dog
        self._lock = threading.RLock()

    def __getattr__(self, name):
        value = getattr(self._dog, name)
        if not callable(value):
            return value

        def call(*args, **kwargs):
            with self._lock:
                return value(*args, **kwargs)

        return call


# region Runner
class Runner:
    """
    Поддерживает трансляцию камеры, приём команд и запуск тестов на робо-собаке.

    Параметры:
    - logger_fabric: Фабрика логгеров.
    - dog_port: Последовательный порт робота.
    - dog_baud: Скорость подключения к роботу.
    - camera_handler_params: Параметры CameraHandler.
    - telemetry_params: Параметры Telemetry.
    """
    # region Инициализация и остановка
    def __init__(
        self,
        logger_fabric : LoggerFabric,
        *,
        dog_port : str = "/dev/ttyAMA0",
        dog_baud : int = 115200,
        camera_handler_params : Dict[str, Any] | None = None,
        telemetry_params : Dict[str, Any] | None = None,
    ):
        self._logger = logger_fabric.get_logger(f"{type(self).__name__}")
        self._mission_logger = logger_fabric.get_logger("mission", "debug")
        self._cam_handler = None
        self._dog = None
        self._telemetry = None
        self._ready = False
        self._stopped = False
        try:
            self._cam_handler = CameraHandler(logger_fabric, **(camera_handler_params or {}))
            self._dog = _LockedDog(XGO_DOG(port=dog_port, baud=dog_baud))
            self._telemetry = Telemetry(logger_fabric, self._dog, **(telemetry_params or {}))
        except (Exception, KeyboardInterrupt):
            self._logger.exception("Runner initialization failed")
            self.stop()
            return
        self._ready = True

    @property
    def ready(self):
        """
        Показывает, завершилась ли инициализация и доступен ли запуск тестов.
        """
        return self._ready

    def _reset_dog(self):
        """
        Останавливает движение и сбрасывает состояние робота.
        Ошибка одной команды не препятствует выполнению следующей.
        """
        if self._dog is None:
            return
        for name in ("stop", "load_allmotor", "reset"):
            try:
                getattr(self._dog, name)()
            except Exception:
                self._logger.exception("Robot command failed: %s", name)

    def stop(self):
        """
        Останавливает робота и камеру, закрывает порт. Повторный вызов допустим.
        """
        if self._stopped:
            return
        self._stopped = True
        self._ready = False
        if self._telemetry is not None:
            try:
                self._telemetry.stop()
            except Exception:
                self._logger.exception("Failed to stop telemetry")
        self._reset_dog()
        if self._cam_handler is not None:
            try:
                self._cam_handler.stop()
            except Exception:
                self._logger.exception("Failed to stop camera")
        if self._dog is not None:
            try:
                self._dog.ser.close()
            except Exception:
                self._logger.exception("Failed to close robot connection")
    # endregion

    # region Терминал и команды
    def _prompt(self):
        battery = self._telemetry.battery if self._telemetry is not None else None
        charge = "?" if battery is None else f"{battery}%"
        return [("class:prompt", f"runner [{charge}] > ")]

    def run_terminal(self, main_logger : logging.Logger):
        """
        Принимает команды с историей и завершает ресурсы при выходе.

        Параметры:
        - main_logger: Главный логгер, созданный в main. Его консольные
            обработчики временно перенаправляются через StdoutProxy.
        """
        if not self._ready:
            self._logger.error("Runner is not ready")
            return
        try:
            session = PromptSession(
                message=self._prompt,
                history=FileHistory("/home/pi/robotrio/logs/.runner_history"),
                style=Style.from_dict({"prompt": "ansicyan bold"}),
                refresh_interval=0.5,
            )
            with StdoutProxy(raw=True) as output, filter_apriltag_stderr(output):
                handlers = [
                    handler for handler in main_logger.handlers
                    if isinstance(handler, logging.StreamHandler)
                    and not isinstance(handler, logging.FileHandler)
                ]
                streams = [(handler, handler.stream) for handler in handlers]
                try:
                    for handler in handlers:
                        handler.setStream(output)
                    while True:
                        try:
                            command = session.prompt().strip()
                        except KeyboardInterrupt:
                            continue
                        except EOFError:
                            break
                        if not command:
                            continue
                        self._logger.info("Command: %s", command)
                        try:
                            if not self._execute_command(command):
                                break
                        except KeyboardInterrupt:
                            self._logger.info("Command interrupted")
                        except Exception:
                            self._logger.exception("Command execution failed")
                finally:
                    for handler, stream in streams:
                        handler.setStream(stream)
        except (Exception, KeyboardInterrupt):
            self._logger.exception("Terminal stopped unexpectedly")
        finally:
            self.stop()

    def _execute_command(self, command : str):
        """
        Выполняет команду; возвращает False при запросе выхода.
        """
        if not self._ready:
            self._logger.error("Runner is not ready")
            return False
        if command == "dog" or command.startswith("dog "):
            self._run_dog_command(command[3:].strip())
            return True
        try:
            parts = shlex.split(command)
        except ValueError as error:
            self._logger.error("Invalid command: %s", error)
            return True
        if not parts:
            return True
        name, *args = parts
        if name in ("stop", "help", "shot") and args:
            self._logger.warning("Usage: %s", name)
            return True
        if name == "stop":
            return False
        if name == "help":
            self._logger.info(
                "Commands:\n"
                "  - help -- show help\n"
                "  - shot -- take a camera snapshot\n"
                "  - run <name> -- run a Python test file\n"
                "  - mission <run|search|step|align|pickup|turn|unload> -- run mission or one skill\n"
                "  - mission run --skip-cargo-approach -- skip approach at 70–100 mm, cargo right of camera\n"
                "  - dog <method>(<args>) -- call an XGO_DOG API method\n"
                "  - stop -- exit the program"
            )
        elif name == "shot":
            self._cam_handler.shot()
        elif name == "run":
            if len(args) != 1:
                self._logger.error("Usage: run <name>")
            else:
                self._run(args[0])
        elif name == "mission":
            skip_cargo_approach = args == ["run", "--skip-cargo-approach"]
            if not skip_cargo_approach and (len(args) != 1 or args[0] not in {
                "run", "search", "step", "align", "pickup", "turn", "unload"
            }):
                self._logger.error("Usage: mission <run|search|step|align|pickup|turn|unload> "
                                   "or mission run --skip-cargo-approach")
            else:
                self._run_mission_test(args[0], skip_cargo_approach=skip_cargo_approach)
        else:
            self._logger.error("Unknown command: %s", name)
        return True

    def _run_mission_test(self, name: str, *, skip_cargo_approach: bool = False):
        """Запускает один скилл миссии с фиксированными параметрами для проверки."""
        from mission.core import MissionContext
        from mission.skills import (
            AlignCargo, MotionPose, PickupCargo, SearchTags,
            StepTowardPose, TurnDog, UnloadCargo,
        )
        from mission.supervisor import MissionSupervisor

        tag = "tag36h11:0"
        size_mm = 27.0
        context = MissionContext(
            dog=self._dog,
            camera=self._cam_handler,
            logger=self._mission_logger,
            cargo_vars={tag: size_mm, "tag36h11:1": size_mm},
            walls=None,
        )
        context.cargo_id = 0
        supervisor = MissionSupervisor(self._mission_logger, context)

        try:
            if name == "run":
                result = supervisor.run_mission(skip_cargo_approach=skip_cargo_approach)
                if result.success:
                    self._mission_logger.info("Миссия завершена")
                    self._cam_handler.set_mission_view("Миссия завершена", None)
                else:
                    self._mission_logger.error("Миссия остановлена: %s", result.error)
                    self._cam_handler.set_mission_view(
                        f"Миссия остановлена: {result.error.description}", None
                    )
            elif name == "search":
                supervisor.execute_skill(SearchTags, skill_args=([tag],))
            elif name == "step":
                supervisor.execute_skill(
                    StepTowardPose,
                    MotionPose(0.0, 0.0, 0.0),
                    MotionPose(100.0, 0.0, 0.0),
                )
            elif name == "align":
                supervisor.execute_skill(AlignCargo)
            elif name == "pickup":
                supervisor.execute_skill(PickupCargo)
            elif name == "turn":
                supervisor.execute_skill(TurnDog, skill_args=(90.0, "cw"))
            elif name == "unload":
                supervisor.execute_skill(UnloadCargo)
        finally:
            self._dog.stop()

    def _run_dog_command(self, expression : str):
        """Вызывает публичный метод XGO_DOG с аргументами-литералами."""
        if not expression:
            self._logger.error('Usage: dog pace("slow")')
            return
        try:
            call = ast.parse(expression, mode="eval").body
            if not isinstance(call, ast.Call) or not isinstance(call.func, ast.Name):
                raise ValueError("expected a method call, for example pace(\"slow\")")
            method_name = call.func.id
            if method_name.startswith("_"):
                raise ValueError("private methods are unavailable")
            args = [ast.literal_eval(arg) for arg in call.args]
            if any(keyword.arg is None for keyword in call.keywords):
                raise ValueError("keyword expansion is unavailable")
            kwargs = {keyword.arg: ast.literal_eval(keyword.value) for keyword in call.keywords}
            if len(kwargs) != len(call.keywords):
                raise ValueError("duplicate keyword arguments")
        except (SyntaxError, ValueError, TypeError, RecursionError, MemoryError) as error:
            self._logger.error("Invalid dog command: %s", error)
            return

        method = getattr(self._dog, method_name, None)
        if not callable(method):
            self._logger.error("Unknown dog API method: %s", method_name)
            return
        result = method(*args, **kwargs)
        if result is not None:
            self._logger.info("dog.%s returned: %r", method_name, result)
    # endregion

    # region Загрузка и выполнение тестов
    def _import_module(self, name):
        """
        Загружает Python-файл по пути относительно рабочей папки.
        Расширение .py можно опустить. Каждый запуск использует новый модуль.
        """
        module_name = f"_robotrio_test_{uuid.uuid4().hex}"
        try:
            file_path = Path(name)
            if file_path.suffix != ".py":
                file_path = Path(f"{file_path}.py")
            file_path = file_path.resolve()
            if not file_path.is_file():
                self._logger.error("Could not find file: %s", file_path)
                return
            spec = importlib.util.spec_from_file_location(module_name, file_path)
            if spec is None or spec.loader is None:
                self._logger.error("Could not load module: %s", file_path)
                return
            module = importlib.util.module_from_spec(spec)
            sys.modules[module_name] = module
            spec.loader.exec_module(module)
        except (Exception, KeyboardInterrupt, SystemExit):
            sys.modules.pop(module_name, None)
            self._logger.exception("Module loading failed: %s", name)
            return
        return module

    def _run(self, name):
        """
        Вызывает main(logger, dog, camera); после теста останавливает робота.
        """
        if not self._ready:
            self._logger.error("Runner is not ready")
            return
        module = None
        try:
            module = self._import_module(name)
            if module is None:
                return
            if not callable(getattr(module, "main", None)):
                self._logger.error("Test module has no callable main: %s", name)
                return
            module.main(self._logger, self._dog, self._cam_handler)
            self._logger.info("Test completed: %s", name)
        except KeyboardInterrupt:
            self._logger.info("Test interrupted: %s", name)
        except (Exception, SystemExit):
            self._logger.exception("Test execution failed: %s", name)
        finally:
            try:
                self._reset_dog()
            finally:
                if module is not None:
                    sys.modules.pop(module.__name__, None)
    # endregion
# endregion
