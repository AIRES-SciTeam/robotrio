import json
import socket
import threading
import time

from xgolib import XGO_DOG

from .logger_fabric import LoggerFabric

class Telemetry:
    """
    Считывает состояние робота и передаёт его локальному клиенту по TCP.

    Опрос и отправка работают в отдельных потоках. Каждый новый снимок с
    временной меткой передаётся одной строкой JSON; недоступные значения
    заменяются на None с сохранением длины массивов.

    timeout ограничивает ожидание нового снимка подключённым клиентом:
    при превышении пишется ERROR, но соединение сохраняется. poll_interval
    задаёт паузу между опросами, а show_warnings выбирает уровень сообщений
    о недоступных данных.
    """

    def __init__(
        self, 
        logger_fabric : LoggerFabric,
        dog : XGO_DOG,
        *,
        log_level : str = "info",
        timeout : int = 5,
        show_warnings : bool = True,
        bridge_port : int = 2829,
        poll_interval : float = 0.1,
    ):
        self._logger = logger_fabric.get_logger(f"{type(self).__name__}", log_level)
        self._logger.info("Initializing")
        
        self.dog = dog
        if timeout <= 0:
            raise ValueError("timeout must be positive")
        if poll_interval < 0:
            raise ValueError("poll_interval must be non-negative")
        self.timeout = timeout
        self.show_warnings = show_warnings
        self.bridge_port = bridge_port
        self.poll_interval = poll_interval

        self._reader_thread = threading.Thread(target=self._reader, daemon=True)
        self._stop_event = threading.Event()
        self._bridge_thread = threading.Thread(target=self._bridge, daemon=True)
        self._client_threads = set()
        self._client_threads_lock = threading.Lock()

        self._telemetry_ready = threading.Condition()
        self._sequence = 0
        self._unavailable_fields = set()
        self._telemetry = {
            "timestamp": None,
            "firmware": None,
            "battery": None,
            "acceleration": [None] * 3,
            "gyroscope": [None] * 3,
            "euler_angles": [None] * 3,
            "attitude": [None] * 3,
            "motors_deg": [None] * 15,
        }

        self._reader_thread.start()
        self._bridge_thread.start()
        self._logger.info("Initialized")

    @property
    def battery(self):
        """Последний заряд из фонового опроса или None до первого чтения."""
        with self._telemetry_ready:
            return self._telemetry["battery"]

    def stop(self):
        if self._stop_event.is_set():
            self._log_warning("Is already stopped")
        self._stop_event.set()
        with self._telemetry_ready:
            self._telemetry_ready.notify_all()
        if (
            self._reader_thread.is_alive() and
            self._reader_thread != threading.current_thread()
        ):
            self._reader_thread.join()
        if (
            self._bridge_thread.is_alive() and
            self._bridge_thread != threading.current_thread()
        ):
            self._bridge_thread.join()
        with self._client_threads_lock:
            clients = list(self._client_threads)
        for client in clients:
            if client != threading.current_thread():
                client.join()
        self._logger.info("Stopped")

    def _log_warning(self, message, *args):
        log = self._logger.warning if self.show_warnings else self._logger.debug
        log(message, *args)

    def _read_value(self, name, read, length=None):
        value = None
        try:
            value = read()
            if length is not None:
                if not isinstance(value, (list, tuple)):
                    raise ValueError("expected a sequence")
                if len(value) != length:
                    raise ValueError(f"expected {length} values, got {len(value)}")
                value = list(value)
            elif value is None:
                raise ValueError("no value returned")
        except Exception as error:
            if name not in self._unavailable_fields:
                self._log_warning("Telemetry %s unavailable: %s", name, error)
                self._unavailable_fields.add(name)
            if length is not None:
                if isinstance(value, (list, tuple)):
                    return (list(value[:length]) + [None] * length)[:length]
                return [None] * length
            return None
        if name in self._unavailable_fields:
            self._unavailable_fields.remove(name)
            self._logger.debug("Telemetry %s available again", name)
        return value

    def _read_telemetry(self):
        imu = self._read_value("imu", self.dog.read_imu, 9)
        motors = self._read_value("motors_deg", self.dog.read_motor, 15)
        telemetry = {
            "firmware": self._read_value("firmware", lambda: self.dog.version),
            "battery": self._read_value("battery", self.dog.read_battery),
            "acceleration": imu[0:3],
            "gyroscope": imu[3:6],
            "euler_angles": imu[6:9],
            "attitude": [
                self._read_value("roll", self.dog.read_roll),
                self._read_value("pitch", self.dog.read_pitch),
                self._read_value("yaw", self.dog.read_yaw),
            ],
            "motors_deg": motors,
            "timestamp": time.time(),
        }
        with self._telemetry_ready:
            self._telemetry = telemetry
            self._sequence += 1
            self._telemetry_ready.notify_all()
    def _reader(self):
        self._logger.info("Telemetry reader started")
        while not self._stop_event.is_set():
            try:
                self._read_telemetry()
            except Exception:
                self._logger.exception("Telemetry reader failed; retrying")
            self._stop_event.wait(self.poll_interval)

    def _serve_client(self, connection):
        try:
            with connection:
                connection.settimeout(1.0)
                self._logger.info("Telemetry bridge client connected")
                last_timestamp = None
                while not self._stop_event.is_set():
                    with self._telemetry_ready:
                        updated = self._telemetry_ready.wait_for(
                            lambda: (
                                self._telemetry["timestamp"] is not None
                                and self._telemetry["timestamp"] != last_timestamp
                            ) or self._stop_event.is_set(),
                            timeout=self.timeout,
                        )
                        if self._stop_event.is_set():
                            break
                        if not updated:
                            message = None
                        else:
                            last_timestamp = self._telemetry["timestamp"]
                            sequence = self._sequence
                            message = dict(self._telemetry)
                    if message is None:
                        self._logger.error("No new telemetry for %s seconds", self.timeout)
                        continue
                    message["sequence"] = sequence
                    try:
                        connection.sendall((json.dumps(message) + "\n").encode("utf-8"))
                    except (BrokenPipeError, ConnectionResetError, socket.timeout):
                        break
                self._logger.info("Telemetry bridge client disconnected")
        except OSError as error:
            self._logger.warning("Telemetry bridge client failed: %s", error)
        finally:
            with self._client_threads_lock:
                self._client_threads.discard(threading.current_thread())

    def _bridge(self):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
                server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                server.bind(("127.0.0.1", self.bridge_port))
                server.listen()
                server.settimeout(0.5)
                self._logger.info("Telemetry bridge listening on 127.0.0.1:%s", self.bridge_port)
                while not self._stop_event.is_set():
                    try:
                        connection, _ = server.accept()
                    except socket.timeout:
                        continue
                    client = threading.Thread(
                        target=self._serve_client,
                        args=(connection,),
                        daemon=True,
                    )
                    with self._client_threads_lock:
                        self._client_threads.add(client)
                    client.start()
        except OSError as error:
            self._logger.exception("Telemetry bridge failed: %s", error)
            self._stop_event.set()
