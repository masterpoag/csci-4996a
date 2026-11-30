import atexit
import logging
import sys
from datetime import datetime
from pathlib import Path


_LOG_DIRECTORY = Path(__file__).parent / "logs"
LOG_DIRECTORY = _LOG_DIRECTORY  # used by demo.py to put its csv next to the logs
_YELLOW = "\033[33m"
_RED = "\033[31m"
_RESET = "\033[0m"


class _RunLogHandler(logging.Handler):
    def __init__(self) -> None:
        super().__init__()
        self.setFormatter(logging.Formatter())
        _LOG_DIRECTORY.mkdir(parents=True, exist_ok=True)
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self._run_file = (_LOG_DIRECTORY / f"{timestamp}.txt").open(
            "w", encoding="utf-8"
        )
        self._latest_file = (_LOG_DIRECTORY / "latest.txt").open(
            "w", encoding="utf-8"
        )

    def emit(self, record: logging.LogRecord) -> None:
        label = "log" if record.levelno < logging.WARNING else "Warning"
        color = _YELLOW if record.levelno >= logging.WARNING else ""
        if record.levelno >= logging.ERROR:
            label = "Error"
            color = _RED

        timestamp = datetime.fromtimestamp(record.created).astimezone().isoformat(
            timespec="milliseconds"
        )
        line = (
            f"[{timestamp}] [{Path(record.pathname).name}]: "
            f"{label} {record.getMessage()}"
        )
        if record.exc_info:
            line += "\n" + self.formatter.formatException(record.exc_info)
        file_line = f"{color}{line}{_RESET}" if color else line

        with self.lock:
            self._run_file.write(file_line + "\n")
            self._run_file.flush()
            self._latest_file.write(file_line + "\n")
            self._latest_file.flush()

            stream = sys.stderr if record.levelno >= logging.WARNING else sys.stdout
            if color and stream.isatty():
                line = f"{color}{line}{_RESET}"
            stream.write(line + "\n")
            stream.flush()

    def close(self) -> None:
        with self.lock:
            self._run_file.close()
            self._latest_file.close()
        super().close()


def _install_handler() -> None:
    root_logger = logging.getLogger()
    if any(getattr(handler, "_is_run_log_handler", False) for handler in root_logger.handlers):
        return

    handler = _RunLogHandler()
    handler._is_run_log_handler = True
    root_logger.addHandler(handler)
    if root_logger.level > logging.INFO:
        root_logger.setLevel(logging.INFO)
    atexit.register(handler.close)


_install_handler()


def log(message: object) -> None:
    logging.getLogger().info(str(message), stacklevel=2)


def warning(message: object) -> None:
    logging.getLogger().warning(str(message), stacklevel=2)


def error(message: object) -> None:
    logging.getLogger().error(str(message), stacklevel=2)
