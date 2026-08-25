from __future__ import annotations

import json
import logging
import logging.handlers
import sys
import threading
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Tuple


class EventWriter:
    def __init__(self, path: Path) -> None:
        self.path = path
        self._lock = threading.Lock()
        self._stream = path.open("a", encoding="utf-8", buffering=1)

    def write(self, event: str, **fields: Any) -> None:
        record: Dict[str, Any] = {
            "timestamp": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "event": event,
        }
        record.update(fields)
        with self._lock:
            self._stream.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")

    def close(self) -> None:
        with self._lock:
            self._stream.close()


def setup_logging(runtime_dir: str, level: str) -> Tuple[logging.Logger, EventWriter, Path]:
    runtime = Path(runtime_dir).expanduser().resolve()
    log_dir = runtime / "logs"
    log_dir.mkdir(parents=True, exist_ok=True)
    run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
    text_path = log_dir / "run_{}.log".format(run_id)
    event_path = log_dir / "events_{}.jsonl".format(run_id)

    logger = logging.getLogger("unitree_red_target")
    logger.handlers.clear()
    logger.setLevel(getattr(logging, level.upper(), logging.INFO))
    logger.propagate = False

    formatter = logging.Formatter(
        fmt="%(asctime)s.%(msecs)03d | %(levelname)-8s | %(threadName)-14s | %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
    )
    console = logging.StreamHandler(sys.stdout)
    console.setFormatter(formatter)
    logger.addHandler(console)

    file_handler = logging.handlers.RotatingFileHandler(
        text_path, maxBytes=10 * 1024 * 1024, backupCount=5, encoding="utf-8"
    )
    file_handler.setFormatter(formatter)
    logger.addHandler(file_handler)

    events = EventWriter(event_path)
    logger.info("日志已启动 | text=%s | events=%s", text_path, event_path)
    events.write("logging_started", text_log=str(text_path), event_log=str(event_path))
    return logger, events, runtime


def log_stage(logger: logging.Logger, events: EventWriter, index: int, total: int, name: str) -> None:
    logger.info("[%d/%d] %s", index, total, name)
    events.write("startup_stage", index=index, total=total, name=name)
