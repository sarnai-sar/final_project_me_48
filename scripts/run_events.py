"""Single append-only JSONL event stream shared by the simulation nodes."""
import atexit
import datetime
import json
import math
import os
from pathlib import Path
import re
import sys
import time


def clean(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {str(k): clean(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [clean(v) for v in value]
    return value


class RunEvents:
    def __init__(self, node, start_run=False, directory=None):
        self.node = node
        self.closed = False
        self.fd = None
        self.path = None
        self.error = None
        try:
            root = Path(directory or os.environ.get("ME48B_EVENT_DIR", "run_logs")).expanduser().resolve()
            root.mkdir(parents=True, exist_ok=True)
            pointer = root / ".active_run"
            override = os.environ.get("ME48B_RUN_ID")
            if override and not re.fullmatch(r"[A-Za-z0-9_-]+", override):
                raise ValueError("Invalid ME48B_RUN_ID")
            if override:
                name = "run_" + override + ".jsonl"
            elif start_run or not pointer.exists():
                name = datetime.datetime.now().strftime("run_%Y%m%d_%H%M%S_%f") + f"_{os.getpid()}.jsonl"
            else:
                name = pointer.read_text().strip()
                if not re.fullmatch(r"run_[A-Za-z0-9_-]+\.jsonl", name):
                    raise ValueError("Invalid active run filename")
            self.path = root / name
            self.fd = os.open(self.path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
            if override or start_run or not pointer.exists():
                tmp = root / f".active_run.{os.getpid()}.tmp"
                tmp.write_text(name+"\n")
                os.replace(tmp, pointer)
            atexit.register(self.close)
            self.emit("node_start", pid=os.getpid())
        except (OSError, ValueError) as err:
            self.error = str(err)
            print(f"Event logging initialization failed: {err}", file=sys.stderr)

    def emit(self, event, **data):
        if self.fd is None or self.closed:
            return
        record = {
            "timestamp": time.time(),
            "monotonic": time.monotonic(),
            "node": self.node,
            "event": event,
            **data,
        }
        try:
            payload = (json.dumps(clean(record), separators=(",", ":"), allow_nan=False) + "\n").encode()
            # One O_APPEND write per record avoids interleaving between local processes.
            os.write(self.fd, payload)
        except (OSError, ValueError, TypeError) as err:
            if self.error is None:
                print(f"Event logging failed: {err}", file=sys.stderr)
            self.error = str(err)

    def close(self):
        if self.closed:
            return
        self.emit("node_stop")
        self.closed = True
        if self.fd is not None:
            try:
                os.fsync(self.fd)
            except OSError as err:
                print(f"Event log sync failed: {err}", file=sys.stderr)
            finally:
                os.close(self.fd)
                self.fd = None
