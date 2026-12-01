"""Single-owner, read-only Stage 9 controller worker (Phase 2).

Only connect/status/disconnect are supported. This component NEVER requests
motion, gripper action, recovery, reference confirmation, or STOP. It does not
connect to any hardware until an explicit ``connect`` request is submitted.

Only run one process against the Pico port: this worker does not prevent a
separate GUI/process from opening the same serial port concurrently.

A read-only Pico status contains software-reported counts, not encoder proof of
physical pose. A software STOP is not an emergency power cutoff.
"""

from __future__ import annotations

import copy
from concurrent.futures import Future
from pathlib import Path
import queue
import sys
import threading
from typing import Callable


def _stage9_controller_factory():
    path = Path(__file__).resolve().parents[1] / "inverse_kine"
    if not (path / "vora_controller.py").is_file():
        raise FileNotFoundError(f"Stage 9 controller not found at {path}")
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))
    from vora_controller import RobotController
    return RobotController()


class Stage9StatusWorker:
    """Serialize read-only Stage 9 operations on one controller-owning thread.

    start() launches a worker thread but performs no serial I/O.
    submit('connect', port='...') initiates an explicit Pico connection.
    submit('status') returns the original Stage 9 status dictionary.
    submit('disconnect') closes the connection.
    Each submit returns a Future; resolve it outside the audio-capture thread.
    """

    _PERMITTED = frozenset({"connect", "status", "disconnect"})

    def __init__(self, *, controller_factory: Callable | None = None):
        self._factory = controller_factory or _stage9_controller_factory
        self._jobs = queue.Queue()
        self._lock = threading.Lock()
        self._started = False
        self._closed = False
        self._thread = threading.Thread(
            target=self._loop, name="VORA-Stage9-ReadOnly", daemon=True
        )

    def start(self):
        with self._lock:
            if self._closed:
                raise RuntimeError("Worker has been shut down")
            if not self._started:
                self._started = True
                self._thread.start()
        return self

    def submit(self, action, **kwargs) -> Future:
        if action not in self._PERMITTED:
            raise ValueError(f"Unsupported read-only action: {action!r}")
        if action == "connect":
            port = kwargs.get("port")
            if set(kwargs) != {"port"} or not isinstance(port, str) or not port.strip():
                raise ValueError("connect requires a nonempty port string")
        elif kwargs:
            raise ValueError(f"{action} takes no arguments")
        with self._lock:
            if not self._started:
                raise RuntimeError("Call start() before submit()")
            if self._closed:
                raise RuntimeError("Worker has been shut down")
            future = Future()
            self._jobs.put((action, kwargs, future))
        return future

    def _loop(self):
        ctrl = None
        try:
            while True:
                job = self._jobs.get()
                if job is None:
                    break
                action, kwargs, future = job
                try:
                    # Never instantiate the real controller for a disconnect-only job.
                    if ctrl is None and action != "disconnect":
                        ctrl = self._factory()
                    if action == "connect":
                        if getattr(ctrl, "client", None) is not None:
                            raise RuntimeError("Pico already connected in this worker")
                        result = ctrl.connect(kwargs["port"])
                    elif action == "status":
                        result = ctrl.status()
                    else:
                        result = ctrl.disconnect() if ctrl is not None else None
                    future.set_result(copy.deepcopy(result))
                except Exception as exc:
                    future.set_exception(exc)
        finally:
            if ctrl is not None and getattr(ctrl, "client", None) is not None:
                try:
                    ctrl.disconnect()
                except Exception:
                    # The shutdown path cannot safely invent a recovery sequence.
                    pass

    def shutdown(self, *, timeout=5.0):
        """Stop accepting work, drain queued requests, and close serial normally.

        A timeout raises if the worker did not stop. This does not force-close a
        blocked serial call, and must not be used as an emergency STOP.
        """
        if timeout is not None and timeout < 0:
            raise ValueError("timeout must be nonnegative or None")
        with self._lock:
            if self._closed:
                return
            self._closed = True
            if not self._started:
                return
            self._jobs.put(None)
        if threading.current_thread() is self._thread:
            raise RuntimeError("Cannot join the worker from its own thread")
        self._thread.join(timeout=timeout)
        if self._thread.is_alive():
            raise TimeoutError("Worker did not finish; do not open a second Pico connection")

    def __enter__(self):
        return self.start()

    def __exit__(self, exc_type, exc, tb):
        self.shutdown()
