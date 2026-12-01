"""All tests use a fake Stage 9 controller. No Pico port is ever opened."""
import threading
import pytest
from stage9_status_worker import Stage9StatusWorker


class FakeController:
    def __init__(self):
        self.client = None
        self.calls = []

    def connect(self, port):
        self.calls.append(("connect", port, threading.get_ident()))
        self.client = object()
        return {"motion": {"active": False}, "software_counts_only": True}

    def status(self):
        self.calls.append(("status", threading.get_ident()))
        if self.client is None:
            raise RuntimeError("Connect to Pico first")
        return {"motion": {"active": False}, "software_counts_only": True}

    def disconnect(self):
        self.calls.append(("disconnect", threading.get_ident()))
        self.client = None

    def execute(self, *args, **kwargs):
        raise AssertionError("Motion execution MUST NOT be reachable")

    def confirm_reference(self, **kwargs):
        raise AssertionError("Reference confirmation MUST NOT be reachable")


def test_start_does_not_create_a_controller():
    created = []
    with Stage9StatusWorker(controller_factory=lambda: created.append(FakeController()) or created[-1]):
        assert created == []
    assert created == []


def test_requires_explicit_start():
    worker = Stage9StatusWorker(controller_factory=FakeController)
    with pytest.raises(RuntimeError, match="start"):
        worker.submit("status")
    worker.shutdown()


def test_status_before_connect_does_not_connect_implicitly():
    fake = FakeController()
    with Stage9StatusWorker(controller_factory=lambda: fake) as w:
        with pytest.raises(RuntimeError, match="Connect to Pico first"):
            w.submit("status").result(timeout=2)
    assert not any(call[0] == "connect" for call in fake.calls)


def test_explicit_connection_and_status():
    fake = FakeController()
    with Stage9StatusWorker(controller_factory=lambda: fake) as w:
        state = w.submit("connect", port="/dev/ttyACM0").result(timeout=2)
        assert state["motion"]["active"] is False
        got = w.submit("status").result(timeout=2)
        assert got["software_counts_only"] is True
    assert [c[0] for c in fake.calls] == ["connect", "status", "disconnect"]


def test_only_one_controller_and_one_serial_thread():
    factory_calls = []
    def factory():
        v = FakeController()
        factory_calls.append(v)
        return v
    main_thread = threading.get_ident()
    with Stage9StatusWorker(controller_factory=factory) as w:
        futures = [w.submit("connect", port="/dev/ttyACM0")]
        futures += [w.submit("status") for _ in range(4)]
        for f in futures:
            f.result(timeout=2)
    assert len(factory_calls) == 1
    thread_ids = {call[-1] for call in factory_calls[0].calls}
    assert len(thread_ids) == 1 and main_thread not in thread_ids


def test_all_motion_and_reference_actions_rejected():
    worker = Stage9StatusWorker(controller_factory=FakeController)
    worker.start()
    try:
        for name in ("execute", "move_xyz", "move_joints", "transfer", "gripper", "initialize", "confirm_reference", "stop", "reset_stop"):
            with pytest.raises(ValueError, match="Unsupported read-only action"):
                worker.submit(name)
    finally:
        worker.shutdown()


def test_bad_port_rejected_without_connection():
    fake = FakeController()
    with Stage9StatusWorker(controller_factory=lambda: fake) as w:
        for invalid in (None, "", "   ", 12):
            with pytest.raises(ValueError, match="port"):
                w.submit("connect", port=invalid)
        with pytest.raises(ValueError, match="port"):
            w.submit("connect", port="/dev/ttyACM0", extra=True)
    assert fake.calls == []


def test_repeated_connect_rejected():
    fake = FakeController()
    with Stage9StatusWorker(controller_factory=lambda: fake) as w:
        w.submit("connect", port="/dev/ttyACM0").result(timeout=2)
        with pytest.raises(RuntimeError, match="already connected"):
            w.submit("connect", port="/dev/ttyACM0").result(timeout=2)
    assert len([c for c in fake.calls if c[0] == "connect"]) == 1


def test_status_failure_does_not_kill_worker():
    fake = FakeController()
    with Stage9StatusWorker(controller_factory=lambda: fake) as w:
        with pytest.raises(RuntimeError):
            w.submit("status").result(timeout=2)
        w.submit("connect", port="/dev/ttyACM0").result(timeout=2)
        assert w.submit("status").result(timeout=2)["motion"]["active"] is False


def test_disconnected_and_shutdown_cleanup():
    fake = FakeController()
    with Stage9StatusWorker(controller_factory=lambda: fake) as w:
        w.submit("connect", port="/dev/ttyACM0").result(timeout=2)
        w.submit("disconnect").result(timeout=2)
        w.submit("connect", port="/dev/ttyACM0").result(timeout=2)
    assert [c[0] for c in fake.calls] == ["connect", "disconnect", "connect", "disconnect"]
    assert fake.client is None


def test_submissions_after_shutdown_rejected():
    worker = Stage9StatusWorker(controller_factory=FakeController).start()
    worker.shutdown()
    with pytest.raises(RuntimeError, match="shut down"):
        worker.submit("status")


def test_read_only_result_is_snapshot():
    class Mutable(FakeController):
        def __init__(self):
            super().__init__()
            self.current = {"motion": {"active": False}}
        def status(self):
            return self.current
    fake = Mutable()
    with Stage9StatusWorker(controller_factory=lambda: fake) as w:
        w.submit("connect", port="/dev/ttyACM0").result(timeout=2)
        a = w.submit("status").result(timeout=2)
        a["motion"]["active"] = True
        b = w.submit("status").result(timeout=2)
        assert b["motion"]["active"] is False
