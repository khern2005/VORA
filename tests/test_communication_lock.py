import importlib.util
import sys
from pathlib import Path

from test_main_integration import ready_status

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))

spec = importlib.util.spec_from_file_location(
    "vora_main_lock_test", SRC / "main.py"
)
app = importlib.util.module_from_spec(spec)
spec.loader.exec_module(app)


def test_failed_ack_blocks_next_movement(monkeypatch):
    calls = []

    monkeypatch.setattr(app, "ENABLE_MOVEMENT", True)
    monkeypatch.setattr(app, "connect_pico", lambda port: True)
    monkeypatch.setattr(app, "disconnect_pico", lambda: None)
    monkeypatch.setattr(app, "load_model", lambda path: object())
    monkeypatch.setattr(
        app,
        "listen_live",
        lambda model, device: iter([
            "shoulder up ten degrees",
            "elbow up five degrees",
            "stop",
        ]),
    )

    def fake_execute(command, angle=None, speed=None):
        calls.append(command)
        if command == "PING":
            return {"ok": True}
        if command == "STATUS":
            return ready_status()
        if command == "SHOULDER_UP":
            return False  # Lost acknowledgment
        return {"ok": True}

    monkeypatch.setattr(app, "execute_command", fake_execute)

    app.main()

    assert calls.count("SHOULDER_UP") == 1
    assert "ELBOW_UP" not in calls
    assert "STOP" in calls


def test_status_failure_blocks_movement(monkeypatch):
    calls = []

    monkeypatch.setattr(app, "ENABLE_MOVEMENT", True)
    monkeypatch.setattr(app, "connect_pico", lambda port: True)
    monkeypatch.setattr(app, "disconnect_pico", lambda: None)
    monkeypatch.setattr(app, "load_model", lambda path: object())
    monkeypatch.setattr(
        app,
        "listen_live",
        lambda model, device: iter([
            "shoulder up ten degrees",
            "stop",
        ]),
    )

    status_count = 0

    def fake_execute(command, angle=None, speed=None):
        nonlocal status_count
        calls.append(command)

        if command == "PING":
            return {"ok": True}

        if command == "STATUS":
            status_count += 1
            if status_count == 1:
                return ready_status()
            return False

        return {"ok": True}

    monkeypatch.setattr(app, "execute_command", fake_execute)

    app.main()

    assert "SHOULDER_UP" not in calls
    assert "STOP" in calls
