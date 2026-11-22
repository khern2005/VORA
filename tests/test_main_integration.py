import importlib.util
from pathlib import Path
import sys

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))

spec = importlib.util.spec_from_file_location("vora_main", SRC / "main.py")
app = importlib.util.module_from_spec(spec)
spec.loader.exec_module(app)


def ready_status():
    return {
        "ok": True,
        "data": {
            "hardware_motion_enabled": True,
            "motion": {"active": False, "fault": None},
            "joints": {
                name: {
                    "homed": True,
                    "enabled": True,
                    "stopped": False,
                    "moving": False,
                    "limits": [-90, 90],
                    "outside_limits": False,
                }
                for name in ("base", "shoulder", "elbow", "wrist")
            },
        },
    }


def run_app(monkeypatch, phrases, status=None):
    calls = []

    monkeypatch.setattr(app, "ENABLE_MOVEMENT", True)
    monkeypatch.setattr(app, "connect_pico", lambda port: True)
    monkeypatch.setattr(app, "disconnect_pico", lambda: None)
    monkeypatch.setattr(app, "load_model", lambda path: object())
    monkeypatch.setattr(
        app, "listen_live", lambda model, device: iter(phrases)
    )

    def fake_execute(command, angle=None, speed=None):
        calls.append((command, angle, speed))
        if command == "STATUS":
            return ready_status() if status is None else status
        return {"ok": True, "message": "Simulated ACK"}

    monkeypatch.setattr(app, "execute_command", fake_execute)
    app.main()
    return calls


def test_voice_movement(monkeypatch):
    calls = run_app(monkeypatch, [
        "shoulder up ten degrees",
        "stop",
    ])
    assert any(c[0] == "SHOULDER_UP" for c in calls)


def test_negated_command_ignored(monkeypatch):
    calls = run_app(monkeypatch, [
        "don't move shoulder up",
        "stop",
    ])
    assert not any(c[0] == "SHOULDER_UP" for c in calls)


def test_unhomed_arm_blocks_movement(monkeypatch):
    status = ready_status()
    status["data"]["joints"]["shoulder"]["homed"] = False
    calls = run_app(monkeypatch, ["shoulder up ten degrees"], status)
    assert not any(c[0] == "SHOULDER_UP" for c in calls)


def test_active_motion_blocks_movement(monkeypatch):
    status = ready_status()
    status["data"]["motion"]["active"] = True
    calls = run_app(monkeypatch, ["shoulder up ten degrees"], status)
    assert not any(c[0] == "SHOULDER_UP" for c in calls)


def test_fault_blocks_movement(monkeypatch):
    status = ready_status()
    status["data"]["motion"]["fault"] = "Watchdog"
    calls = run_app(monkeypatch, ["shoulder up ten degrees"], status)
    assert not any(c[0] == "SHOULDER_UP" for c in calls)


def test_stop_always_sent(monkeypatch):
    calls = run_app(monkeypatch, ["stop"])
    assert any(c[0] == "STOP" for c in calls)
