import importlib.util
import sys
from pathlib import Path

from test_main_integration import ready_status

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))

spec = importlib.util.spec_from_file_location(
    "vora_stop_test", SRC / "main.py"
)
app = importlib.util.module_from_spec(spec)
spec.loader.exec_module(app)


def run_scenario(monkeypatch, phrases, stop_success=True):
    calls = []

    monkeypatch.setattr(app, "ENABLE_MOVEMENT", True)
    monkeypatch.setattr(app, "connect_pico", lambda port: True)
    monkeypatch.setattr(app, "disconnect_pico", lambda: None)
    monkeypatch.setattr(app, "load_model", lambda path: object())
    monkeypatch.setattr(
        app, "listen_live",
        lambda model, device: iter(phrases)
    )

    def fake_execute(command, angle=None, speed=None):
        calls.append(command)

        if command == "PING":
            return {"ok": True}
        if command == "STATUS":
            return ready_status()
        if command == "STOP":
            return {"ok": True} if stop_success else False

        return {"ok": True}

    monkeypatch.setattr(app, "execute_command", fake_execute)
    app.main()
    return calls


def test_voice_stop_sent_once(monkeypatch):
    calls = run_scenario(monkeypatch, ["stop"])
    assert calls.count("STOP") == 1


def test_failed_stop_reports_warning(monkeypatch, capsys):
    calls = run_scenario(
        monkeypatch, ["stop"], stop_success=False
    )
    output = capsys.readouterr().out

    assert calls.count("STOP") == 1
    assert "STOP was not acknowledged" in output
    assert "UNKNOWN" in output


def test_shutdown_sends_stop(monkeypatch):
    calls = run_scenario(monkeypatch, [])
    assert calls.count("STOP") == 1


def test_stop_after_movement(monkeypatch):
    calls = run_scenario(
        monkeypatch,
        ["shoulder up ten degrees", "stop"]
    )

    assert "SHOULDER_UP" in calls
    assert calls.count("STOP") == 1


def test_stop_after_communication_fault(monkeypatch):
    calls = []

    monkeypatch.setattr(app, "ENABLE_MOVEMENT", True)
    monkeypatch.setattr(app, "connect_pico", lambda port: True)
    monkeypatch.setattr(app, "disconnect_pico", lambda: None)
    monkeypatch.setattr(app, "load_model", lambda path: object())
    monkeypatch.setattr(
        app, "listen_live",
        lambda model, device: iter([
            "shoulder up ten degrees",
            "stop",
        ])
    )

    def fake_execute(command, angle=None, speed=None):
        calls.append(command)

        if command == "PING":
            return {"ok": True}
        if command == "STATUS":
            return ready_status()
        if command == "SHOULDER_UP":
            return False
        return {"ok": True}

    monkeypatch.setattr(app, "execute_command", fake_execute)
    app.main()

    assert "SHOULDER_UP" in calls
    assert calls.count("STOP") == 1
