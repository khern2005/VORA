import sys
import json
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import robot_controller as rc


class FakePico:
    is_open = True

    def __init__(self, mode="success"):
        self.mode = mode
        self.responses = []
        self.sent = []

    def write(self, data):
        request = json.loads(data.decode())
        self.sent.append(request)
        response = {
            "id": request["id"],
            "session": request["session"],
            "ok": self.mode != "rejected",
            "message": "Simulated Pico response",
        }
        if self.mode == "unmatched":
            response["id"] = "wrong-id"
        if self.mode != "timeout":
            self.responses.append(
                ("VORA:" + json.dumps(response) + "\n").encode()
            )

    def flush(self):
        pass

    def readline(self):
        if self.responses:
            return self.responses.pop(0)
        return b""


def test_successful_ack(monkeypatch):
    pico = FakePico()
    monkeypatch.setattr(rc, "pico_serial", pico)
    result = rc.send_message("PING", timeout=0.01)
    assert result["ok"] is True
    assert pico.sent[0]["cmd"] == "PING"


def test_pico_rejection(monkeypatch):
    monkeypatch.setattr(rc, "pico_serial", FakePico("rejected"))
    assert rc.send_message("RELATIVE BASE 5", timeout=0.01) is False


def test_unmatched_ack(monkeypatch):
    monkeypatch.setattr(rc, "pico_serial", FakePico("unmatched"))
    assert rc.send_message("PING", timeout=0.01) is False


def test_missing_ack(monkeypatch):
    pico = FakePico("timeout")
    monkeypatch.setattr(rc, "pico_serial", pico)
    assert rc.send_message("RELATIVE BASE 5", timeout=0.01) is False
    assert len(pico.sent) == 1  # No automatic resend


def test_command_translation():
    assert rc.format_command("SHOULDER_UP", angle=10) == \
        "RELATIVE SHOULDER 10"
    assert rc.format_command("WRIST_SERVO_ANGLE", angle=90) == \
        "WRIST_SERVO ANGLE 90"
    assert rc.format_command("BASE_LEFT", angle=30) is None
    assert rc.format_command("HOME") is None
    assert rc.format_command("STOP") == "STOP"
