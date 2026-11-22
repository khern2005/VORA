import sys
import json
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import robot_controller as rc


class FakeSerial:
    is_open = True

    def __init__(self, mode):
        self.mode = mode
        self.sent = []
        self.responses = []

    def write(self, data):
        if self.mode == "write_failure":
            raise OSError("USB disconnected")
        request = json.loads(data.decode())
        self.sent.append(request)
        if self.mode == "success":
            self.responses.append(
                ("VORA:" + json.dumps({
                    "id": request["id"],
                    "session": request["session"],
                    "ok": True,
                    "message": "OK"
                }) + "\n").encode()
            )

    def flush(self):
        pass

    def readline(self):
        if self.mode == "read_failure":
            raise OSError("USB disconnected")
        return self.responses.pop(0) if self.responses else b""


def test_success(monkeypatch):
    fake = FakeSerial("success")
    monkeypatch.setattr(rc, "pico_serial", fake)
    assert rc.send_message("PING", timeout=0.01)["ok"] is True


def test_write_disconnect(monkeypatch):
    fake = FakeSerial("write_failure")
    monkeypatch.setattr(rc, "pico_serial", fake)
    assert rc.send_message("RELATIVE BASE 5", timeout=0.01) is False


def test_read_disconnect(monkeypatch):
    fake = FakeSerial("read_failure")
    monkeypatch.setattr(rc, "pico_serial", fake)
    assert rc.send_message("RELATIVE BASE 5", timeout=0.01) is False


def test_missing_ack_not_retried(monkeypatch):
    fake = FakeSerial("timeout")
    monkeypatch.setattr(rc, "pico_serial", fake)
    assert rc.send_message("RELATIVE BASE 5", timeout=0.01) is False
    assert len(fake.sent) == 1
