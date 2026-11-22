import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from pico_safety import check_readiness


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


def test_ready():
    assert check_readiness(ready_status())[0] is True


def test_not_homed():
    status = ready_status()
    status["data"]["joints"]["shoulder"]["homed"] = False
    assert check_readiness(status)[0] is False


def test_moving():
    status = ready_status()
    status["data"]["joints"]["base"]["moving"] = True
    assert check_readiness(status)[0] is False


def test_fault():
    status = ready_status()
    status["data"]["motion"]["fault"] = "Watchdog timeout"
    assert check_readiness(status)[0] is False


def test_stop_active():
    status = ready_status()
    status["data"]["joints"]["elbow"]["stopped"] = True
    assert check_readiness(status)[0] is False


def test_missing_data():
    assert check_readiness({"ok": True})[0] is False


def test_hardware_disabled():
    status = ready_status()
    status["data"]["hardware_motion_enabled"] = False
    assert check_readiness(status)[0] is False
