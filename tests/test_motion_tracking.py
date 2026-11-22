import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from pico_safety import check_motion_complete


def status(moving=False, active=False, fault=None):
    return {
        "ok": True,
        "data": {
            "motion": {"active": active, "fault": fault},
            "joints": {
                name: {"moving": moving if name == "base" else False}
                for name in ("base", "shoulder", "elbow", "wrist")
            },
        },
    }


def test_complete():
    assert check_motion_complete(status())[0] is True


def test_joint_moving():
    assert check_motion_complete(status(moving=True))[0] is False


def test_routine_active():
    assert check_motion_complete(status(active=True))[0] is False


def test_fault():
    assert check_motion_complete(status(fault="Watchdog"))[0] is False


def test_missing_status():
    assert check_motion_complete({"ok": True})[0] is False
