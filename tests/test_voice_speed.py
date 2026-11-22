import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robot_controller import format_command, speed_to_rpm


def test_speed_50():
    assert speed_to_rpm(50) == 1.125


def test_speed_100():
    assert speed_to_rpm(100) == 2.0


def test_speed_25():
    assert speed_to_rpm(25) == 0.6875


def test_speed_command():
    assert format_command(
        "SHOULDER_UP", angle=10, speed=50
    ) == "RELATIVE SHOULDER 10 1.1250"


def test_no_speed_uses_firmware_default():
    assert format_command(
        "SHOULDER_UP", angle=10
    ) == "RELATIVE SHOULDER 10"


def test_invalid_speed():
    assert format_command(
        "SHOULDER_UP", angle=10, speed=150
    ) is None
