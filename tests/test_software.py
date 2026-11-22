import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from command_parser import parse_command
from robot_controller import format_command
import pytest

@pytest.mark.parametrize("phrase,expected", [
    ("shoulder up fifteen degrees", "RELATIVE SHOULDER 15 0.7750"),
    ("lift the shoulder ten degrees", "RELATIVE SHOULDER 10 0.7750"),
    ("lower the elbow five degrees", "RELATIVE ELBOW -5 0.7750"),
    ("turn the base left", "RELATIVE BASE -5 0.7750"),
    ("rotate the gripper to ninety degrees", "WRIST_SERVO ANGLE 90"),
    ("open the gripper", "OPEN GRIPPER"),
    ("stop moving", "STOP"),
    ("don't move shoulder up", None),
    ("shoulder up thirty degrees", None),
    ("go home", None),
])
def test_voice_to_pico(phrase, expected):
    intent = parse_command(phrase)
    assert format_command(intent["command"], intent["angle"], intent["speed"]) == expected

def test_speed_is_not_rpm():
    intent = parse_command("shoulder up ten degrees at fifty percent speed")
    assert intent["speed"] == 50
    assert format_command(intent["command"], intent["angle"], intent["speed"]) == "RELATIVE SHOULDER 10 1.1250"
