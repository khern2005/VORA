"""Offline integration tests. No Raspberry Pi or Pico hardware required."""
from stage9_voice_adapter import translate_voice_command, prepare_stage9_plan
import pytest

LIB = {"locations": {
    "position1": {"label": "cup", "tcp_xyz_mm": [-748.674, 28.0, 177.014]},
    "position2": {"label": "tray", "tcp_xyz_mm": [-484.517, -354.789, 141.115]},
}}


def route(command, mode, **fields):
    return {"mode": mode, "instruction": {"command": command, **fields}}


class FakeController:
    client = object()
    verified = True

    def __init__(self):
        self.calls = []

    def plan_xyz(self, xyz):
        self.calls.append(("plan_xyz", list(xyz)))
        return "MOCK XYZ PLAN"

    def plan_transfer(self, lib, pickup, destination):
        self.calls.append(("plan_transfer", pickup, destination))
        return "MOCK TRANSFER PLAN"

    def execute(self, *args, **kwargs):
        raise AssertionError("Voice adapter must never execute motor commands")


def test_station_id_not_copied_coordinate():
    request = translate_voice_command(route("GO_TO_POSITION", "position_preview", station_id="position1"), library=LIB)
    assert request["action"] == "move_to_station"
    assert request["station_id"] == "position1"
    assert "xyz_mm" not in request


def test_second_station():
    request = translate_voice_command(route("GO_TO_POSITION", "position_preview", station_id="position2"), library=LIB)
    assert request["label"] == "tray"


def test_missing_station_rejected():
    with pytest.raises(ValueError, match="Unknown saved station"):
        translate_voice_command(route("GO_TO_POSITION", "position_preview", station_id="nonexistent"), library=LIB)


def test_stop_is_not_an_execution_request():
    assert translate_voice_command(route("STOP", "stop"))["action"] == "stop"


def test_manual_command_preserved_not_moved():
    request = translate_voice_command(route("SHOULDER_UP", "manual", angle=5, speed=30))
    assert request["action"] == "manual_relative_request"
    assert request["execution"] == "requires_direction_and_speed_mapping"


def test_invalid_manual_angle_rejected():
    request = translate_voice_command(route("SHOULDER_UP", "manual", angle=500, speed=30))
    assert request["action"] == "reject"


def test_unknown_rejected():
    assert translate_voice_command(route("UNKNOWN", "unknown"))["action"] == "reject"


def test_gripper_does_not_guess_pulse():
    request = translate_voice_command(route("CLOSE_GRIPPER", "manual"))
    assert request["action"] == "gripper_request"
    assert "pulse" not in request


def test_home_not_automated():
    assert translate_voice_command(route("HOME", "manual"))["execution"] == "not_implemented"


def test_live_reference_required():
    ctrl = FakeController()
    ctrl.verified = False
    with pytest.raises(RuntimeError, match="physically referenced"):
        prepare_stage9_plan(ctrl, {"action": "move_to_station", "station_id": "position1"}, library=LIB)
    assert ctrl.calls == []


def test_offline_unconnected_rejected():
    ctrl = FakeController()
    ctrl.client = None
    with pytest.raises(RuntimeError, match="connected"):
        prepare_stage9_plan(ctrl, {"action": "move_to_station", "station_id": "position1"}, library=LIB)


def test_plan_xyz_calls_existing_stage9_method_only():
    ctrl = FakeController()
    result = prepare_stage9_plan(ctrl, {"action": "move_to_station", "station_id": "position1"}, library=LIB)
    assert result == "MOCK XYZ PLAN"
    assert ctrl.calls == [("plan_xyz", [-748.674, 28.0, 177.014])]


def test_transfer_plans_with_library_ids():
    ctrl = FakeController()
    result = prepare_stage9_plan(ctrl, {"action": "transfer", "pickup_id": "position1", "destination_id": "position2"}, library=LIB)
    assert result == "MOCK TRANSFER PLAN"
    assert ctrl.calls == [("plan_transfer", "position1", "position2")]


def test_transfer_same_station_rejected():
    ctrl = FakeController()
    with pytest.raises(ValueError, match="same station"):
        prepare_stage9_plan(ctrl, {"action": "transfer", "pickup_id": "position1", "destination_id": "position1"}, library=LIB)
    assert ctrl.calls == []


def test_stop_cannot_be_prepared_as_motion():
    ctrl = FakeController()
    with pytest.raises(ValueError, match="not supported"):
        prepare_stage9_plan(ctrl, {"action": "stop"}, library=LIB)
    assert ctrl.calls == []
