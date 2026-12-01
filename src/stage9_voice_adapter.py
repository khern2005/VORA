"""Review-only bridge from VORA voice-router output to Stage 9.

No serial connection, motor movement, automatic reference confirmation,
controller.execute(), or gripper commands are issued by this module.

Stage 9 planning requires an already connected, physically referenced controller.
A prepared plan is NOT collision-approved for physical execution: Stage 9 runs
its native mesh preflight in RobotController.execute().
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import Any, Mapping


_STAGE9_PATH = Path(__file__).resolve().parents[1] / "inverse_kine"


def load_current_library() -> dict:
    """Use Stage 9's validated shared station library, never duplicate XYZ."""
    if not (_STAGE9_PATH / "vora_position_library.py").is_file():
        raise FileNotFoundError(f"Stage 9 library module not found in {_STAGE9_PATH}")
    path = str(_STAGE9_PATH)
    if path not in sys.path:
        sys.path.insert(0, path)
    from vora_position_library import load_library
    return load_library()


def _locations(library: Mapping[str, Any]) -> Mapping[str, Any]:
    if not isinstance(library, Mapping) or not isinstance(library.get("locations"), Mapping):
        raise ValueError("Expected a validated Stage 9 station library with 'locations'")
    return library["locations"]


def _station(library: Mapping[str, Any], station_id: str) -> Mapping[str, Any]:
    if not isinstance(station_id, str) or not station_id:
        raise ValueError("Missing station ID")
    locations = _locations(library)
    if station_id not in locations:
        raise ValueError(f"Unknown saved station: {station_id}")
    return locations[station_id]


def translate_voice_command(routed: Mapping[str, Any], *, library=None) -> dict:
    """Classify speech into Stage 9 *intents*, never actuator commands.

    All actual physical actions require a later, separately authorized worker.
    Manual directions intentionally remain unresolved until confirmed against
    the physical coordinate/sign convention.
    """
    if not isinstance(routed, Mapping):
        raise ValueError("Voice route must be a mapping")
    instruction = routed.get("instruction")
    if not isinstance(instruction, Mapping):
        raise ValueError("Voice route missing parsed instruction")
    command = instruction.get("command")
    mode = routed.get("mode")

    if mode == "stop" and command == "STOP":
        return {"action": "stop", "execution": "not_connected"}

    if mode == "position_preview" and command == "GO_TO_POSITION":
        sid = instruction.get("station_id")
        current_library = load_current_library() if library is None else library
        location = _station(current_library, sid)
        return {
            "action": "move_to_station",
            "station_id": sid,
            "label": location["label"],
            "requires_live_reference": True,
            "execution": "not_authorized",
        }

    if mode == "manual" and isinstance(command, str):
        if command == "HOME":
            return {"action": "home_request", "execution": "not_implemented"}
        if command in {"OPEN_GRIPPER", "CLOSE_GRIPPER"}:
            return {"action": "gripper_request", "operation": "open" if command == "OPEN_GRIPPER" else "close", "execution": "not_authorized"}
        if command == "WRIST_SERVO_HOME":
            return {"action": "wrist_servo_request", "physical_angle_deg": 90.0, "execution": "not_authorized"}
        if command == "WRIST_SERVO_ANGLE":
            angle = instruction.get("angle")
            if isinstance(angle, bool) or not isinstance(angle, (int, float)) or not math.isfinite(angle) or not 0 <= angle <= 180:
                return {"action": "reject", "reason": "Invalid wrist angle"}
            return {"action": "wrist_servo_request", "physical_angle_deg": float(angle), "execution": "not_authorized"}
        manual = {
            "BASE_LEFT", "BASE_RIGHT", "SHOULDER_UP", "SHOULDER_DOWN",
            "ELBOW_UP", "ELBOW_DOWN", "WRIST_UP", "WRIST_DOWN",
            "WRIST_LEFT", "WRIST_RIGHT", "MOVE_LEFT", "MOVE_RIGHT",
            "MOVE_UP", "MOVE_DOWN",
        }
        if command in manual:
            angle = instruction.get("angle")
            speed = instruction.get("speed")
            if (isinstance(angle, bool) or not isinstance(angle, (int, float)) or not math.isfinite(angle) or
                    isinstance(speed, bool) or not isinstance(speed, (int, float)) or not math.isfinite(speed) or
                    not 1 <= angle <= 180 or not 1 <= speed <= 100):
                return {"action": "reject", "reason": "Invalid manual angle/speed"}
            return {
                "action": "manual_relative_request",
                "voice_command": command,
                "angle_deg": float(angle),
                "voice_speed_percent": float(speed),
                "execution": "requires_direction_and_speed_mapping",
            }

    return {"action": "reject", "reason": "Unknown or unsupported voice command"}


def prepare_stage9_plan(controller, request: Mapping[str, Any], *, library=None):
    """Generate a Stage 9 plan from an operator-verified *live* state.

    Planning only: NEVER calls execute(), sends serial motion, or authorizes it.
    Stage 9 itself still checks live reference in its plan methods.
    """
    if controller is None or getattr(controller, "client", None) is None or not getattr(controller, "verified", False):
        raise RuntimeError("A connected, physically referenced Stage 9 controller is required")
    if not isinstance(request, Mapping):
        raise ValueError("Request must be a mapping")
    action = request.get("action")
    if action == "move_to_station":
        current_library = load_current_library() if library is None else library
        location = _station(current_library, request.get("station_id"))
        return controller.plan_xyz(location["tcp_xyz_mm"])
    if action == "transfer":
        current_library = load_current_library() if library is None else library
        pickup = request.get("pickup_id")
        dest = request.get("destination_id")
        _station(current_library, pickup)
        _station(current_library, dest)
        if pickup == dest:
            raise ValueError("Pickup and destination cannot be the same station")
        return controller.plan_transfer(current_library, pickup, dest)
    raise ValueError(f"Planning not supported for action {action!r}")
