"""Offline *hypothetical* VORA Stage 9 station path preview.

This module deliberately never creates RobotController, opens Pico serial,
confirms the physical reference, calls execute(), or sends actuator commands.

Uses the real vora_stage6.make_plan mathematical planner, which is also used
by Stage 9's RobotController.plan_xyz. It checks IK, software working limits,
and TCP keep-out along a nominal joint-linear path. It does NOT run native
mesh collision preflight, validate the real starting pose, or certify safety.
"""
from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import Mapping

from stage9_voice_adapter import load_current_library, translate_voice_command


def _stage9_methods():
    stage9 = Path(__file__).resolve().parents[1] / "inverse_kine"
    if not (stage9 / "vora_stage6.py").is_file():
        raise FileNotFoundError(f"Stage 9 planner not found: {stage9 / 'vora_stage6.py'}")
    if str(stage9) not in sys.path:
        sys.path.insert(0, str(stage9))
    from vora_stage6 import make_plan, check_limits
    return make_plan, check_limits


def preview_station_intent(intent: Mapping, *, assumed_start_degrees,
                           rpm=0.1, library=None):
    """Return review data ONLY. The start is user-supplied and hypothetical.

    Do not pass this result to RobotController.execute(). Live Stage 9
    planning must re-read its referenced pose and generate a fresh Preview.
    """
    if not isinstance(intent, Mapping) or intent.get("action") != "move_to_station":
        raise ValueError("Offline path preview supports saved-position intents only")
    if assumed_start_degrees is None:
        raise ValueError("An explicitly supplied hypothetical start pose is required")
    if isinstance(rpm, bool) or not isinstance(rpm, (int, float)) or not math.isfinite(rpm) or rpm <= 0:
        raise ValueError("Preview RPM must be finite and positive")

    library = load_current_library() if library is None else library
    locations = library.get("locations") if isinstance(library, Mapping) else None
    station_id = intent.get("station_id")
    if not isinstance(station_id, str) or not isinstance(locations, Mapping) or station_id not in locations:
        raise ValueError(f"Unknown saved station: {station_id!r}")
    record = locations[station_id]
    target = record["tcp_xyz_mm"]

    make_plan, check_limits = _stage9_methods()
    start = check_limits(assumed_start_degrees, "hypothetical start")
    plan = make_plan(target, start, max_rpm=float(rpm))
    return {
        "action": "offline_station_path_preview",
        "station_id": station_id,
        "label": record["label"],
        "source_planner": "vora_stage6.make_plan",
        "assumed_start_joint_degrees": list(start),
        "target_xyz_mm": list(plan["target_xyz_mm"]),
        "goal_joint_degrees": list(plan["goal_joints_deg"]),
        "ik_error_mm": float(plan["ik_error_mm"]),
        "nominal_waypoint_count": len(plan["waypoints"]),
        "nominal_tcp_keepout_checked": True,
        "native_mesh_preflight_performed": False,
        "physical_reference_verified": False,
        "execution_authorized": False,
        "note": "HYPOTHETICAL START ONLY. No Pico connection or movement. Stage 9 mesh preflight occurs later during live execute(); this preview is NOT an execution-approved plan.",
    }


def preview_spoken_station(text: str, *, assumed_start_degrees, rpm=0.1,
                           library=None):
    """Text -> existing voice router -> Stage 9 intent -> Stage 6 math preview.

    Intentionally rejects manual, STOP, HOME, gripper, and unknown phrases:
    no hardware is connected to act on those commands in offline preview.
    """
    from voice_router import route_voice_command
    routed = route_voice_command(text)
    lib = load_current_library() if library is None else library
    intent = translate_voice_command(routed, library=lib)
    return preview_station_intent(intent, assumed_start_degrees=assumed_start_degrees,
                                  rpm=rpm, library=lib)
