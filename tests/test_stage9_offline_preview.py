"""Offline-only tests. No serial import, Pico, or controller connection."""

import pytest
import stage9_offline_preview as offline

LIB = {"locations": {
    "position1": {"label": "cup", "tcp_xyz_mm": [-748.674, 28.0, 177.014]},
    "position2": {"label": "tray", "tcp_xyz_mm": [-484.517, -354.789, 141.115]},
}}


@pytest.fixture
def fake_math(monkeypatch):
    calls = []

    def check_limits(values, label):
        calls.append(("check_limits", label))
        if len(values) != 5:
            raise ValueError("five joint angles required")
        values = tuple(float(v) for v in values)
        if any(abs(v) > 1000 for v in values):
            raise ValueError("outside joint working limits")
        return values

    def make_plan(xyz, start, max_rpm=0.1):
        calls.append(("make_plan", list(xyz), start, max_rpm))
        return {"target_xyz_mm": list(xyz), "goal_joints_deg": [1., 2., 3., 4., 0.],
                "ik_error_mm": 0.001, "waypoints": [{}, {}, {}]}

    monkeypatch.setattr(offline, "_stage9_methods", lambda: (make_plan, check_limits))
    return calls


def request(sid="position1"):
    return {"action": "move_to_station", "station_id": sid}


def test_station_one_uses_actual_stage9_planning_function(fake_math):
    result = offline.preview_station_intent(request(), assumed_start_degrees=[0]*5, library=LIB)
    assert result["station_id"] == "position1"
    assert result["source_planner"] == "vora_stage6.make_plan"
    assert fake_math[-1] == ("make_plan", [-748.674, 28., 177.014], (0.,)*5, 0.1)


def test_station_two_uses_updated_library(fake_math):
    result = offline.preview_station_intent(request("position2"), assumed_start_degrees=[0]*5, library=LIB)
    assert result["label"] == "tray"
    assert result["target_xyz_mm"] == [-484.517, -354.789, 141.115]


def test_no_physical_authorization_claimed(fake_math):
    result = offline.preview_station_intent(request(), assumed_start_degrees=[0]*5, library=LIB)
    assert result["execution_authorized"] is False
    assert result["physical_reference_verified"] is False
    assert result["native_mesh_preflight_performed"] is False
    assert result["nominal_tcp_keepout_checked"] is True
    assert "HYPOTHETICAL" in result["note"]


def test_start_pose_explicitly_required(fake_math):
    with pytest.raises(ValueError, match="explicitly supplied"):
        offline.preview_station_intent(request(), assumed_start_degrees=None, library=LIB)
    assert fake_math == []


@pytest.mark.parametrize("bad", ["nan", "inf", 0, -1, True])
def test_rpm_rejected(fake_math, bad):
    with pytest.raises(ValueError, match="RPM"):
        offline.preview_station_intent(request(), assumed_start_degrees=[0]*5, rpm=float(bad) if isinstance(bad,str) else bad, library=LIB)
    assert fake_math == []


def test_unknown_station_rejected_before_math(fake_math):
    with pytest.raises(ValueError, match="Unknown saved station"):
        offline.preview_station_intent(request("missing"), assumed_start_degrees=[0]*5, library=LIB)
    assert fake_math == []


def test_transfer_cannot_be_previewed_as_a_simple_station(fake_math):
    with pytest.raises(ValueError, match="saved-position intents only"):
        offline.preview_station_intent({"action": "transfer", "pickup_id": "position1", "destination_id": "position2"},
                                       assumed_start_degrees=[0]*5, library=LIB)
    assert fake_math == []


def test_manual_cannot_be_previewed_as_motion(fake_math):
    with pytest.raises(ValueError, match="saved-position intents only"):
        offline.preview_station_intent({"action": "manual_relative_request"}, assumed_start_degrees=[0]*5, library=LIB)


def test_stop_cannot_be_previewed_as_motion(fake_math):
    with pytest.raises(ValueError, match="saved-position intents only"):
        offline.preview_station_intent({"action": "stop"}, assumed_start_degrees=[0]*5, library=LIB)


def test_joint_start_validation_is_delegated_to_stage9(fake_math):
    with pytest.raises(ValueError, match="five joint angles"):
        offline.preview_station_intent(request(), assumed_start_degrees=[0,0], library=LIB)
    assert not any(c[0] == "make_plan" for c in fake_math)


def test_planner_rejection_propagates(monkeypatch, fake_math):
    def reject(xyz, start, max_rpm):
        raise ValueError("TCP keep-out restriction")
    _, check_limits = offline._stage9_methods()
    monkeypatch.setattr(offline, "_stage9_methods", lambda: (reject, check_limits))
    with pytest.raises(ValueError, match="keep-out"):
        offline.preview_station_intent(request(), assumed_start_degrees=[0]*5, library=LIB)


def test_voice_text_routes_to_station_intent(fake_math):
    result = offline.preview_spoken_station("go to position one", assumed_start_degrees=[0]*5, library=LIB)
    assert result["station_id"] == "position1"
    assert any(c[0] == "make_plan" for c in fake_math)


@pytest.mark.parametrize("phrase", ["stop", "open gripper", "banana", "don't go to position one"])
def test_non_station_voice_phrase_rejected(fake_math, phrase):
    with pytest.raises(ValueError, match="saved-position intents only"):
        offline.preview_spoken_station(phrase, assumed_start_degrees=[0]*5, library=LIB)
    assert not any(c[0] == "make_plan" for c in fake_math)
