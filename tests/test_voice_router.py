from voice_router import route_voice_command

def test_manual_shoulder():
    result = route_voice_command("shoulder up five degrees")
    assert result["mode"] == "manual"
    assert result["instruction"]["command"] == "SHOULDER_UP"

def test_manual_gripper():
    result = route_voice_command("open gripper")
    assert result["mode"] == "manual"

def test_position_one():
    result = route_voice_command("go to position one")
    assert result["mode"] == "position_preview"
    assert result["instruction"]["station_id"] == "position1"

def test_position_two():
    result = route_voice_command("go to position two")
    assert result["mode"] == "position_preview"
    assert result["instruction"]["station_id"] == "position2"

def test_stop():
    assert route_voice_command("stop")["mode"] == "stop"

def test_negated_position():
    assert route_voice_command("don't go to position one")["mode"] == "unknown"

def test_unknown():
    assert route_voice_command("banana")["mode"] == "unknown"

def test_vosk_we_go_to_position_one():
    result = route_voice_command("we go to position one")
    assert result["mode"] == "position_preview"
    assert result["instruction"]["station_id"] == "position1"

def test_vosk_position_to():
    result = route_voice_command("go to position to")
    assert result["mode"] == "position_preview"
    assert result["instruction"]["station_id"] == "position2"

def test_negated_vosk_phrase():
    result = route_voice_command("don't we go to position one")
    assert result["mode"] == "unknown"
