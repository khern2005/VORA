"""Classify parsed voice commands without accessing hardware."""

from command_parser import parse_command

POSITION_COMMAND = "GO_TO_POSITION"

def route_voice_command(text):
    instruction = parse_command(text)
    command = instruction["command"]

    if command == "UNKNOWN":
        return {"mode": "unknown", "instruction": instruction}

    if command == "STOP":
        return {"mode": "stop", "instruction": instruction}

    if command == POSITION_COMMAND:
        return {"mode": "position_preview", "instruction": instruction}

    return {"mode": "manual", "instruction": instruction}
