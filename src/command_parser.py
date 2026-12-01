"""Offline text-to-intent parser; no microphone or hardware dependency."""
import re

DEFAULT_ANGLE = 5
DEFAULT_SPEED = 30  # Retained for existing UI; not translated into RPM.
ONES = {"zero": 0, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5,
        "six": 6, "seven": 7, "eight": 8, "nine": 9, "ten": 10,
        "eleven": 11, "twelve": 12, "thirteen": 13, "fourteen": 14,
        "fifteen": 15, "sixteen": 16, "seventeen": 17, "eighteen": 18,
        "nineteen": 19}
TENS = {"twenty": 20, "thirty": 30, "forty": 40, "fifty": 50,
        "sixty": 60, "seventy": 70, "eighty": 80, "ninety": 90}


def unknown():
    return {"command": "UNKNOWN", "angle": None, "speed": None}


def spoken_number(text):
    if text.isdigit():
        return int(text)
    words = text.split()
    total = 0
    for word in words:
        if word == "and":
            continue
        if word in ONES:
            total += ONES[word]
        elif word in TENS:
            total += TENS[word]
        elif word == "hundred":
            total = max(total, 1) * 100
        else:
            return None
    return total


def parse_command(text):
    text = re.sub(r"\s+", " ", text.lower().strip().replace("-", " "))
    if re.search(r"\b(?:don't|dont|do not|never|no|without)\b", text):
        return unknown()
    if re.fullmatch(r"(?:stop|stop now|stop moving|emergency stop|halt)", text):
        return {"command": "STOP", "angle": None, "speed": None}
    simple = {
        "open gripper": "OPEN_GRIPPER", "open the gripper": "OPEN_GRIPPER",
        "close gripper": "CLOSE_GRIPPER", "close the gripper": "CLOSE_GRIPPER",
        "center wrist servo": "WRIST_SERVO_HOME", "home wrist servo": "WRIST_SERVO_HOME",
    }
    if text in simple:
        return {"command": simple[text], "angle": None, "speed": None}
    if re.fullmatch(r"(?:go home|home)", text):
        return {"command": "HOME", "angle": None, "speed": None}

    # Saved station requests — offline planning only.
    stations = {
        "cup": "position1",
        "tray": "position2",
        "position one": "position1",
        "position two": "position2",
        "position to": "position2",
        "position 1": "position1",
        "position 2": "position2",
    }
    station_match = re.fullmatch(
        r"(?:we go to|go to|move to|navigate to) (?:the )?(.+)", text
    )
    if station_match:
        station = stations.get(station_match.group(1))
        if station:
            return {
                "command": "GO_TO_POSITION",
                "angle": None,
                "speed": None,
                "station_id": station,
            }
        return unknown()

    number = r"(?:[0-9]+|(?:zero|one|two|three|four|five|six|seven|eight|nine|ten|eleven|twelve|thirteen|fourteen|fifteen|sixteen|seventeen|eighteen|nineteen|twenty|thirty|forty|fifty|sixty|seventy|eighty|ninety|hundred|and)(?: (?:zero|one|two|three|four|five|six|seven|eight|nine|ten|eleven|twelve|thirteen|fourteen|fifteen|sixteen|seventeen|eighteen|nineteen|twenty|thirty|forty|fifty|sixty|seventy|eighty|ninety|hundred|and))*)"
    rotation = re.fullmatch(r"(?:rotate|turn) (?:the )?(?:gripper|wrist servo)(?: to(?: angle)?)? (.+?) degrees?", text)
    if rotation:
        angle = spoken_number(rotation.group(1))
        return {"command": "WRIST_SERVO_ANGLE", "angle": angle, "speed": None} if angle is not None and 0 <= angle <= 180 else unknown()
    direction = re.fullmatch(
        r"(?:(?:move|rotate|turn|raise|lift|lower) )?(?:the )?"
        r"(base|shoulder|elbow|wrist) (?:to the )?(left|right|up|down)(?: (.+))?", text)
    if direction:
        command = direction.group(1).upper() + "_" + direction.group(2).upper()
        rest = direction.group(3)
    else:
        short = re.fullmatch(r"(?:move )?(left|right|up|down)(?: (.+))?", text)
        if short:
            command = "MOVE_" + short.group(1).upper()
            rest = short.group(2)
        else:
            lift = re.fullmatch(r"(raise|lift|lower) (?:the )?(shoulder|elbow|wrist)(?: (.+))?", text)
            if not lift:
                return unknown()
            command = lift.group(2).upper() + ("_DOWN" if lift.group(1) == "lower" else "_UP")
            rest = lift.group(3)
    angle, speed = DEFAULT_ANGLE, DEFAULT_SPEED
    if rest:
        m = re.fullmatch(r"(.+?) degrees?(?: (?:at |to )?(.+?) percent(?: speed)?)?", rest)
        if not m:
            return unknown()
        angle = spoken_number(m.group(1))
        if m.group(2):
            speed = spoken_number(m.group(2))
    if angle is None or speed is None or not 1 <= angle <= 180 or not 1 <= speed <= 100:
        return unknown()
    return {"command": command, "angle": angle, "speed": speed}
