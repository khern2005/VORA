
# joint_config.py
# VORA - Four Joint Configuration

PULSES_PER_MOTOR_REV = 800

# Hardware motion is locked until the assembled arm
# has been verified for safe operation.
HARDWARE_MOTION_ENABLED = True

JOINTS = {
    "base": {
        "step_pin": 0,
        "dir_pin": 1,
        "gear_ratio": 20,
        "min_angle": None,
        "max_angle": None,
        "speed": 20,
        "enabled": False
    },
    "shoulder": {
        "step_pin": 2,
        "dir_pin": 3,
        "gear_ratio": 20,
        "min_angle": None,
        "max_angle": None,
        "speed": 20,
        "enabled": False
    },
    "elbow": {
        "step_pin": 4,
        "dir_pin": 5,
        "gear_ratio": 20,
        "min_angle": None,
        "max_angle": None,
        "speed": 20,
        "enabled": False
    },
    "wrist": {
        "step_pin": 6,
        "dir_pin": 7,
        "gear_ratio": 16,
        "min_angle": None,
        "max_angle": None,
        "speed": 20,
        "enabled": False
    }
}


def set_joint_limits(name, minimum, maximum):
    if name not in JOINTS:
        raise ValueError("Unknown joint")

    if minimum >= maximum:
        raise ValueError("Invalid joint limits")

    JOINTS[name]["min_angle"] = minimum
    JOINTS[name]["max_angle"] = maximum


def angle_within_limits(name, angle):
    config = JOINTS[name]

    minimum = config["min_angle"]
    maximum = config["max_angle"]

    if minimum is None or maximum is None:
        return False

    return minimum <= angle <= maximum


def degrees_to_pulses(name, angle):
    ratio = JOINTS[name]["gear_ratio"]

    return round(
        angle * PULSES_PER_MOTOR_REV * ratio / 360
    )


def pulses_to_degrees(name, pulses):
    ratio = JOINTS[name]["gear_ratio"]

    return (
        pulses * 360 /
        (PULSES_PER_MOTOR_REV * ratio)
    )
