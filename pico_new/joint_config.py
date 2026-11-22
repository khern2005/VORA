"""VORA Motion 4.6 - central hardware, motion and calibration defaults.

Edit this file to tune VORA. These are SOFTWARE references, not sensor-verified
positions. Confirm the robot is physically in its supported SLEEP pose before
any CONFIRM STARTUP command. No limit switches or encoders are installed.
"""
# spare: 24 pu- 25 du- 26 en-
# 1. STEPPER HARDWARE: Pico GPIO numbers, not physical header pin numbers.
PULSES_PER_MOTOR_REV = 800  # Must match actual integrated driver's step setting.
HARDWARE_MOTION_ENABLED = True  # Software permission, not actuator power.
JOINT_ORDER = ("base", "shoulder", "elbow", "wrist")
JOINTS = {
    "base": {
        "step_pin": 12, "dir_pin": 13, "gear_ratio": 20,
        "enable_pin": None, "enable_active_low": True, "invert_dir": False,
        "min_angle": None, "max_angle": None, "enabled": True,
    },
    "shoulder": {
        "step_pin": 15, "dir_pin": 16, "gear_ratio": 20,
        "enable_pin": None, "enable_active_low": True, "invert_dir": False,
        "min_angle": None, "max_angle": None, "enabled": True,
    },
    "elbow": {
        "step_pin": 6, "dir_pin": 7, "gear_ratio": 20,
        "enable_pin": None, "enable_active_low": True, "invert_dir": True,
        "min_angle": None, "max_angle": None, "enabled": True,
    },
    "wrist": {
        "step_pin": 9, "dir_pin": 10, "gear_ratio": 16,
        "enable_pin": None, "enable_active_low": True, "invert_dir": False,
        "min_angle": None, "max_angle": None, "enabled": True,
    },
}
# Optional future enable GPIOs (NOT wired): GP10, GP11, GP12, GP13.
# Verify electrical input voltage/polarity and circuit before assigning them.

# 2. STEPPER MOTION DEFAULTS.
DEFAULT_JOINT_RPM = 5.0
MAX_JOINT_RPM = 15.0  # Default conservative cap; do not infer higher safe speeds from code
JOG_DEGREES = 5.0
DEFAULT_JOINT_ACCEL_RPM_S = 3.0
MAX_JOINT_ACCEL_RPM_S = 10.0
MIN_STEP_HALF_PERIOD_US = 100
MOVEJ_WATCHDOG_MIN_MS = 3000
MOVEJ_WATCHDOG_PERIOD_FACTOR_MS = 5000.0
# A command reply can block the main Python loop even while USB is connected.
# Loops delayed by this amount are noted and excluded from watchdog elapsed time.
LOOP_PAUSE_REPORT_MS = 100
LOOP_WATCHDOG_GAP_CAP_MS = 50

# Backend: keep "software" until each PIO output has been verified with a
# logic analyzer and the installed integrated driver's STEP pulse requirements.
STEPPER_PULSE_BACKEND = "software"  # "software" or "pio"
PIO_CLOCK_HZ = 1_000_000
PIO_STATE_MACHINE_IDS = {"base": 0, "shoulder": 1, "elbow": 2, "wrist": 3}
PIO_MAX_BURST_PULSES = 8
PIO_MAX_BURST_MS = 25

# RETURN SLEEP must not inherit a 20-RPM diagnostic speed accidentally.
DEFAULT_RETURN_SLEEP_RPM = 2.0

#servo spare pin: 4
# 3. SERVO PWM AND MOTOR DEFAULTS.
SERVO_PWM_HZ = 50
SERVO_PERIOD_US = 20000
SERVO_DEFAULT_SPEED_US_S = 1000.0
SERVO_DEFAULT_ACCEL_US_S2 = 2000.0
SERVO_SPEED_MIN_US_S = 1.0
SERVO_SPEED_MAX_US_S = 6000.0
SERVO_ACCEL_MIN_US_S2 = 10.0
SERVO_ACCEL_MAX_US_S2 = 20000.0

GRIPPER_PIN = 3

 #8
GRIPPER_OPEN_US = 800
GRIPPER_CLOSED_US = 2500
GRIPPER_CENTER_US = 1500

WRIST_SERVO_PIN =  2 #9
WRIST_SERVO_MIN_US = 500
WRIST_SERVO_MAX_US = 2500
WRIST_SERVO_HOME_US = 1500
WRIST_SERVO_HOME_ANGLE_DEG = 90.0
WRIST_SERVO_TRAVEL_DEG = 180.0
WRIST_SERVO_ANGLE_SIGN = 1

# 4. MEASURED STARTUP CALIBRATION (2026-11-14).
# SLEEP step counts are relative to working HOME=0 for each joint.
# These are open-loop pulse estimates, not encoder-confirmed positions.
CALIBRATION_PROFILE_VERSION = "2026-11-14-manual-v2-servo-rest"
CALIBRATED_SLEEP_PULSES = {
    "base": 0, "shoulder": -888, "elbow": -1332, "wrist": 0,
}
CALIBRATED_WORKING_LIMITS = {
    "base": (-90.0, 90.0),
    "shoulder": (0.0, 180.0),
    "elbow": (-20.0, 200.0),
    "wrist": (-45.0, 225.0),
}
# Operator has confirmed both servos are identical at SLEEP and HOME.
CALIBRATED_SLEEP_WRIST_SERVO_US = WRIST_SERVO_HOME_US
CALIBRATED_HOME_WRIST_SERVO_US = WRIST_SERVO_HOME_US
CALIBRATED_SLEEP_GRIPPER_US = GRIPPER_CLOSED_US
CALIBRATED_HOME_GRIPPER_US = GRIPPER_CLOSED_US

# 5. STARTUP COMMAND AND COMMUNICATION DEFAULTS.
DEFAULT_STARTUP_WAKE_RPM = 1
STARTUP_INIT_SERVOS = True
MAX_COMMAND_CHARS = 300
MAIN_LOOP_IDLE_US = 200


def set_joint_limits(name, minimum, maximum):
    if name not in JOINTS:
        raise ValueError("Unknown joint")
    if minimum >= maximum:
        raise ValueError("Invalid joint limits")
    JOINTS[name]["min_angle"] = minimum
    JOINTS[name]["max_angle"] = maximum


def angle_within_limits(name, angle):
    cfg = JOINTS[name]
    low, high = cfg["min_angle"], cfg["max_angle"]
    return low is not None and high is not None and low <= angle <= high


def degrees_to_pulses(name, angle):
    return round(angle * PULSES_PER_MOTOR_REV * JOINTS[name]["gear_ratio"] / 360)


def pulses_to_degrees(name, pulses):
    return pulses * 360 / (PULSES_PER_MOTOR_REV * JOINTS[name]["gear_ratio"])
