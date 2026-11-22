"""Raspberry Pi adapter for VORA Pico Motion 4.6. No serial I/O at import."""
import json
import time
import uuid

try:
    import serial
except ImportError:
    serial = None

pico_serial = None
SESSION = uuid.uuid4().hex[:12]
MAX_VOICE_STEP_DEG = 15

MOVEMENT_MAP = {
    "BASE_LEFT": ("BASE", -1), "BASE_RIGHT": ("BASE", 1),
    "SHOULDER_UP": ("SHOULDER", 1), "SHOULDER_DOWN": ("SHOULDER", -1),
    "ELBOW_UP": ("ELBOW", 1), "ELBOW_DOWN": ("ELBOW", -1),
    "WRIST_LEFT": ("WRIST", -1), "WRIST_RIGHT": ("WRIST", 1),
    "WRIST_UP": ("WRIST", 1), "WRIST_DOWN": ("WRIST", -1),
    "MOVE_LEFT": ("BASE", -1), "MOVE_RIGHT": ("BASE", 1),
    "MOVE_UP": ("SHOULDER", 1), "MOVE_DOWN": ("SHOULDER", -1),
}
GRIPPER_MAP = {"OPEN_GRIPPER": "OPEN GRIPPER", "CLOSE_GRIPPER": "CLOSE GRIPPER"}
CONTROL_MAP = {"STOP": "STOP", "CALIBRATION_STATUS": "CALIBRATION STATUS", "SLEEP_STATUS": "SLEEP STATUS", "STATUS": "STATUS", "MOTION_STATUS": "MOTION STATUS",
               "PING": "PING", "CAPABILITIES": "CAPABILITIES"}


VOICE_MIN_RPM = 0.25
VOICE_MAX_RPM = 2.0


def speed_to_rpm(speed):
    """Convert spoken percentage into a conservative RPM range."""
    if speed is None:
        return None
    try:
        percent = float(speed)
    except (TypeError, ValueError):
        return None
    if not 1 <= percent <= 100:
        return None
    return VOICE_MIN_RPM + (percent / 100) * (
        VOICE_MAX_RPM - VOICE_MIN_RPM
    )


def format_command(command, angle=None, speed=None):
    """Translate parsed voice intent to current Pico syntax; never send hardware commands."""
    command = str(command).upper()
    if command in MOVEMENT_MAP:
        try:
            angle = float(angle)
        except (ValueError, TypeError):
            return None
        if not 0 < angle <= MAX_VOICE_STEP_DEG:
            return None
        # Spoken speed is a percentage, NOT the firmware's RPM. Don't misapply it.
        joint, sign = MOVEMENT_MAP[command]
        if speed is not None:
            rpm = speed_to_rpm(speed)
            if rpm is None:
                return None
            return f"RELATIVE {joint} {sign * angle:g} {rpm:.4f}"
        return f"RELATIVE {joint} {sign * angle:g}"
    if command in GRIPPER_MAP:
        return GRIPPER_MAP[command]
    if command == "WRIST_SERVO_HOME":
        return "WRIST_SERVO HOME"
    if command == "WRIST_SERVO_ANGLE":
        try:
            value = float(angle)
        except (TypeError, ValueError):
            return None
        return f"WRIST_SERVO ANGLE {value:g}" if 0 <= value <= 180 else None
    if command == "HOME":
        return None  # Requires physical reference; never auto-home from voice.
    if command in CONTROL_MAP:
        return CONTROL_MAP[command]
    # HOME is deliberately not mapped: RETURN HOME requires established physical reference.
    return None


def connect_pico(port="/dev/ttyACM0", baudrate=115200):
    global pico_serial
    if serial is None:
        print("Install pyserial to connect to Pico")
        return False
    try:
        pico_serial = serial.Serial(port, baudrate, timeout=0.2, write_timeout=1)
        time.sleep(2)
        pico_serial.reset_input_buffer()
        print("Connected to Pico:", port)
        return True
    except (serial.SerialException, OSError) as error:
        pico_serial = None
        print("Pico connection failed:", error)
        return False


def send_message(message, timeout=2.0):
    """Send JSON envelope; correlate by ID; reject errors and missing acknowledgements.

    An ACK means accepted, not physically completed. Never automatically retry motion.
    """
    if pico_serial is None or not pico_serial.is_open:
        print("Pico is not connected")
        return False
    request_id = uuid.uuid4().hex[:12]
    envelope = {"id": request_id, "session": SESSION, "cmd": message}
    try:
        pico_serial.write((json.dumps(envelope, separators=(",", ":")) + "\n").encode())
        pico_serial.flush()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            raw = pico_serial.readline().decode("utf-8", errors="replace").strip()
            if not raw:
                continue
            if not raw.startswith("VORA:"):
                print("Pico log:", raw)
                continue
            try:
                response = json.loads(raw[5:])
            except json.JSONDecodeError:
                print("Malformed Pico response:", raw)
                continue
            if response.get("id") != request_id or response.get("session") != SESSION:
                print("Ignoring unmatched Pico response")
                continue
            print("Pico:", response.get("message", ""))
            if not response.get("ok", False):
                return False
            return response
        print("No matching Pico acknowledgement; movement state UNKNOWN. Do not resend blindly.")
        return False
    except (OSError, serial.SerialException) as error:
        print("Serial communication error:", error)
        return False


def execute_command(command, angle=None, speed=None):
    message = format_command(command, angle=angle, speed=speed)
    if message is None:
        print("Unsupported or unsafe command:", command, angle)
        return False
    return send_message(message)


def disconnect_pico():
    global pico_serial
    if pico_serial is not None:
        pico_serial.close()
        pico_serial = None
        print("Disconnected from Pico")
