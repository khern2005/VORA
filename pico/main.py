
import sys
import select
from time import sleep_ms

from joint_config import (
    JOINTS,
    HARDWARE_MOTION_ENABLED,
    set_joint_limits
)

from motor_controller import Motor
from gripper_controller import Gripper


# Initialize motors
motors = {name: Motor(name) for name in JOINTS}

# Initialize MG996R gripper servo
gripper = Gripper()

# Initialize USB serial communication
poller = select.poll()
poller.register(sys.stdin, select.POLLIN)

print("VORA Pico 2 ready")

if HARDWARE_MOTION_ENABLED:
    print("Stepper hardware motion configured")
else:
    print("Stepper hardware motion LOCKED")

print("Gripper commands available:")
print("CENTER GRIPPER")
print("OPEN GRIPPER")
print("CLOSE GRIPPER")
print("GRIPPER STATUS")
print("GRIPPER SIGNAL_OFF")


def process_command(line):

    parts = line.strip().upper().split()

    if not parts:
        return

    action = parts[0]

    # ==========================
    # GRIPPER COMMANDS
    # ==========================

    # Center servo at 90 degrees
    if parts == ["CENTER", "GRIPPER"]:

        if gripper.set_angle(90):
            gripper.state = "CENTERED"
            print("Gripper centered at 90 degrees")

        return

    # Open gripper
    if parts == ["OPEN", "GRIPPER"]:
        gripper.open()
        return

    # Close gripper
    if parts == ["CLOSE", "GRIPPER"]:
        gripper.close()
        return

    # Display gripper status
    if parts == ["GRIPPER", "STATUS"]:
        gripper.status()
        return

    # Disable gripper PWM signal
    if parts == ["GRIPPER", "SIGNAL_OFF"]:
        gripper.stop_signal()
        return

    # ==========================
    # GENERAL COMMANDS
    # ==========================

    if action == "STATUS":

        for motor in motors.values():
            motor.status()

        gripper.status()
        return

    if action == "STOP":

        for motor in motors.values():
            motor.stop()

        gripper.stop_signal()

        print("Software STOP active")
        return

    if action == "RESET_STOP":

        for motor in motors.values():
            motor.reset_stop()

        print("Stepper software STOP reset")
        return

    # ==========================
    # JOINT VALIDATION
    # ==========================

    if len(parts) < 2:
        print("Missing joint name")
        return

    name = parts[1].lower()

    if name not in motors:
        print("Unknown joint:", name)
        return

    motor = motors[name]

    # ==========================
    # JOINT LIMITS
    # ==========================

    if action == "LIMIT" and len(parts) == 4:

        try:
            minimum = float(parts[2])
            maximum = float(parts[3])

            if minimum > 0 or maximum < 0:
                print("Limits must include startup zero")
                return

            if not minimum <= motor.get_angle() <= maximum:
                print("Current position outside limits")
                return

            set_joint_limits(name, minimum, maximum)

            print("Limits updated:", name)

        except ValueError as error:
            print("Invalid limits:", error)

        return

    # ==========================
    # ENABLE / DISABLE
    # ==========================

    if action == "ENABLE":

        if not HARDWARE_MOTION_ENABLED:
            print("Hardware motion locked")

        elif (
            JOINTS[name]["min_angle"] is None
            or JOINTS[name]["max_angle"] is None
        ):
            print("Configure limits first")

        else:
            JOINTS[name]["enabled"] = True
            print(name, "enabled")

        return

    if action == "DISABLE":

        motor.stop()
        JOINTS[name]["enabled"] = False

        print(name, "disabled")
        return

    # ==========================
    # MOTOR MOVEMENT
    # ==========================

    if action in ("MOVE", "RELATIVE", "SPEED"):

        if len(parts) != 3:
            print("Invalid command format")
            return

        try:
            value = float(parts[2])

        except ValueError:
            print("Invalid numeric value")
            return

        if action == "MOVE":
            motor.move_to(value)

        elif action == "RELATIVE":
            motor.move_relative(value)

        elif action == "SPEED":
            motor.set_speed(value)

        return

    print("Unknown command:", line.strip())


# ==========================
# MAIN LOOP
# ==========================

while True:

    if poller.poll(0):

        line = sys.stdin.readline()

        if line:

            try:
                process_command(line)

            except Exception as error:
                print("Command error:", error)

    for motor in motors.values():
        motor.update()

    sleep_ms(1)
