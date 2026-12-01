"""VORA gripper servo on GP8. Pulse widths from team calibration."""
from servo_controller import PulseServo

from joint_config import (
    GRIPPER_PIN, GRIPPER_OPEN_US, GRIPPER_CLOSED_US,
    GRIPPER_CENTER_US, SERVO_DEFAULT_SPEED_US_S,
    SERVO_DEFAULT_ACCEL_US_S2,
)


class Gripper(PulseServo):
    def __init__(self):
        super().__init__(pin=GRIPPER_PIN, min_us=GRIPPER_OPEN_US,
                         max_us=GRIPPER_CLOSED_US,
                         home_us=GRIPPER_CENTER_US,
                         default_speed_us_s=SERVO_DEFAULT_SPEED_US_S,
                         default_accel_us_s2=SERVO_DEFAULT_ACCEL_US_S2)
        self.state = "UNKNOWN"

    def open(self):
        self.command_us(GRIPPER_OPEN_US)
        self.state = "OPEN COMMANDED"

    def close(self):
        self.command_us(GRIPPER_CLOSED_US)
        self.state = "CLOSED COMMANDED"

    def center(self):
        self.home()
        self.state = "CENTER COMMANDED"

    def command_us(self, pulse_us):
        result = super().command_us(pulse_us)
        self.state = "CUSTOM PULSE COMMANDED"
        return result

    def stop_signal(self):
        super().stop_signal()
        self.state = "SIGNAL OFF"

    def status(self):
        result = super().status()
        result.update({"state": self.state,
                       "open_pulse_us": GRIPPER_OPEN_US,
                       "close_pulse_us": GRIPPER_CLOSED_US})
        return result
