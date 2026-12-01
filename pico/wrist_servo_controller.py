"""Wrist rotation servo on GP9, calibrated by user as 180 degrees total.

Angle is absolute 0..180; 90 = 1500us center/home; 0=500us, 180=2500us.
No encoder confirms shaft angle or end-stop accessibility.
"""
from servo_controller import PulseServo
from joint_config import (
    WRIST_SERVO_PIN, WRIST_SERVO_MIN_US as WRIST_MIN_US,
    WRIST_SERVO_MAX_US as WRIST_MAX_US,
    WRIST_SERVO_HOME_US as WRIST_HOME_US,
    WRIST_SERVO_TRAVEL_DEG as WRIST_FULL_TRAVEL_DEG,
    WRIST_SERVO_ANGLE_SIGN as WRIST_ANGLE_SIGN,
    SERVO_DEFAULT_SPEED_US_S, SERVO_DEFAULT_ACCEL_US_S2,
    WRIST_SERVO_HOME_ANGLE_DEG,
)


class WristRotation(PulseServo):
    def __init__(self):
        super().__init__(pin=WRIST_SERVO_PIN, min_us=WRIST_MIN_US, max_us=WRIST_MAX_US,
                         home_us=WRIST_HOME_US,
                         default_speed_us_s=SERVO_DEFAULT_SPEED_US_S,
                         default_accel_us_s2=SERVO_DEFAULT_ACCEL_US_S2)

    def command_angle(self, degrees):
        degrees = float(degrees)
        if degrees < 0 or degrees > WRIST_FULL_TRAVEL_DEG:
            raise ValueError("Wrist servo angle must be 0..180 degrees")
        pulse = self.home_us + WRIST_ANGLE_SIGN * (
            (degrees - WRIST_SERVO_HOME_ANGLE_DEG) * (self.max_us - self.min_us) / WRIST_FULL_TRAVEL_DEG
        )
        return self.command_us(pulse)

    def get_command_angle(self):
        if self.current_us is None:
            return None
        return WRIST_SERVO_HOME_ANGLE_DEG + WRIST_ANGLE_SIGN * (
            (self.current_us - self.home_us) * WRIST_FULL_TRAVEL_DEG / (self.max_us - self.min_us)
        )

    def get_target_angle(self):
        if self.target_us is None:
            return None
        return WRIST_SERVO_HOME_ANGLE_DEG + WRIST_ANGLE_SIGN * (
            (self.target_us - self.home_us) * WRIST_FULL_TRAVEL_DEG / (self.max_us - self.min_us)
        )

    def status(self):
        result = super().status()
        result.update({"full_travel_degrees": WRIST_FULL_TRAVEL_DEG,
                       "angle_sign": WRIST_ANGLE_SIGN,
                       "commanded_angle_deg": round(self.get_command_angle(), 2)
                       if self.get_command_angle() is not None else None,
                       "target_angle_deg": round(self.get_target_angle(), 2)
                       if self.get_target_angle() is not None else None})
        return result
