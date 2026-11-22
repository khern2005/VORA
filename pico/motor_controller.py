
from machine import Pin
from time import ticks_us, ticks_diff

from joint_config import (
    JOINTS,
    HARDWARE_MOTION_ENABLED,
    angle_within_limits,
    degrees_to_pulses,
    pulses_to_degrees,
    PULSES_PER_MOTOR_REV
)


class Motor:
    def __init__(self, name):
        if name not in JOINTS:
            raise ValueError("Unknown joint")

        self.name = name
        self.config = JOINTS[name]

        self.step = Pin(
            self.config["step_pin"], Pin.OUT, value=0
        )
        self.direction = Pin(
            self.config["dir_pin"], Pin.OUT, value=0
        )

        self.current_pulses = 0
        self.target_pulses = 0

        self.stopped = False
        self.step_high = False
        self.active_direction = 1
        self.last_transition = ticks_us()

        # Default joint output speed in RPM
        self.rpm = 0.25

    def get_angle(self):
        return pulses_to_degrees(
            self.name, self.current_pulses
        )

    def get_target_angle(self):
        return pulses_to_degrees(
            self.name, self.target_pulses
        )

    def set_speed(self, rpm):
        # Maximum joint output speed: 2 RPM
        if rpm <= 0 or rpm > 2:
            print("RPM must be greater than 0 and at most 2")
            return False

        self.rpm = rpm
        print("Joint RPM set to:", rpm)
        return True

    def get_half_period_us(self):
        # Calculate STEP pulses per second
        pulses_per_second = (
            self.rpm
            * PULSES_PER_MOTOR_REV
            * self.config["gear_ratio"]
            / 60
        )

        # Calculate time between STEP transitions
        return round(
            1000000 / (2 * pulses_per_second)
        )

    def move_to(self, angle):
        if not HARDWARE_MOTION_ENABLED:
            print("Hardware motion locked")
            return False

        if self.stopped:
            print("STOP active")
            return False

        if not self.config["enabled"]:
            print("Joint disabled")
            return False

        if not angle_within_limits(self.name, angle):
            print("Target outside joint limits")
            return False

        self.target_pulses = degrees_to_pulses(
            self.name, angle
        )
        return True

    def move_relative(self, degrees):
        return self.move_to(
            self.get_target_angle() + degrees
        )

    def stop(self):
        self.stopped = True
        self.target_pulses = self.current_pulses
        self.step.value(0)
        self.step_high = False

    def reset_stop(self):
        self.stopped = False
        self.last_transition = ticks_us()

    def update(self):
        if (
            not HARDWARE_MOTION_ENABLED
            or self.stopped
            or not self.config["enabled"]
        ):
            return

        half_period_us = self.get_half_period_us()
        now = ticks_us()

        if ticks_diff(
            now, self.last_transition
        ) < half_period_us:
            return

        # Complete the current STEP pulse
        if self.step_high:
            self.step.value(0)
            self.step_high = False
            self.last_transition = now
            self.current_pulses += self.active_direction
            return

        # Stop generating pulses at the target
        if self.current_pulses == self.target_pulses:
            return

        # Determine movement direction
        self.active_direction = (
            1 if self.target_pulses > self.current_pulses
            else -1
        )

        self.direction.value(
            1 if self.active_direction == 1 else 0
        )

        # Start the next STEP pulse
        self.step.value(1)
        self.step_high = True
        self.last_transition = now

    def status(self):
        print("Joint:", self.name)
        print("  Angle:", round(self.get_angle(), 2))
        print("  Target:", round(self.get_target_angle(), 2))
        print("  RPM:", self.rpm)
        print("  Enabled:", self.config["enabled"])
        print("  STOP:", self.stopped)
