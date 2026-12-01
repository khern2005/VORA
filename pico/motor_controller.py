"""VORA nonblocking STEP/DIR motor with stepwise acceleration/deceleration.

OPEN LOOP: current_pulses counts generated STEP cycles, not actual motion.
JOG is deliberately allowed before SET HOME and across software limits, but
only when motor software-enable and STOP state permit. No collision avoidance.
"""
import math
from machine import Pin
from time import ticks_us, ticks_ms, ticks_diff
from joint_config import (
    JOINTS, HARDWARE_MOTION_ENABLED, DEFAULT_JOINT_RPM, MAX_JOINT_RPM,
    DEFAULT_JOINT_ACCEL_RPM_S, MAX_JOINT_ACCEL_RPM_S,
    angle_within_limits, degrees_to_pulses, pulses_to_degrees,
    PULSES_PER_MOTOR_REV, MIN_STEP_HALF_PERIOD_US,
    GRIPPER_PIN, WRIST_SERVO_PIN, STEPPER_PULSE_BACKEND,
    PIO_MAX_BURST_PULSES, PIO_MAX_BURST_MS,
)


class Motor:
    def __init__(self, name):
        if name not in JOINTS:
            raise ValueError("Unknown joint")
        self.name = name
        self.config = JOINTS[name]
        self.step = Pin(self.config["step_pin"], Pin.OUT, value=0)
        self.direction = Pin(self.config["dir_pin"], Pin.OUT, value=0)
        self.enable_output = None
        enable_pin = self.config.get("enable_pin")
        if enable_pin is not None:
            reserved = {GRIPPER_PIN, WRIST_SERVO_PIN}
            for joint_name, cfg in JOINTS.items():
                reserved.add(cfg["step_pin"])
                reserved.add(cfg["dir_pin"])
                if joint_name != name and cfg.get("enable_pin") is not None:
                    reserved.add(cfg["enable_pin"])
            if enable_pin in reserved:
                raise ValueError("ENABLE pin conflicts with another motor/servo GPIO")
            disabled_level = 1 if self.config.get("enable_active_low", True) else 0
            self.enable_output = Pin(enable_pin, Pin.OUT, value=disabled_level)
        self.current_pulses = 0
        self.target_pulses = 0
        self.homed = False
        self.stopped = False
        self.reference_method = None
        self.step_high = False
        self.active_direction = 1
        self.last_transition = ticks_us()
        self.last_completed_step_ms = ticks_ms()
        self.completed_step_events = 0
        self.rpm = DEFAULT_JOINT_RPM
        self.accel_rpm_s = DEFAULT_JOINT_ACCEL_RPM_S
        self.pulse_rate = 0.0
        self.half_period_us = 0
        self.pulse_backend = STEPPER_PULSE_BACKEND
        self._pio = None
        self._pio_pending_steps = 0
        if self.pulse_backend not in ("software", "pio"):
            raise ValueError("STEPPER_PULSE_BACKEND must be software or pio")
        if self.pulse_backend == "pio":
            # Import only in PIO mode: preserves host-side syntax/tests and a
            # known-working fallback if the MicroPython rp2 port differs.
            from pio_step_engine import PioStepEngine
            self._pio = PioStepEngine(self.name, self.config["step_pin"])
        self.set_enabled(bool(self.config["enabled"]))

    def set_enabled(self, enabled):
        enabled = bool(enabled)
        if not enabled:
            self.stop()
        self.config["enabled"] = enabled
        if self.enable_output is not None:
            active_low = self.config.get("enable_active_low", True)
            self.enable_output.value(int(not enabled) if active_low else int(enabled))

    def get_angle(self):
        return pulses_to_degrees(self.name, self.current_pulses)

    def get_target_angle(self):
        return pulses_to_degrees(self.name, self.target_pulses)

    def is_moving(self):
        return self.step_high or self.current_pulses != self.target_pulses

    def set_home(self):
        if self.is_moving():
            raise ValueError("Cannot SET HOME while a joint is moving")
        self.current_pulses = self.target_pulses = 0
        self.step.value(0)
        self.step_high = False
        self.pulse_rate = 0.0
        self.homed = True
        self.reference_method = "manual_reference"
        self.config["min_angle"] = None
        self.config["max_angle"] = None
        self.last_transition = ticks_us()

    def set_speed(self, rpm):
        if not 0 < rpm <= MAX_JOINT_RPM or not math.isfinite(rpm):
            return False
        self.rpm = float(rpm)
        return True

    def set_acceleration(self, rpm_per_second):
        value = float(rpm_per_second)
        if not math.isfinite(value) or not 0 < value <= MAX_JOINT_ACCEL_RPM_S:
            return False
        self.accel_rpm_s = value
        return True

    def pulses_per_joint_rev(self):
        return PULSES_PER_MOTOR_REV * self.config["gear_ratio"]

    def accel_pps2(self):
        return self.accel_rpm_s * self.pulses_per_joint_rev() / 60.0

    def speed_pps(self):
        return self.rpm * self.pulses_per_joint_rev() / 60.0

    def _check_ready(self):
        return HARDWARE_MOTION_ENABLED and not self.stopped and bool(self.config["enabled"])

    def _assign_target(self, target):
        if not self._check_ready():
            return False
        # Reject instantaneous reversal of an already moving stepper.
        old_remaining = self.target_pulses - self.current_pulses
        new_remaining = target - self.current_pulses
        if (self.is_moving() and old_remaining and new_remaining and
                (old_remaining > 0) != (new_remaining > 0)):
            raise ValueError("Wait for motor to stop before reversing direction")
        self.target_pulses = target
        if not self.is_moving():
            self.pulse_rate = 0.0
        return True

    def move_to(self, angle):
        if not self.homed or not angle_within_limits(self.name, angle):
            return False
        return self._assign_target(degrees_to_pulses(self.name, angle))

    def move_relative(self, degrees):
        return self.move_to(self.get_target_angle() + degrees)

    def jog(self, degrees):
        """Increment current estimated position, ignoring home and soft limits.

        No safeguards exist for unreferenced mechanical travel. Use low speeds,
        clear area and physical power cutoff. Prefer +/-5 degree increments.
        """
        return self._assign_target(
            self.current_pulses + degrees_to_pulses(self.name, degrees)
        )

    def stop(self):
        # STOP is intentionally immediate, not decelerated (software only).
        self.stopped = True
        self.target_pulses = self.current_pulses
        if self._pio is not None:
            self._pio.abort()
            self._pio_pending_steps = 0
        self.step.value(0)
        self.step_high = False
        self.pulse_rate = 0.0
        self.half_period_us = 0
        self.last_transition = ticks_us()

    def reset_stop(self):
        if self._pio is not None:
            self._pio.restart()
            self._pio_pending_steps = 0
        self.stopped = False
        self.last_transition = ticks_us()

    def _update_pio(self):
        # Complete a bounded hardware-timed pulse burst, then plan the next.
        # The PIO owns STEP timing; MicroPython owns target and acceleration.
        # Each acknowledged burst updates estimated steps ONCE; no feedback.
        if self._pio_pending_steps:
            if not self._pio.poll_finished():
                return
            self.current_pulses += self.active_direction * self._pio_pending_steps
            self.completed_step_events += self._pio_pending_steps
            self._pio_pending_steps = 0
            self.last_completed_step_ms = ticks_ms()
            if self.current_pulses == self.target_pulses:
                self.pulse_rate = 0.0
                return

        remaining_signed = self.target_pulses - self.current_pulses
        if not remaining_signed:
            self.pulse_rate = 0.0
            return
        remaining = abs(remaining_signed)
        acceleration = self.accel_pps2()
        initial_rate = min(self.speed_pps(),
                           math.sqrt(self.pulse_rate ** 2 + 2.0 * acceleration),
                           math.sqrt(2.0 * acceleration * remaining))
        estimated_half_us = max(MIN_STEP_HALF_PERIOD_US, int(500000.0 / initial_rate))
        batch = min(PIO_MAX_BURST_PULSES, remaining,
                    max(1, int(PIO_MAX_BURST_MS * 1000 / (2 * estimated_half_us))))
        rate = min(self.speed_pps(),
                   math.sqrt(self.pulse_rate ** 2 + 2.0 * acceleration * batch),
                   math.sqrt(2.0 * acceleration * remaining))
        half_us = max(MIN_STEP_HALF_PERIOD_US, int(500000.0 / rate))
        batch = min(batch, max(1, int(PIO_MAX_BURST_MS * 1000 / (2 * half_us))))
        self.active_direction = 1 if remaining_signed > 0 else -1
        dir_level = 1 if self.active_direction == 1 else 0
        if self.config.get("invert_dir", False):
            dir_level ^= 1
        self.direction.value(dir_level)
        self._pio.queue(batch, half_us)
        self._pio_pending_steps = batch
        self.half_period_us = half_us
        self.pulse_rate = rate
        self.last_transition = ticks_us()

    def update(self):
        if not self._check_ready():
            return
        if self._pio is not None:
            self._update_pio()
            return
        now = ticks_us()
        if self.step_high:
            if ticks_diff(now, self.last_transition) < self.half_period_us:
                return
            self.step.value(0)
            self.step_high = False
            self.current_pulses += self.active_direction
            self.completed_step_events += 1
            self.last_completed_step_ms = ticks_ms()
            self.last_transition = now
            if self.current_pulses == self.target_pulses:
                self.pulse_rate = 0.0
            return

        remaining_signed = self.target_pulses - self.current_pulses
        if not remaining_signed:
            self.pulse_rate = 0.0
            return

        remaining = abs(remaining_signed)
        a = self.accel_pps2()
        # Accelerate per pulse, but cap speed so stopping distance fits.
        next_rate = min(
            self.speed_pps(),
            math.sqrt(self.pulse_rate * self.pulse_rate + 2.0 * a),
            math.sqrt(2.0 * a * remaining),
        )
        # Half-period pulse mode retained to preserve the proven driver timing.
        next_half = max(MIN_STEP_HALF_PERIOD_US, int(500000.0 / next_rate))
        if ticks_diff(now, self.last_transition) < next_half:
            return
        self.active_direction = 1 if remaining_signed > 0 else -1
        # Convert logical +/- step direction to the driver's DIR pin level.
        # Invert only joints explicitly configured with invert_dir=True.
        dir_level = 1 if self.active_direction == 1 else 0
        if self.config.get("invert_dir", False):
            dir_level ^= 1
        self.direction.value(dir_level)
        self.step.value(1)
        self.step_high = True
        self.half_period_us = next_half
        self.pulse_rate = next_rate
        self.last_transition = now
