"""50 Hz servo PWM with acceleration/deceleration of the *commanded pulse*.

This does not control or measure servo shaft speed. The first command applies
immediately because initial shaft position is unknown; later commands ramp.
"""
import math
from machine import Pin, PWM
from time import ticks_ms, ticks_diff

from joint_config import (
    SERVO_PWM_HZ as PWM_HZ, SERVO_PERIOD_US as PERIOD_US,
    SERVO_DEFAULT_SPEED_US_S, SERVO_DEFAULT_ACCEL_US_S2,
    SERVO_SPEED_MIN_US_S, SERVO_SPEED_MAX_US_S,
    SERVO_ACCEL_MIN_US_S2, SERVO_ACCEL_MAX_US_S2,
)


class PulseServo:
    def __init__(self, pin, min_us, max_us, home_us,
                 default_speed_us_s=SERVO_DEFAULT_SPEED_US_S, default_accel_us_s2=SERVO_DEFAULT_ACCEL_US_S2):
        if not (0 < min_us < home_us < max_us < PERIOD_US):
            raise ValueError("Invalid servo configuration")
        self.pin = pin
        self.min_us = int(min_us)
        self.max_us = int(max_us)
        self.home_us = int(home_us)
        self.speed_us_s = float(default_speed_us_s)
        self.accel_us_s2 = float(default_accel_us_s2)
        self.pwm = PWM(Pin(pin))
        self.pwm.freq(PWM_HZ)
        self.pwm.duty_u16(0)
        self.current_us = None
        self.target_us = None
        self.signal_on = False
        self._last_tick = ticks_ms()
        self._fraction = 0.0
        self._velocity = 0.0
        self._direction = 0

    def _apply(self, pulse_us):
        duty = int(round(int(pulse_us) * 65535 / PERIOD_US))
        self.pwm.duty_u16(duty)

    def command_us(self, pulse_us):
        pulse_us = int(round(pulse_us))
        if not self.min_us <= pulse_us <= self.max_us:
            raise ValueError("Pulse outside {}..{} us".format(self.min_us, self.max_us))
        if self.current_us is not None and self.target_us is not None:
            old_direction = 1 if self.target_us > self.current_us else -1 if self.target_us < self.current_us else 0
            new_direction = 1 if pulse_us > self.current_us else -1 if pulse_us < self.current_us else 0
            if old_direction != new_direction:
                self._velocity = 0.0  # do not continue old-direction velocity
                self._fraction = 0.0
        self.target_us = pulse_us
        self.signal_on = True
        self._last_tick = ticks_ms()
        if self.current_us is None:
            # No position feedback. Never pretend a servo is physically at home.
            self.current_us = pulse_us
            self._apply(pulse_us)
        return pulse_us

    def home(self):
        return self.command_us(self.home_us)

    def set_speed(self, us_per_second):
        speed = float(us_per_second)
        if not math.isfinite(speed) or not (SERVO_SPEED_MIN_US_S <= speed <= SERVO_SPEED_MAX_US_S):
            raise ValueError("Servo setpoint speed must be 1..6000 us/s")
        self.speed_us_s = speed

    def set_acceleration(self, us_per_second_squared):
        acceleration = float(us_per_second_squared)
        if not math.isfinite(acceleration) or not (SERVO_ACCEL_MIN_US_S2 <= acceleration <= SERVO_ACCEL_MAX_US_S2):
            raise ValueError("Servo setpoint acceleration must be 10..20000 us/s^2")
        self.accel_us_s2 = acceleration

    def update(self):
        if not self.signal_on or self.target_us is None or self.current_us is None:
            return
        now = ticks_ms()
        dt_ms = ticks_diff(now, self._last_tick)
        if dt_ms <= 0:
            return
        dt = min(dt_ms, 100) / 1000.0
        self._last_tick = now
        remaining = self.target_us - self.current_us
        if remaining == 0:
            self._velocity = 0.0
            self._fraction = 0.0
            return
        direction = 1 if remaining > 0 else -1
        if self._direction and direction != self._direction:
            self._velocity = 0.0
            self._fraction = 0.0
        self._direction = direction
        a = self.accel_us_s2
        # One-dimensional trapezoidal/triangular setpoint profile.
        stop_speed = math.sqrt(2.0 * a * abs(remaining))
        desired = min(self.speed_us_s, stop_speed)
        if self._velocity < desired:
            self._velocity = min(desired, self._velocity + a * dt)
        else:
            self._velocity = max(desired, self._velocity - a * dt)
        self._fraction += self._velocity * dt
        change = int(self._fraction)
        if change == 0:
            return
        self._fraction -= change
        change = min(change, abs(remaining))
        self.current_us += direction * change
        self._apply(self.current_us)
        if self.current_us == self.target_us:
            self._velocity = 0.0
            self._fraction = 0.0
            self._direction = 0

    def stop_signal(self):
        self.pwm.duty_u16(0)
        self.signal_on = False
        self.current_us = None
        self.target_us = None
        self._velocity = 0.0
        self._fraction = 0.0
        self._direction = 0

    def status(self):
        return {
            "pin": self.pin,
            "current_pulse_us": self.current_us,
            "target_pulse_us": self.target_us,
            "speed_us_per_s": self.speed_us_s,
            "accel_us_per_s2": self.accel_us_s2,
            "setpoint_velocity_us_per_s": round(self._velocity, 2),
            "signal_on": self.signal_on,
            "position_verified": False,
            "pulse_limits_us": [self.min_us, self.max_us],
            "home_pulse_us": self.home_us,
            "moving_setpoint": bool(self.signal_on and self.current_us != self.target_us),
        }
