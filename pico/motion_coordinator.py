"""Nonblocking open-loop FIND and approximate coordinated MOVEJ.

Stepper FIND/JOG intentionally ignore software limits and manual homing.
SLEEP records an operator-confirmed physical parking pose in estimated pulse
coordinates, even before HOME. When SET HOME re-zeroes a joint, the stored
SLEEP coordinates are translated so they continue to describe the same pose.
Only RETURN SLEEP can bypass working limits to reach this exact saved pose.
Normal MOVEJ and RETURN HOME still require home/limits.
MOVEJ estimates time accounting for acceleration, but independent software
step generators, load and lack of encoder feedback prevent strict sync.
"""
import math
from time import ticks_ms, ticks_diff
from joint_config import (
    JOINTS, JOG_DEGREES, HARDWARE_MOTION_ENABLED, MAX_JOINT_RPM,
    PULSES_PER_MOTOR_REV, angle_within_limits,
    degrees_to_pulses, pulses_to_degrees,
    CALIBRATION_PROFILE_VERSION, CALIBRATED_SLEEP_PULSES,
    CALIBRATED_WORKING_LIMITS, CALIBRATED_SLEEP_WRIST_SERVO_US,
    CALIBRATED_SLEEP_GRIPPER_US, CALIBRATED_HOME_WRIST_SERVO_US,
    CALIBRATED_HOME_GRIPPER_US, MOVEJ_WATCHDOG_MIN_MS,
    MOVEJ_WATCHDOG_PERIOD_FACTOR_MS, WRIST_SERVO_TRAVEL_DEG,
    WRIST_SERVO_MAX_US, WRIST_SERVO_MIN_US, WRIST_SERVO_ANGLE_SIGN,
    WRIST_SERVO_HOME_ANGLE_DEG, LOOP_PAUSE_REPORT_MS,
    LOOP_WATCHDOG_GAP_CAP_MS,
)


class MotionCoordinator:
    def __init__(self, motors, wrist_servo=None):
        self.motors = motors
        self.wrist_servo = wrist_servo
        self.active = None
        self.last_result = "None"
        self.fault = None
        # Volatile, operator-confirmed SLEEP pose (can be captured BEFORE HOME).
        # Step counts are relative to the current software coordinate origin.
        # They must be translated when SET HOME redefines that origin.
        # Servo targets are optional at capture if PWM has not yet been set.
        self.sleep_pose = None
        self.sleep_invalid_reason = "Not set since startup"
        self.startup_sleep_confirmed = False
        self._last_service_tick_ms = ticks_ms()
        self._service_elapsed_ms = 0
        self._largest_loop_gap_ms = 0
        self._last_loop_gap_ms = 0
        self._long_loop_gaps = 0
        self._last_serial_bytes = 0
        self._last_serial_write_ms = 0
        self._max_serial_write_ms = 0
        self.last_fault_details = None

    def sleep_status(self):
        if self.sleep_pose is None:
            return {"set": False, "reason": self.sleep_invalid_reason}
        pose = self.sleep_pose
        return {
            "set": True,
            "joints_deg": {name: round(pulses_to_degrees(name, count), 3)
                           for name, count in pose["joint_pulses"].items()},
            "joint_pulses": dict(pose["joint_pulses"]),
            "outside_working_limits": {
                name: bool(m.homed and m.config["min_angle"] is not None and
                           not angle_within_limits(name,
                               pulses_to_degrees(name, pose["joint_pulses"][name])))
                for name, m in self.motors.items()
            },
            "wrist_servo_us": pose["wrist_servo_us"],
            "wrist_servo_angle_deg": pose["wrist_servo_angle_deg"],
            "gripper_us": pose["gripper_us"],
            "uncaptured_servo_setpoints_are_not_commanded": True,
            "reference": pose.get("reference", "operator_recorded_parking_pose"),
            "position_verified": False,
            "persistent_after_reboot": False,
        }

    def clear_sleep(self, reason="Operator cleared SLEEP pose"):
        self.startup_sleep_confirmed = False
        self.sleep_pose = None
        self.sleep_invalid_reason = reason

    def shift_sleep_reference(self, name, previous_origin_pulses):
        """Called AFTER a joint's SET HOME. Preserve physical SLEEP location.

        The stepper has just changed its software coordinate from old_pulses to
        new_pulses = old_pulses - previous_origin_pulses; the saved point must
        undergo the SAME translation. Do not erase SLEEP on manual rehoming.
        """
        if self.sleep_pose is not None:
            self.sleep_pose["joint_pulses"][name] -= previous_origin_pulses

    def capture_sleep(self, gripper, wrist_servo):
        """Record current software STEP counts, no HOME or LIMIT prerequisite.

        The operator must confirm this is a safe, mechanically supported park
        pose. Missing/disabled servo signals are stored as None rather than
        inventing a physical angle or forcing an initial PWM command.
        """
        self.require_idle()
        if self.fault:
            raise ValueError("Motion fault; manually reestablish reference before SET SLEEP")
        servo_values = {}
        for label, servo in (("wrist_servo", wrist_servo), ("gripper", gripper)):
            if servo.signal_on and servo.current_us is not None:
                if servo.target_us is None or servo.current_us != servo.target_us:
                    raise ValueError("Wait for {} setpoint to finish before SET SLEEP".format(label))
                servo_values[label] = int(servo.target_us)
            else:
                servo_values[label] = None
        self.startup_sleep_confirmed = False
        self.sleep_pose = {
            "joint_pulses": {name: motor.current_pulses
                             for name, motor in self.motors.items()},
            "wrist_servo_us": servo_values["wrist_servo"],
            "wrist_servo_angle_deg": (round(wrist_servo.get_target_angle(), 2)
                                      if servo_values["wrist_servo"] is not None else None),
            "gripper_us": servo_values["gripper"],
        }
        self.sleep_invalid_reason = None
        return self.sleep_status()

    def calibration_status(self):
        """Measured defaults are not proof of physical position after reboot."""
        return {
            "profile": CALIBRATION_PROFILE_VERSION,
            "sleep_relative_to_home_pulses": dict(CALIBRATED_SLEEP_PULSES),
            "sleep_relative_to_home_degrees": {
                name: round(pulses_to_degrees(name, pulses), 3)
                for name, pulses in CALIBRATED_SLEEP_PULSES.items()
            },
            "working_limits_deg": {
                name: list(limits)
                for name, limits in CALIBRATED_WORKING_LIMITS.items()
            },
            "direction_inverted": {
                name: bool(JOINTS[name].get("invert_dir", False)) for name in self.motors
            },
            "startup_sleep_confirmed": bool(self.startup_sleep_confirmed),
            "physical_position_verified": False,
            "servo_sleep_positions_known": (
                CALIBRATED_SLEEP_WRIST_SERVO_US is not None and
                CALIBRATED_SLEEP_GRIPPER_US is not None),
            "servo_sleep_setpoints_us": {
                "wrist_servo": CALIBRATED_SLEEP_WRIST_SERVO_US,
                "gripper": CALIBRATED_SLEEP_GRIPPER_US,
            },
            "servo_home_setpoints_us": {
                "wrist_servo": CALIBRATED_HOME_WRIST_SERVO_US,
                "gripper": CALIBRATED_HOME_GRIPPER_US,
            },
            "procedure": "At verified physical SLEEP before any steps: "
                         "CONFIRM STARTUP (automatic WAKE), or "
                         "CONFIRM STARTUP SLEEP then WAKE",
        }

    def confirm_calibrated_sleep(self):
        """Only set software origin after operator confirms physical SLEEP.

        Reject if Pico has generated ANY step since power-on, or a reference
        was previously set. Motion MUST NOT be triggered by this command.
        """
        self.require_idle()
        if self.fault:
            raise ValueError("Motion fault active; inspect and restart from known physical SLEEP")
        if any(m.homed or m.completed_step_events or m.current_pulses != 0
               or m.target_pulses != 0 or m.stopped or not m.config["enabled"]
               for m in self.motors.values()):
            raise ValueError("Startup confirmation allowed only before first step "
                             "after reboot, with motors enabled and STOP cleared")
        if set(CALIBRATED_SLEEP_PULSES) != set(self.motors) or set(CALIBRATED_WORKING_LIMITS) != set(self.motors):
            raise ValueError("Incomplete calibration profile")
        for name, limits in CALIBRATED_WORKING_LIMITS.items():
            if len(limits) != 2 or not (limits[0] <= 0 <= limits[1]):
                raise ValueError("Invalid saved working limits for " + name)
        # All checks above are completed before mutating software counters.
        for name, m in self.motors.items():
            m.set_home()
            m.current_pulses = m.target_pulses = int(CALIBRATED_SLEEP_PULSES[name])
            m.reference_method = "operator_confirmed_calibrated_sleep"
            m.config["min_angle"], m.config["max_angle"] = CALIBRATED_WORKING_LIMITS[name]
        self.sleep_pose = {
            "joint_pulses": dict(CALIBRATED_SLEEP_PULSES),
            "wrist_servo_us": CALIBRATED_SLEEP_WRIST_SERVO_US,
            "wrist_servo_angle_deg": (
                round(self.wrist_servo.get_target_angle(), 2)
                if self.wrist_servo is not None and self.wrist_servo.signal_on
                else (None if CALIBRATED_SLEEP_WRIST_SERVO_US is None else
                      round(WRIST_SERVO_HOME_ANGLE_DEG + (CALIBRATED_SLEEP_WRIST_SERVO_US -
                            CALIBRATED_HOME_WRIST_SERVO_US) *
                            WRIST_SERVO_TRAVEL_DEG /
                            (WRIST_SERVO_MAX_US - WRIST_SERVO_MIN_US) *
                            WRIST_SERVO_ANGLE_SIGN, 2))),
            "gripper_us": CALIBRATED_SLEEP_GRIPPER_US,
            "reference": "operator_confirmed_calibrated_startup_sleep",
        }
        self.sleep_invalid_reason = None
        self.startup_sleep_confirmed = True
        self.last_result = "Calibrated SLEEP software reference confirmed; no motion"
        return self.calibration_status()

    def begin_calibrated_wake(self, rpm=0.1):
        """Supervised stepper-only SLEEP -> HOME direct MOVEJ.

        The path is NOT collision checked; first validate the trajectory at
        low speed with the arm supported and a hardware power cutoff.
        """
        self.require_idle()
        if not self.startup_sleep_confirmed or self.sleep_pose is None:
            raise ValueError("First CONFIRM STARTUP SLEEP at physical SLEEP")
        if any(m.current_pulses != CALIBRATED_SLEEP_PULSES[name]
               for name, m in self.motors.items()):
            raise ValueError("WAKE only starts at saved SLEEP counts; use RETURN HOME "
                             "for subsequent moves")
        return self.begin_movej({name: 0.0 for name in self.motors}, rpm)

    def restore_calibrated_sleep_at_verified_home(self, gripper, wrist_servo):
        """Load the PRE-EXISTING calibrated SLEEP constants; NEVER move hardware.

        Only valid after an operator physically re-established CAD HOME and
        the Pi has authorized this command. Pico validates the actual software
        HOME counts, limits, STOP/fault, and PWM readiness independently.
        Pico has NO encoders: operator must physically verify HOME.
        """
        self.require_idle()
        if self.fault:
            raise ValueError("Motion fault; restore CAD HOME before SLEEP reference")
        if self.sleep_pose is not None:
            raise ValueError("Runtime SLEEP already set; refusing to overwrite it")
        if set(CALIBRATED_SLEEP_PULSES) != set(self.motors):
            raise ValueError("Calibrated SLEEP joint names do not match motors")
        if set(CALIBRATED_WORKING_LIMITS) != set(self.motors):
            raise ValueError("Calibrated working limits incomplete")
        for name, m in self.motors.items():
            if (not m.homed or m.stopped or not m.config["enabled"]
                    or m.is_moving() or m.current_pulses != 0
                    or m.target_pulses != 0):
                raise ValueError("Joint not referenced and stationary at HOME: " + name)
            limits = CALIBRATED_WORKING_LIMITS[name]
            if (m.config["min_angle"], m.config["max_angle"]) != tuple(limits):
                raise ValueError("Working limits do not match calibration: " + name)
        for label, servo in (("wrist_servo", wrist_servo), ("gripper", gripper)):
            if (not servo.signal_on or servo.current_us is None
                    or servo.target_us is None or servo.current_us != servo.target_us):
                raise ValueError(label + " PWM must be enabled and settled")
        if wrist_servo.current_us != CALIBRATED_HOME_WRIST_SERVO_US:
            raise ValueError("Wrist servo must be at calibrated HOME neutral")
        if CALIBRATED_SLEEP_WRIST_SERVO_US is None or CALIBRATED_SLEEP_GRIPPER_US is None:
            raise ValueError("SLEEP servo calibration incomplete")
        # Do NOT issue servo commands, change motor counts, or call SET HOME.
        # This stores only the robot's known, pre-defined future parking target.
        self.sleep_pose = {
            "joint_pulses": dict(CALIBRATED_SLEEP_PULSES),
            "wrist_servo_us": int(CALIBRATED_SLEEP_WRIST_SERVO_US),
            "wrist_servo_angle_deg": float(WRIST_SERVO_HOME_ANGLE_DEG),
            "gripper_us": int(CALIBRATED_SLEEP_GRIPPER_US),
            "reference": "calibration_reloaded_after_operator_verified_home",
        }
        self.sleep_invalid_reason = None
        self.startup_sleep_confirmed = False
        self.last_result = "Calibrated SLEEP target restored from verified CAD HOME; NO MOTION"
        return self.sleep_status()

    def begin_return_sleep(self, gripper, wrist_servo, rpm_cap=None):
        """Return ONLY to the recorded SLEEP pulse coordinates.

        The target intentionally bypasses home/working limits. It must never
        expose an unrestricted raw-pulse command to the Pi/voice controller.
        """
        if self.sleep_pose is None:
            raise ValueError("SLEEP pose not set or invalidated; SET SLEEP ALL at the safe resting pose")
        self.require_idle()
        if self.fault:
            raise ValueError("Motion fault; reference unreliable; do not RETURN SLEEP")
        pose = self.sleep_pose
        if rpm_cap is not None and not (0 < rpm_cap <= MAX_JOINT_RPM):
            raise ValueError("RPM must be >0 and <=2")
        for name in self.motors:
            self.validate_manual_motion(name)
        # Preflight servo state before starting ANY stepper movement.
        if pose["wrist_servo_us"] is not None and not wrist_servo.signal_on:
            raise ValueError("Wrist servo PWM off; inspect and initialize before RETURN SLEEP")
        if pose["gripper_us"] is not None and not gripper.signal_on:
            raise ValueError("Gripper PWM off; inspect and initialize before RETURN SLEEP")
        target_pulses = dict(pose["joint_pulses"])
        result = self._begin_movej_pulses(target_pulses, rpm_cap, "RETURN SLEEP")
        if pose["wrist_servo_us"] is not None:
            wrist_servo.command_us(pose["wrist_servo_us"])
        if pose["gripper_us"] is not None:
            if pose["gripper_us"] == gripper.max_us:
                gripper.close()
            elif pose["gripper_us"] == gripper.min_us:
                gripper.open()
            else:
                gripper.command_us(pose["gripper_us"])
        return result

    def note_serial_write(self, byte_count, elapsed_ms):
        # Reporting only. A stalled UART/USB write is handled by the
        # service-time watchdog clock in update().
        self._last_serial_bytes = int(byte_count)
        self._last_serial_write_ms = max(0, int(elapsed_ms))
        self._max_serial_write_ms = max(self._max_serial_write_ms,
                                        self._last_serial_write_ms)

    def _io_diagnostics(self):
        return {
            "last_loop_gap_ms": self._last_loop_gap_ms,
            "max_loop_gap_ms": self._largest_loop_gap_ms,
            "long_loop_gap_count": self._long_loop_gaps,
            "last_serial_response_bytes": self._last_serial_bytes,
            "last_serial_write_ms": self._last_serial_write_ms,
            "max_serial_write_ms": self._max_serial_write_ms,
            "watchdog_clock": "bounded serviced-loop time",
        }

    def status(self):
        if self.active is None:
            return {"active": False, "mode": None, "last_result": self.last_result,
                    "fault": self.fault, "fault_details": self.last_fault_details,
                    "io": self._io_diagnostics()}
        op = self.active
        data = {"active": True, "mode": op["mode"], "phase": op["phase"],
                "last_result": self.last_result, "fault": self.fault,
                "io": self._io_diagnostics(),
                "serviced_elapsed_ms": max(0, self._service_elapsed_ms - op.get("service_started_ms", self._service_elapsed_ms))}
        if op["mode"] == "MOVEJ":
            data["elapsed_s"] = round(max(0, ticks_diff(ticks_ms(), op["start_ms"])) / 1000.0, 2)
            data["progress"] = {}
            for name in op["moving_joints"]:
                motor = self.motors[name]
                total = abs(op["target_counts"][name] - op["start_counts"][name])
                done = abs(motor.current_pulses - op["start_counts"][name])
                data["progress"][name] = {
                    "steps_done": done,
                    "steps_total": total,
                    "percent": round(min(100, 100.0 * done / total), 1) if total else 100.0,
                    "idle_step_ms": max(0, self._service_elapsed_ms - op["last_step_service_ms"][name]),
                    "wall_idle_step_ms": max(0, ticks_diff(ticks_ms(), op["last_step_ms"][name])),
                    "watchdog_ms": op["watchdogs_ms"][name],
                    "pio_pending_steps": getattr(motor, "_pio_pending_steps", 0),
                }
        if op["mode"] == "FIND":
            data["joint"] = op["joint"]
            if op["joint"] == "wrist_servo":
                data["origin_pulse_us"] = op["origin_pulse_us"]
            else:
                data["origin_angle"] = round(
                    pulses_to_degrees(op["joint"], op["origin_pulses"]), 3)
        elif op["mode"] == "MOVEJ":
            data["operation"] = op.get("operation", "MOVEJ")
            data["estimated_duration_s"] = round(op["duration_s"], 2)
            data["planned_rpm"] = {n: round(r, 6) for n, r in op["planned_rpm"].items()}
            data["targets"] = op["targets"]
        return data

    def clear_fault_after_rehome(self):
        # A fault does NOT magically clear with RESET_STOP. Every affected
        # joint must be manually returned to a known reference first.
        if all(m.homed for m in self.motors.values()):
            self.fault = None

    def _fault_stop(self, description, details=None):
        # Do not automatically retry, reverse, or RETURN HOME after a stall:
        # step counts may no longer represent the physical robot position.
        self.cancel(description)
        self.clear_sleep("Motion fault invalidated SLEEP reference")
        self.fault = description
        self.last_fault_details = details
        for motor in self.motors.values():
            motor.stop()
            motor.homed = False
            motor.config["min_angle"] = None
            motor.config["max_angle"] = None

    def require_idle(self):
        if self.active is not None:
            raise ValueError(self.active["mode"] + " in progress; wait or STOP")
        if any(m.is_moving() for m in self.motors.values()):
            raise ValueError("Joint still moving; wait for completion or STOP")

    def validate_target(self, name, angle):
        motor = self.motors[name]
        self.validate_manual_motion(name)
        if not motor.homed:
            raise ValueError(name + " has no reference; place at home and SET HOME")
        if not angle_within_limits(name, angle):
            raise ValueError(name + " target outside configured LIMIT")

    def validate_manual_motion(self, name):
        m = self.motors[name]
        if not HARDWARE_MOTION_ENABLED:
            raise ValueError("Hardware motion locked")
        if m.stopped:
            raise ValueError(name + " STOP active; RESET_STOP first")
        if not m.config["enabled"]:
            raise ValueError(name + " disabled")

    def cancel(self, reason="STOP interrupted operation"):
        if self.active is not None:
            for name, rpm in self.active.get("saved_speeds", {}).items():
                self.motors[name].set_speed(rpm)
            self.last_result = reason
            self.active = None

    def _finish(self, description):
        self.cancel(description)

    def begin_find(self, name, rpm=None):
        self.require_idle()
        if name == "wrist_servo":
            servo = self.wrist_servo
            if servo is None:
                raise ValueError("No wrist servo configured")
            if not servo.signal_on or servo.current_us is None:
                raise ValueError("Command WRIST_SERVO HOME first; servo position is unknown")
            if servo.current_us != servo.target_us:
                raise ValueError("Wait until wrist servo pulse setpoint reaches its target")
            original_us = servo.current_us
            original_angle = servo.get_command_angle()
            if original_angle + JOG_DEGREES > 180.0:
                raise ValueError("Wrist servo cannot FIND +5 beyond 180 degrees")
            servo.command_angle(original_angle + JOG_DEGREES)
            self.active = {"mode": "FIND", "phase": "outward",
                           "joint": name, "origin_pulse_us": original_us,
                           "saved_speeds": {}}
        else:
            if name not in self.motors:
                raise ValueError("Unknown joint")
            self.validate_manual_motion(name)
            if rpm is not None and not 0 < rpm <= MAX_JOINT_RPM:
                raise ValueError("RPM must be >0 and <=2")
            m = self.motors[name]
            origin = m.current_pulses
            saved = m.rpm
            if rpm is not None:
                m.set_speed(rpm)
            if not m.jog(JOG_DEGREES):
                m.set_speed(saved)
                raise ValueError("FIND motion rejected")
            self.active = {"mode": "FIND", "phase": "outward", "joint": name,
                           "origin_pulses": origin, "saved_speeds": {name: saved}}
        self.last_result = "FIND accepted; physical movement not verified"
        return self.status()

    def begin_movej(self, angles, rpm_cap=None):
        # Ordinary MOVEJ MUST respect manual HOME and working software LIMITS.
        self.require_idle()
        if set(angles) != set(JOINTS):
            raise ValueError("MOVEJ requires BASE SHOULDER ELBOW WRIST")
        for name in self.motors:
            self.validate_target(name, angles[name])
        targets = {name: degrees_to_pulses(name, angles[name]) for name in self.motors}
        return self._begin_movej_pulses(targets, rpm_cap, "MOVEJ")

    def _begin_movej_pulses(self, target_pulses, rpm_cap, operation):
        """Private pulse-target planner: called only after caller's validation.

        Normal MOVEJ validates HOME+LIMIT above. RETURN SLEEP validates that
        targets exactly equal the saved operator-confirmed parking pose.
        """
        self.require_idle()
        if set(target_pulses) != set(self.motors):
            raise ValueError("Internal pose must include all four stepper axes")
        if rpm_cap is not None and not (0 < rpm_cap <= MAX_JOINT_RPM):
            raise ValueError("RPM must be >0 and <=2")
        saved = {name: m.rpm for name, m in self.motors.items()}
        duration = 0.0
        for name, m in self.motors.items():
            self.validate_manual_motion(name)
            distance = abs(target_pulses[name] - m.current_pulses)
            if not distance:
                continue
            a = m.accel_pps2()
            speed = (rpm_cap if rpm_cap is not None else m.rpm) * m.pulses_per_joint_rev() / 60.0
            ramp_distance = speed * speed / a
            # Time with symmetric speed ramps; triangular for short moves.
            if distance >= ramp_distance:
                axis_time = distance / speed + speed / a
            else:
                axis_time = 2.0 * math.sqrt(distance / a)
            duration = max(duration, axis_time)
        if duration == 0:
            self.last_result = operation + ": already at software target counts"
            return self.status()
        speeds = {}
        for name, m in self.motors.items():
            distance = abs(target_pulses[name] - m.current_pulses)
            if not distance:
                continue
            a = m.accel_pps2()
            discriminant = duration * duration - 4.0 * distance / a
            # Solve T = distance/v + v/a; smaller root is achievable cruise cap.
            if discriminant < 0 and discriminant > -0.001:
                discriminant = 0
            if discriminant < 0:
                raise ValueError("MOVEJ acceleration timing inconsistent")
            v = 2.0 * distance / (duration + math.sqrt(discriminant))
            rpm = v * 60.0 / m.pulses_per_joint_rev()
            max_rpm = rpm_cap if rpm_cap is not None else m.rpm
            rpm = min(max_rpm, rpm)
            if rpm <= 0 or 500000.0 / v > 30_000_000:
                raise ValueError("MOVEJ axis {} too slow; split move".format(name))
            speeds[name] = rpm
        for name, rpm in speeds.items():
            if not self.motors[name].set_speed(rpm):
                raise ValueError("MOVEJ RPM invalid")
        try:
            for name, m in self.motors.items():
                if name in speeds and not m._assign_target(target_pulses[name]):
                    raise ValueError(operation + " target rejected")
        except Exception:
            for n, other in self.motors.items():
                other.stop()
                other.set_speed(saved[n])
            raise
        start = ticks_ms()
        moving_joints = list(speeds)
        # Watchdog starts after command acceptance, and updates on *each*
        # completed STEP pulse for each moving axis. Allow slower requests
        # more time for their expected pulse period, avoiding false trips.
        watchdogs = {
            name: max(MOVEJ_WATCHDOG_MIN_MS, int(MOVEJ_WATCHDOG_PERIOD_FACTOR_MS / max(0.001, self.motors[name].speed_pps())))
            for name in moving_joints
        }
        self.active = {"mode": "MOVEJ", "phase": "moving",
                       "operation": operation,
                       "start_ms": start,
                       "service_started_ms": self._service_elapsed_ms,
                       "moving_joints": moving_joints,
                       "start_counts": {name: m.current_pulses for name, m in self.motors.items()},
                       "target_counts": target_pulses,
                       "last_counts": {name: m.current_pulses for name, m in self.motors.items()},
                       "last_step_ms": {name: start for name in moving_joints},
                       "last_step_service_ms": {name: self._service_elapsed_ms for name in moving_joints},
                       "watchdogs_ms": watchdogs,
                       "saved_speeds": saved, "planned_rpm": speeds,
                       "duration_s": duration,
                       "targets": {name: round(pulses_to_degrees(name, pulses), 3)
                                   for name, pulses in target_pulses.items()}}
        self.last_result = operation + " accepted; physical movement not verified"
        return self.status()

    def update(self):
        # Use *time in which our loop is being serviced* for progress detection.
        # A multi-second synchronous JSON/USB write cannot produce motor.update()
        # calls; counting it as motor inactivity caused spurious MOVEJ faults.
        now_ms = ticks_ms()
        gap = max(0, ticks_diff(now_ms, self._last_service_tick_ms))
        self._last_service_tick_ms = now_ms
        self._last_loop_gap_ms = gap
        if gap > self._largest_loop_gap_ms:
            self._largest_loop_gap_ms = gap
        if gap >= LOOP_PAUSE_REPORT_MS:
            self._long_loop_gaps += 1
        self._service_elapsed_ms += min(gap, LOOP_WATCHDOG_GAP_CAP_MS)
        if self.active is None:
            return
        op = self.active
        if op["mode"] == "MOVEJ":
            now = ticks_ms()
            stalled = []
            for name in op["moving_joints"]:
                motor = self.motors[name]
                if not motor.is_moving():
                    continue
                if motor.current_pulses != op["last_counts"][name]:
                    op["last_counts"][name] = motor.current_pulses
                    op["last_step_ms"][name] = now
                    op["last_step_service_ms"][name] = self._service_elapsed_ms
                elif (self._service_elapsed_ms - op["last_step_service_ms"][name]
                      > op["watchdogs_ms"][name]):
                    stalled.append(name)
            if stalled:
                details = {
                    "cause": "no commanded STEP completion during serviced loop time",
                    "axes": {},
                    "io": self._io_diagnostics(),
                    "wall_elapsed_ms": max(0, ticks_diff(now, op["start_ms"])),
                    "serviced_elapsed_ms": self._service_elapsed_ms - op["service_started_ms"],
                }
                for name in stalled:
                    motor = self.motors[name]
                    details["axes"][name] = {
                        "steps_done": abs(motor.current_pulses - op["start_counts"][name]),
                        "steps_total": abs(op["target_counts"][name] - op["start_counts"][name]),
                        "last_completed_step_age_ms": max(0, ticks_diff(now, motor.last_completed_step_ms)),
                        "stalled_service_ms": self._service_elapsed_ms - op["last_step_service_ms"][name],
                        "pio_pending_steps": getattr(motor, "_pio_pending_steps", 0),
                        "step_high": motor.step_high,
                    }
                self._fault_stop("MOVEJ watchdog: no completed steps on " +
                                 ", ".join(stalled) +
                                 "; STOP applied and manual rehome required", details)
                return
            if all(not m.is_moving() for m in self.motors.values()):
                self._finish(op.get("operation", "MOVEJ") + " target counts reached (unverified)")
            return
        if op["mode"] == "FIND":
            if op["joint"] == "wrist_servo":
                servo = self.wrist_servo
                if not servo.signal_on:
                    self.cancel("FIND servo PWM interrupted")
                    return
                if servo.current_us != servo.target_us:
                    return
                if op["phase"] == "outward":
                    servo.command_us(op["origin_pulse_us"])
                    op["phase"] = "return"
                else:
                    self._finish("FIND wrist servo setpoint returned (unverified)")
                return
            m = self.motors[op["joint"]]
            if m.is_moving():
                return
            if op["phase"] == "outward":
                # Return to exact original pulse count (avoid roundtrip drift).
                self.validate_manual_motion(op["joint"])
                if not m._assign_target(op["origin_pulses"]):
                    self.cancel("FIND return failed; STOP and inspect")
                    m.stop()
                    return
                op["phase"] = "return"
            else:
                self._finish("FIND outward/return pulse counts reached (unverified)")
