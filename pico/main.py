"""VORA Pico 2 command server - VORA Motion 4.6.

At physically known SLEEP, CONFIRM STARTUP applies calibrated servo setpoints,
loads the open-loop reference and starts a coordinated low-speed move to HOME.
The older CONFIRM STARTUP SLEEP + WAKE sequence remains for diagnosis.
JOG/FIND still bypass working-angle limits and operate before homing.
No joint sensors, limit switches, hardware E-stop, or driver power switching.
"""
import json
import math
import select
import sys
from time import sleep_us, ticks_ms, ticks_diff

from joint_config import (
    JOINTS, JOINT_ORDER, JOG_DEGREES, HARDWARE_MOTION_ENABLED, MAX_JOINT_RPM,
    set_joint_limits, angle_within_limits,
    CALIBRATION_PROFILE_VERSION, CALIBRATED_SLEEP_PULSES,
    CALIBRATED_WORKING_LIMITS, CALIBRATED_SLEEP_WRIST_SERVO_US,
    CALIBRATED_SLEEP_GRIPPER_US, CALIBRATED_HOME_WRIST_SERVO_US,
    CALIBRATED_HOME_GRIPPER_US, DEFAULT_STARTUP_WAKE_RPM, STARTUP_INIT_SERVOS,
    MAX_COMMAND_CHARS, MAIN_LOOP_IDLE_US, WRIST_SERVO_TRAVEL_DEG,
    WRIST_SERVO_HOME_ANGLE_DEG,
    MAX_JOINT_ACCEL_RPM_S, DEFAULT_RETURN_SLEEP_RPM,
    STEPPER_PULSE_BACKEND,
)
from motor_controller import Motor
from motion_coordinator import MotionCoordinator
from gripper_controller import Gripper
from wrist_servo_controller import WristRotation

PROTOCOL = "VORA/1"
VERSION = "VORA Motion 4.6"


def number(value):
    try:
        result = float(value)
    except (ValueError, TypeError, OverflowError):
        raise ValueError("Expected a numeric value")
    if math.isnan(result) or math.isinf(result):
        raise ValueError("Non-finite numeric value")
    return result


def valid_rpm(text):
    rpm = number(text)
    if not (0 < rpm <= MAX_JOINT_RPM):
        raise ValueError("Joint RPM must be >0 and <=2")
    return rpm


def motor_status(motor):
    return {
        "angle": round(motor.get_angle(), 3),
        "current_pulses": motor.current_pulses,
        "target_pulses": motor.target_pulses,
        "step_high": motor.step_high,
        "pulse_backend": motor.pulse_backend,
        "pio_pending_steps": motor._pio_pending_steps,
        "completed_steps_since_boot": motor.completed_step_events,
        "last_step_age_ms": max(0, ticks_diff(ticks_ms(), motor.last_completed_step_ms)),
        "target": round(motor.get_target_angle(), 3),
        "rpm": motor.rpm,
        "enabled": bool(motor.config["enabled"]),
        "enable_pin": motor.config.get("enable_pin"),
        "invert_dir": bool(motor.config.get("invert_dir", False)),
        "stopped": bool(motor.stopped),
        "moving": bool(HARDWARE_MOTION_ENABLED and motor.config["enabled"]
                       and not motor.stopped and motor.is_moving()),
        "homed": bool(motor.homed),
        "home_method": motor.reference_method if motor.homed else None,
        "position_verified": False,
        "limits": [motor.config["min_angle"], motor.config["max_angle"]],
        "rpm_limit": MAX_JOINT_RPM,
        "accel_rpm_per_s": motor.accel_rpm_s,
        "coordinate_reference": "manual_home" if motor.homed else "arbitrary_power_on",
        "outside_limits": bool(motor.homed and motor.config["min_angle"] is not None and
                               not angle_within_limits(motor.name, motor.get_angle())),
    }


def _servo_cmd(parts, servo):
    if len(parts) == 2 and parts[1] == "STATUS":
        return {"message": "Servo status", "data": servo.status()}
    if len(parts) == 2 and parts[1] == "SIGNAL_OFF":
        servo.stop_signal()
        return {"message": "Servo PWM disabled", "data": servo.status()}
    if len(parts) == 2 and parts[1] == "HOME":
        servo.home()
        return {"message": "Servo home pulse accepted", "data": servo.status()}
    if len(parts) != 3:
        raise ValueError("Usage: SERVO STATUS|HOME|SIGNAL_OFF|US value|ANGLE deg|SPEED us/s|ACCEL us/s2")
    value = number(parts[2])
    if parts[1] == "US":
        servo.command_us(value)
        return {"message": "Servo pulse target accepted", "data": servo.status()}
    if parts[1] == "SPEED":
        servo.set_speed(value)
        return {"message": "Servo setpoint slew updated", "data": servo.status()}
    if parts[1] == "ACCEL":
        servo.set_acceleration(value)
        return {"message": "Servo setpoint acceleration updated", "data": servo.status()}
    if parts[1] == "ANGLE" and hasattr(servo, "command_angle"):
        servo.command_angle(value)
        return {"message": "Wrist servo angle accepted", "data": servo.status()}
    raise ValueError("Unknown servo command")


def _require_joint(parts, motors):
    if len(parts) < 2 or parts[1].lower() not in motors:
        raise ValueError("Unknown/missing joint (BASE/SHOULDER/ELBOW/WRIST)")
    return parts[1].lower(), motors[parts[1].lower()]


def process_command(command, motors, gripper, wrist_servo, planner):
    parts = command.strip().upper().split()
    if not parts:
        raise ValueError("Empty command")
    action = parts[0]

    if parts == ["PING"]:
        return {"message": "PONG", "protocol": PROTOCOL,
                "version": VERSION, "uptime_ms": ticks_ms()}
    if parts == ["CAPABILITIES"]:
        return {"message": "Commands", "data": {
            "stepper_axes": list(JOINT_ORDER), "servo_axes": ["gripper", "wrist_servo"],
            "move_optional_rpm": True, "speed_all": True,
            "default_stepper_enabled": True, "manual_set_home_required": True,
            "set_home": True, "jog_degrees": JOG_DEGREES,
            "find_nonblocking": True, "movej_approximate_sync": True,
            "movej_order": list(JOINT_ORDER),
            "wrist_angle_range_deg": [0, WRIST_SERVO_TRAVEL_DEG],
            "wrist_home_angle_deg": WRIST_SERVO_HOME_ANGLE_DEG,
            "jog_requires_home": False, "jog_ignores_software_limits": True,
            "find_wrist_servo": True, "return_home": True,
            "set_home_all_centers_wrist_and_closes_gripper": True,
            "sleep_pose": True,
            "sleep_before_home": True, "sleep_outside_work_limits": True,
            "sleep_survives_rehoming": True,
            "sleep_servo_capture_optional": True,
            "calibrated_startup": True,
            "calibrated_startup_commands": ["CALIBRATION STATUS", "CONFIRM STARTUP [RPM]",
                                            "CONFIRM STARTUP SLEEP", "WAKE [RPM]"],
            "confirm_startup_auto_wake": True,
            "sleep_commands": ["SET SLEEP ALL", "SLEEP STATUS", "RETURN SLEEP ALL [RPM]", "CLEAR SLEEP"],
            "stepper_acceleration": True, "servo_setpoint_acceleration": True,
            "stepper_position_feedback": False, "servo_position_feedback": False,
            "pulse_backend": STEPPER_PULSE_BACKEND,
            "watchdog_clock": "bounded serviced-loop time",
            "return_sleep_default_rpm": DEFAULT_RETURN_SLEEP_RPM,
        }}
    if parts == ["STATUS"]:
        return {"message": "Controller status", "data": {
            "joints": {name: motor_status(m) for name, m in motors.items()},
            "motion": planner.status(),
            "sleep": planner.sleep_status(),
            "calibration": planner.calibration_status(),
            "gripper": gripper.status(), "wrist_servo": wrist_servo.status(),
            "hardware_motion_enabled": bool(HARDWARE_MOTION_ENABLED),
        }}
    if parts == ["CALIBRATION", "STATUS"]:
        return {"message": "Measured SLEEP/HOME calibration (operator reference required)",
                "data": planner.calibration_status()}
    if len(parts) in (2, 3) and parts[:2] == ["CONFIRM", "STARTUP"] and (len(parts) == 2 or parts[2] != "SLEEP"):
        # Deliberately operator-only. No voice-triggered startup. This command
        # presumes a confirmed physical SLEEP pose and clear transition path.
        rpm = valid_rpm(parts[2]) if len(parts) == 3 else DEFAULT_STARTUP_WAKE_RPM
        if STARTUP_INIT_SERVOS:
            if (CALIBRATED_SLEEP_WRIST_SERVO_US is None or
                    CALIBRATED_SLEEP_GRIPPER_US is None):
                raise ValueError("Configure both physical SLEEP servo setpoints first")
            if not wrist_servo.min_us <= CALIBRATED_SLEEP_WRIST_SERVO_US <= wrist_servo.max_us:
                raise ValueError("Invalid wrist SLEEP PWM calibration")
            if not gripper.min_us <= CALIBRATED_SLEEP_GRIPPER_US <= gripper.max_us:
                raise ValueError("Invalid gripper SLEEP PWM calibration")
        planner.confirm_calibrated_sleep()  # validates virgin startup + loads reference
        # Servo positions are confirmed mechanically, NOT sensed. Initial PWM
        # writes are immediate; safe only when already at SLEEP servo setpoints.
        if STARTUP_INIT_SERVOS:
            wrist_servo.command_us(CALIBRATED_SLEEP_WRIST_SERVO_US)
            if CALIBRATED_SLEEP_GRIPPER_US == gripper.max_us:
                gripper.close()
            else:
                gripper.command_us(CALIBRATED_SLEEP_GRIPPER_US)
        planner.begin_calibrated_wake(rpm)
        if planner.active is not None and planner.active["mode"] == "MOVEJ":
            planner.active["operation"] = "STARTUP WAKE"
        return {"message": "STARTUP confirmed; HOME motion started. " +
                           ("Servo PWM setpoints initialized; " if STARTUP_INIT_SERVOS
                            else "Servo initialization disabled by configuration; ") +
                           "physical arrival not verified.",
                "data": {"motion": planner.status(),
                         "calibration": planner.calibration_status(),
                         "sleep": planner.sleep_status(),
                         "wrist_servo": wrist_servo.status(),
                         "gripper": gripper.status()}}
    if parts == ["CONFIRM", "STARTUP", "SLEEP"]:
        state = planner.confirm_calibrated_sleep()
        return {"message": "Operator-confirmed SLEEP reference loaded; NO MOVEMENT. "
                           "Working limits set; physical location NOT sensor-verified.",
                "data": {"calibration": state, "sleep": planner.sleep_status()}}
    if action == "WAKE" and len(parts) in (1, 2):
        rpm = valid_rpm(parts[1]) if len(parts) == 2 else DEFAULT_STARTUP_WAKE_RPM
        result = planner.begin_calibrated_wake(rpm)
        return {"message": "WAKE stepper HOME targets accepted. Servos unchanged; "
                           "confirm clear path and monitor motion.", "data": result}
    if parts == ["MOTION", "STATUS"]:
        return {"message": "Motion routine status", "data": planner.status()}
    if parts == ["SLEEP", "STATUS"]:
        return {"message": "Recorded SLEEP pose", "data": planner.sleep_status()}
    if parts == ["CONFIRM", "CAD", "HOME", "LOAD", "CALIBRATED", "SLEEP"]:
        saved = planner.restore_calibrated_sleep_at_verified_home(gripper, wrist_servo)
        return {"message": "Calibrated SLEEP target reloaded after verified CAD HOME; NO MOVEMENT. "
                           "Open-loop pose was confirmed by an operator, not sensors.",
                "data": {"sleep": saved}}
    if parts == ["CLEAR", "SLEEP"]:
        planner.require_idle()
        planner.clear_sleep()
        return {"message": "SLEEP pose cleared", "data": planner.sleep_status()}
    if parts == ["STOP"]:
        interrupted_motion = any(m.is_moving() for m in motors.values())
        planner.cancel("STOP interrupted routine")
        # PWM is disabled by STOP, and an open-loop pose cannot be guaranteed.
        planner.clear_sleep("STOP invalidated SLEEP pose; re-reference before saving")
        for m in motors.values():
            m.stop()
            if interrupted_motion:
                m.homed = False
                m.config["min_angle"] = None
                m.config["max_angle"] = None
        if interrupted_motion:
            planner.fault = "STOP interrupted movement; physically re-establish home"
        gripper.stop_signal()
        wrist_servo.stop_signal()
        return {"message": "Software STOP active; power is NOT removed. "
                           + ("Home/limits cleared: rehome required." if interrupted_motion
                              else "No active joint motion detected.")}
    if parts == ["RESET_STOP"]:
        planner.require_idle()
        for m in motors.values():
            m.reset_stop()
        return {"message": "STOP flags cleared; positions remain unverified"}

    if parts in (["OPEN", "GRIPPER"], ["GRIPPER", "OPEN"]):
        gripper.open()
        return {"message": "Gripper OPEN pulse accepted", "data": gripper.status()}
    if parts in (["CLOSE", "GRIPPER"], ["GRIPPER", "CLOSE"]):
        gripper.close()
        return {"message": "Gripper CLOSED pulse accepted", "data": gripper.status()}
    if parts in (["CENTER", "GRIPPER"], ["GRIPPER", "CENTER"]):
        gripper.center()
        return {"message": "Gripper CENTER pulse accepted", "data": gripper.status()}
    if action == "GRIPPER":
        return _servo_cmd(parts, gripper)
    if action == "WRIST_SERVO":
        if (planner.active is not None and planner.active["mode"] == "FIND" and
                planner.active["joint"] == "wrist_servo" and
                parts != ["WRIST_SERVO", "STATUS"]):
            raise ValueError("Wrist servo FIND in progress; wait or STOP")
        return _servo_cmd(parts, wrist_servo)

    if action == "SET" and parts in (["SET", "SLEEP"], ["SET", "SLEEP", "ALL"]):
        saved = planner.capture_sleep(gripper, wrist_servo)
        return {"message": "SLEEP parking pose captured (HOME/LIMIT not required; unverified)",
                "data": saved}

    if action == "SET":
        if len(parts) != 3 or parts[1] != "HOME" or (parts[2] != "ALL" and parts[2].lower() not in motors):
            raise ValueError("Usage: SET HOME ALL|BASE|SHOULDER|ELBOW|WRIST")
        planner.require_idle()
        planner.startup_sleep_confirmed = False
        names = list(motors) if parts[2] == "ALL" else [parts[2].lower()]
        # SET HOME changes only the SOFTWARE origin. Translate previously
        # captured SLEEP counts to preserve their physical target position.
        for name in names:
            old_origin = motors[name].current_pulses
            motors[name].set_home()
            planner.shift_sleep_reference(name, old_origin)
        planner.clear_fault_after_rehome()
        if parts[2] == "ALL":
            # No stepper motion occurs. These two servo setpoints may
            # physically move their actuators; first command has no ramp.
            wrist_servo.home()
            gripper.close()
        return {"message": ("Manual software HOME set; wrist servo centered and gripper "
                            "CLOSE commanded; previous stepper limits cleared. "
                            if parts[2] == "ALL" else
                            "Manual software HOME set; previous stepper limits cleared. ")
                           + "Physical position NOT verified by sensors.",
                "data": {"joints": {name: motor_status(motors[name]) for name in names},
                         "wrist_servo": wrist_servo.status() if parts[2] == "ALL" else None,
                         "gripper": gripper.status() if parts[2] == "ALL" else None,
                         "sleep": planner.sleep_status()}}

    if action == "RETURN" and len(parts) >= 2 and parts[1] == "SLEEP":
        # Alias RETURN SLEEP, or RETURN SLEEP ALL [MAX_RPM].
        if len(parts) == 2:
            rpm = DEFAULT_RETURN_SLEEP_RPM
        elif len(parts) in (3, 4) and parts[2] == "ALL":
            rpm = valid_rpm(parts[3]) if len(parts) == 4 else DEFAULT_RETURN_SLEEP_RPM
        else:
            raise ValueError("Usage: RETURN SLEEP [or RETURN SLEEP ALL [MAX_RPM]]")
        state = planner.begin_return_sleep(gripper, wrist_servo, rpm)
        return {"message": "RETURN SLEEP accepted; exact saved parking pose bypasses "
                           "working limits (physical arrival unverified)",
                "data": {"motion": state, "sleep": planner.sleep_status(),
                         "wrist_servo": wrist_servo.status(), "gripper": gripper.status()}}

    if action == "RETURN":
        if len(parts) not in (3, 4) or parts[1] != "HOME":
            raise ValueError("Usage: RETURN HOME ALL|JOINT|WRIST_SERVO [RPM]")
        which = parts[2].lower()
        if which == "wrist_servo":
            if len(parts) != 3:
                raise ValueError("WRIST_SERVO return home takes no RPM")
            if planner.active is not None:
                raise ValueError("Wait for active FIND/MOVEJ or STOP")
            wrist_servo.home()
            return {"message": "Wrist servo center/home (90 deg) accepted",
                    "data": wrist_servo.status()}
        rpm = valid_rpm(parts[3]) if len(parts) == 4 else None
        if which == "all":
            # Validate all four axes before starting. Gripper is not moved.
            state = planner.begin_movej({n: 0.0 for n in JOINT_ORDER}, rpm)
            wrist_servo.home()
            return {"message": "Stepper return-home MOVEJ and wrist servo center accepted; "
                               "gripper unchanged", "data": state}
        if which not in motors:
            raise ValueError("Unknown RETURN HOME joint")
        planner.require_idle()
        planner.validate_target(which, 0.0)
        motor = motors[which]
        if rpm is not None:
            motor.set_speed(rpm)
        if not motor.move_to(0.0):
            raise ValueError("Return home rejected")
        return {"message": which + " returning to manual home target (unverified)",
                "data": motor_status(motor)}

    if action == "MOVEJ":
        if len(parts) not in (5, 6):
            raise ValueError("Usage: MOVEJ BASE_deg SHOULDER_deg ELBOW_deg WRIST_deg [MAX_RPM]")
        # Explicit order. Never derive positional command mapping from JOINTS.
        angles = {name: number(parts[index+1])
                  for index, name in enumerate(JOINT_ORDER)}
        cap = valid_rpm(parts[5]) if len(parts) == 6 else None
        state = planner.begin_movej(angles, cap)
        return {"message": "MOVEJ accepted; estimated coordinated timing, not physical arrival",
                "data": state}

    if action not in ("LIMIT", "ENABLE", "DISABLE", "MOVE", "RELATIVE",
                      "SPEED", "ACCEL", "JOG", "FIND"):
        raise ValueError("Unknown command: " + command.strip())

    if action == "ACCEL" and len(parts) == 3 and parts[1] == "ALL":
        acceleration = number(parts[2])
        if planner.active is not None:
            raise ValueError("Wait for active FIND/MOVEJ or STOP")
        if not all(m.set_acceleration(acceleration) for m in motors.values()):
            raise ValueError("Acceleration must be >0 and <= {} joint RPM/s".format(MAX_JOINT_ACCEL_RPM_S))
        return {"message": "All stepper accelerations updated", "data": {
            n: motor_status(m) for n, m in motors.items()}}

    if action == "SPEED" and len(parts) == 3 and parts[1] == "ALL":
        rpm = valid_rpm(parts[2])
        if planner.active is not None:
            raise ValueError("Wait for active FIND/MOVEJ or STOP")
        for m in motors.values():
            m.set_speed(rpm)
        return {"message": "All joint speeds updated", "data": {
            name: motor_status(m) for name, m in motors.items()}}

    if action in ("ENABLE", "DISABLE") and len(parts) == 2 and parts[1] == "ALL":
        planner.require_idle()
        if action == "ENABLE":
            if not HARDWARE_MOTION_ENABLED:
                raise ValueError("Hardware motion locked")
            if any(m.stopped for m in motors.values()):
                raise ValueError("STOP active; RESET_STOP first")
        for m in motors.values():
            m.set_enabled(action == "ENABLE")
        return {"message": "All joints " + ("enabled" if action == "ENABLE" else "disabled"),
                "data": {name: motor_status(m) for name, m in motors.items()}}

    if action == "FIND" and len(parts) == 2 and parts[1] == "WRIST_SERVO":
        return {"message": "Wrist servo FIND +5/-5 accepted", "data":
                planner.begin_find("wrist_servo")}

    name, motor = _require_joint(parts, motors)
    if action == "LIMIT":
        if len(parts) != 4:
            raise ValueError("Usage: LIMIT JOINT MIN MAX (relative to SET HOME)")
        planner.require_idle()
        if not motor.homed:
            raise ValueError("SET HOME " + name.upper() + " first")
        minimum, maximum = number(parts[2]), number(parts[3])
        if minimum >= maximum or minimum > 0 or maximum < 0:
            raise ValueError("Limits must increase and include home angle zero")
        if not minimum <= motor.get_angle() <= maximum:
            raise ValueError("Reported position outside new limits")
        if not minimum <= motor.get_target_angle() <= maximum:
            raise ValueError("Active target outside new limits")
        set_joint_limits(name, minimum, maximum)
        return {"message": name + " limits set relative to home",
                "data": motor_status(motor)}

    if action in ("ENABLE", "DISABLE"):
        if len(parts) != 2:
            raise ValueError("Usage: " + action + " JOINT")
        planner.require_idle()
        if action == "DISABLE":
            motor.set_enabled(False)
            return {"message": name + " disabled; STOP flag active",
                    "data": motor_status(motor)}
        if not HARDWARE_MOTION_ENABLED:
            raise ValueError("Hardware motion locked")
        if motor.stopped:
            raise ValueError("STOP active; RESET_STOP first")
        motor.set_enabled(True)
        return {"message": name + " enabled", "data": motor_status(motor)}

    if action == "ACCEL":
        if len(parts) != 3:
            raise ValueError("Usage: ACCEL JOINT RPM_PER_SECOND")
        if planner.active is not None:
            raise ValueError("Wait for active FIND/MOVEJ or STOP")
        if not motor.set_acceleration(number(parts[2])):
            raise ValueError("Acceleration must be >0 and <= {} joint RPM/s".format(MAX_JOINT_ACCEL_RPM_S))
        return {"message": name + " acceleration updated", "data": motor_status(motor)}

    if action == "SPEED":
        if len(parts) != 3:
            raise ValueError("Usage: SPEED JOINT RPM")
        if planner.active is not None:
            raise ValueError("Wait for active FIND/MOVEJ or STOP")
        motor.set_speed(valid_rpm(parts[2]))
        return {"message": name + " RPM updated", "data": motor_status(motor)}

    if action == "FIND":
        if len(parts) not in (2, 3):
            raise ValueError("Usage: FIND JOINT [RPM] | FIND WRIST_SERVO")
        rpm = valid_rpm(parts[2]) if len(parts) == 3 else None
        return {"message": "FIND sequence accepted; +5 then -5 without blocking serial",
                "data": planner.begin_find(name, rpm)}

    if action == "JOG":
        if len(parts) not in (3, 4) or parts[2] not in ("+", "-"):
            raise ValueError("Usage: JOG JOINT +|- [RPM] (5 degree increment)")
        rpm = valid_rpm(parts[3]) if len(parts) == 4 else None
        planner.require_idle()
        delta = JOG_DEGREES if parts[2] == "+" else -JOG_DEGREES
        planner.validate_manual_motion(name)  # intentionally no HOME / LIMIT test
        if rpm is not None:
            motor.set_speed(rpm)
        if not motor.jog(delta):
            raise ValueError("JOG rejected; check STOP and software enable")
        return {"message": name + " JOG accepted (ignores LIMIT; physical motion unverified)",
                "data": motor_status(motor)}

    if len(parts) not in (3, 4):
        raise ValueError("Usage: MOVE|RELATIVE JOINT DEGREES [RPM]")
    if planner.active is not None:
        raise ValueError("FIND/MOVEJ in progress; wait or STOP")
    angle = number(parts[2])
    rpm_override = valid_rpm(parts[3]) if len(parts) == 4 else None
    if action == "RELATIVE":
        angle += motor.get_target_angle()
    planner.validate_target(name, angle)
    if rpm_override is not None:
        motor.set_speed(rpm_override)
    if not motor.move_to(angle):
        raise ValueError("Motor target rejected")
    return {"message": name + " target accepted (not physically completed)",
            "data": motor_status(motor)}


def handle_line(line, motors, gripper, wrist_servo, planner):
    request_id = None
    session = None
    try:
        stripped = line.strip()
        if stripped.startswith("{"):
            request = json.loads(stripped)
            if not isinstance(request, dict):
                raise ValueError("Request must be a JSON object")
            request_id, session = request.get("id"), request.get("session")
            command = request.get("cmd")
            if not isinstance(command, str):
                raise ValueError("Missing string cmd")
        else:
            command = stripped
        result = process_command(command, motors, gripper, wrist_servo, planner)
        response = {"id": request_id, "session": session, "ok": True}
        response.update(result)
    except Exception as error:
        response = {"id": request_id, "session": session,
                    "ok": False, "message": str(error)}
    # Large, synchronous USB replies can pause this single-threaded loop.
    # Motion-START acknowledgments remain short; query MOTION STATUS or STATUS
    # afterward for details. Never retransmit motion on a lost ACK.
    if (response.get("ok") and planner.active is not None and
            command.strip().upper().startswith(("MOVEJ ", "RETURN SLEEP",
                "RETURN HOME ALL", "CONFIRM STARTUP", "WAKE"))):
        operation = planner.active
        response["data"] = {
            "active": True,
            "operation": operation.get("operation", operation["mode"]),
            "targets": operation.get("targets"),
            "estimated_duration_s": round(operation.get("duration_s", 0), 2),
            "status_command": "MOTION STATUS",
        }
    frame = "VORA:" + json.dumps(response, separators=(",", ":"))
    sent_at = ticks_ms()
    print(frame)
    planner.note_serial_write(len(frame) + 1,
                              max(0, ticks_diff(ticks_ms(), sent_at)))


def main():
    motors = {name: Motor(name) for name in JOINTS}
    gripper = Gripper()
    wrist_servo = WristRotation()
    planner = MotionCoordinator(motors, wrist_servo)
    poller = select.poll()
    poller.register(sys.stdin, select.POLLIN)
    buffer = ""
    discarding_long_line = False
    print("VORA Pico 2 ready - " + PROTOCOL + " - " + VERSION)
    try:
        while True:
            for _ in range(256):
                if not poller.poll(0):
                    break
                ch = sys.stdin.read(1)
                if not ch:
                    break
                if ch in ("\r", "\n"):
                    if discarding_long_line:
                        print("VORA:" + json.dumps({"id": None, "ok": False,
                                                    "message": "Command too long"}))
                    elif buffer.strip():
                        handle_line(buffer, motors, gripper, wrist_servo, planner)
                    buffer = ""
                    discarding_long_line = False
                elif not discarding_long_line:
                    if len(buffer) < MAX_COMMAND_CHARS:
                        buffer += ch
                    else:
                        discarding_long_line = True
            for motor in motors.values():
                motor.update()
            planner.update()  # advances FIND return and detects MOVEJ completion
            gripper.update()
            wrist_servo.update()
            sleep_us(MAIN_LOOP_IDLE_US)
    except KeyboardInterrupt:
        planner.cancel("MicroPython interrupted")
        for motor in motors.values():
            motor.stop()
        gripper.stop_signal()
        wrist_servo.stop_signal()
        raise


if __name__ == "__main__":
    main()
