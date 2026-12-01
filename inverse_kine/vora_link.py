"""Host-side VORA Pico 2 USB serial client (Windows or Raspberry Pi 5).

Requires: pip install pyserial
Routine connections do NOT reset the board. A missing controller response raises an
error. Explicit recover_repl() can reboot MicroPython when motor power is safely off.
A successful MOVE response means target ACCEPTED, not physical arrival.
"""

import json
import time
import uuid

import serial
from serial.tools import list_ports


class VoraError(Exception):
    pass


class VoraTimeout(VoraError):
    pass


class VoraRejected(VoraError):
    pass


class VoraClient:
    PREFIX = "VORA:"
    EXPECTED_VERSION = "VORA Motion 4.6.2"

    def __init__(self, port, timeout=2.0):
        self.port = port
        self.timeout = float(timeout)
        self.serial = None
        self._next_id = 1
        self._session = uuid.uuid4().hex[:12]
        self._buffer = bytearray()

    @staticmethod
    def available_ports():
        return list(list_ports.comports())

    @staticmethod
    def choose_port():
        ports = VoraClient.available_ports()
        candidates = [p for p in ports if
                      p.vid == 0x2E8A or
                      "micropython" in (p.description or "").lower() or
                      "pico" in (p.description or "").lower()]
        if len(candidates) == 1:
            return candidates[0].device
        if not candidates and len(ports) == 1:
            return ports[0].device
        if not ports:
            raise VoraError("No serial ports found; check USB cable and firmware")
        return None

    def open(self):
        if self.serial and self.serial.is_open:
            return
        self.serial = serial.Serial(
            self.port, baudrate=115200, timeout=0.05, write_timeout=1,
            rtscts=False, dsrdtr=False
        )
        self._buffer.clear()
        # Do not toggle reset or send REPL control bytes on normal connect.

    def close(self):
        if self.serial:
            self.serial.close()
        self.serial = None
        self._buffer.clear()

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def _read_frame(self, expected_id, deadline):
        while time.monotonic() < deadline:
            # A persistent buffer preserves partial USB reads and complete lines.
            while b"\n" in self._buffer:
                raw, _, rest = self._buffer.partition(b"\n")
                self._buffer = bytearray(rest)
                line = raw.decode("utf-8", errors="replace").strip()
                if not line.startswith(self.PREFIX):
                    continue  # Boot messages, REPL prompts, older debug prints.
                try:
                    response = json.loads(line[len(self.PREFIX):])
                except ValueError:
                    continue
                if (isinstance(response, dict) and response.get("id") == expected_id
                        and response.get("session") == self._session):
                    return response
            count = self.serial.in_waiting
            incoming = self.serial.read(count if count else 1)
            if incoming:
                self._buffer.extend(incoming)
                if len(self._buffer) > 8192 and b"\n" not in self._buffer:
                    self._buffer.clear()
        raise VoraTimeout("No matching response from VORA main.py on " + self.port)

    def send(self, command, timeout=None):
        if self.serial is None or not self.serial.is_open:
            raise VoraError("Serial port not open")
        command = command.strip().upper()
        if not command:
            raise ValueError("Empty command")
        request_id = self._next_id
        self._next_id += 1
        packet = json.dumps({"id": request_id, "session": self._session,
                             "cmd": command}, separators=(",", ":"))
        # No automatic resend of movement commands: lost ACK != lost movement.
        self.serial.write((packet + "\n").encode("utf-8"))
        self.serial.flush()
        response = self._read_frame(request_id, time.monotonic() + (
            self.timeout if timeout is None else float(timeout)
        ))
        if not response.get("ok"):
            raise VoraRejected(response.get("message", "Command rejected"))
        return response

    def ping(self, timeout=0.8):
        r = self.send("PING", timeout=timeout)
        if r.get("message") != "PONG" or r.get("protocol") != "VORA/1":
            raise VoraError("Wrong or incompatible Pico program")
        if r.get("version") != self.EXPECTED_VERSION:
            raise VoraError("Firmware mismatch: Pico reports {!r}, host expects {!r}. "
                            "Upload the complete VORA_PICO folder before testing."
                            .format(r.get("version"), self.EXPECTED_VERSION))
        return r

    def handshake(self, attempts=4, delay=0.25):
        last = None
        for index in range(attempts):
            try:
                return self.ping()
            except VoraTimeout as error:
                last = error
                if index != attempts - 1:
                    time.sleep(delay)
        raise VoraTimeout(
            "Port opened, but Pico did not respond to PING. "
            "It may be in MicroPython REPL instead of main.py. "
            "Use explicit REPL recovery only with motor power OFF. "
            "Last error: " + str(last)
        )

    def recover_repl(self):
        """Interrupt MicroPython and soft-reboot (UNSAFE during powered motion).

        Only call after removing motor/servo power and ensuring the arm is safe.
        CTRL-B returns from raw REPL, CTRL-C interrupts, CTRL-D soft resets.
        This clears ALL software-estimated joint positions and configuration.
        """
        if not self.serial or not self.serial.is_open:
            raise VoraError("Serial port not open")
        self.serial.write(b"\r\x02\x03\x03")
        self.serial.flush()
        time.sleep(0.25)
        self.serial.write(b"\x04")
        self.serial.flush()
        time.sleep(0.8)
        self._buffer.clear()
        # USB usually survives a soft reset, but an unusual firmware/USB setup
        # can require reopening the port; do not quietly fake a connection.
        return self.handshake(attempts=6, delay=0.4)

    def status(self):
        return self.send("STATUS")["data"]

    def stop(self):
        return self.send("STOP")

    def move(self, joint, angle, rpm=None):
        cmd = "MOVE {} {}".format(joint.upper(), angle)
        if rpm is not None:
            cmd += " {}".format(rpm)
        return self.send(cmd)

    def relative(self, joint, degrees, rpm=None):
        cmd = "RELATIVE {} {}".format(joint.upper(), degrees)
        if rpm is not None:
            cmd += " {}".format(rpm)
        return self.send(cmd)

    def set_home(self, joint="ALL"):
        """Zero stepper software reference; ALL also centers wrist and closes gripper."""
        return self.send("SET HOME " + joint.upper())

    def set_sleep(self):
        """Store the current motor counts and settled servo setpoints as SLEEP.

        Motion 4.6.2 does not change HOME or working limits for this command.
        Current physical pose is asserted by the operator, not measured by encoders.
        """
        return self.send("SET SLEEP ALL")

    def sleep_status(self):
        return self.send("SLEEP STATUS")["data"]

    def calibration_status(self):
        return self.send("CALIBRATION STATUS")["data"]

    def confirm_startup(self, max_rpm=None):
        """Operator-approved SLEEP confirmation + automatic move to HOME.

        Requires verified physical SLEEP, safe path, and separate power cutoff.
        Not intended to be callable from an unverified voice transcript.
        """
        command = "CONFIRM STARTUP"
        if max_rpm is not None:
            command += " {}".format(max_rpm)
        return self.send(command)

    def confirm_startup_sleep(self):
        """Only from operator-approved controls at known physical SLEEP, pre-motion."""
        return self.send("CONFIRM STARTUP SLEEP")

    def wake(self, max_rpm=2.0):
        """Supervised direct stepper move from saved SLEEP to HOME; no servo movement."""
        return self.send("WAKE {}".format(max_rpm))

    def return_sleep(self, max_rpm=None):
        """Return to saved SLEEP step counts outside work limits if necessary."""
        cmd = "RETURN SLEEP ALL"
        if max_rpm is not None:
            cmd += " {}".format(max_rpm)
        return self.send(cmd)

    def jog(self, joint, direction="+", rpm=None):
        """Jog +/-5 degrees WITHOUT needing home or obeying software limits."""
        if direction not in ("+", "-"):
            raise ValueError("JOG direction must be '+' or '-'")
        cmd = "JOG {} {}".format(joint.upper(), direction)
        if rpm is not None:
            cmd += " {}".format(rpm)
        return self.send(cmd)

    def find(self, joint, rpm=None):
        """Request +/-5 degree sweep; accepts WRIST_SERVO (no RPM argument)."""
        cmd = "FIND " + joint.upper()
        if rpm is not None:
            if joint.upper() == "WRIST_SERVO":
                raise ValueError("Wrist servo FIND uses its configured SPEED/ACCEL")
            cmd += " {}".format(rpm)
        return self.send(cmd)

    def return_home(self, joint="ALL", rpm=None):
        """Return stepper(s) to MANUALLY SET HOME reference; ALL also centers wrist servo."""
        cmd = "RETURN HOME " + joint.upper()
        if rpm is not None:
            if joint.upper() == "WRIST_SERVO":
                raise ValueError("Wrist servo HOME uses setpoint SPEED/ACCEL")
            cmd += " {}".format(rpm)
        return self.send(cmd)

    def set_acceleration(self, joint, rpm_per_second):
        """Set joint OUTPUT acceleration in RPM/s; ALL accepted."""
        return self.send("ACCEL {} {}".format(joint.upper(), rpm_per_second))

    def movej(self, base, shoulder, elbow, wrist, max_rpm=None):
        """Approximate coordinated four-axis move, absolute joint degrees."""
        cmd = "MOVEJ {} {} {} {}".format(base, shoulder, elbow, wrist)
        if max_rpm is not None:
            cmd += " {}".format(max_rpm)
        return self.send(cmd)

    def motion_status(self):
        return self.send("MOTION STATUS")["data"]

    def wait_until_idle(self, timeout=120.0, poll_s=0.25):
        """Poll reported SOFTWARE completion, not verified physical arrival."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            response = self.status()
            if (not response["motion"]["active"] and
                    all(not item["moving"] for item in response["joints"].values())):
                return response
            time.sleep(poll_s)
        raise VoraTimeout("Timed out waiting for software pulse counts; inspect STATUS")

    def set_limits(self, joint, minimum, maximum):
        return self.send("LIMIT {} {} {}".format(joint.upper(), minimum, maximum))

    def enable(self, joint):
        return self.send("ENABLE " + joint.upper())

    def disable(self, joint):
        return self.send("DISABLE " + joint.upper())

    def set_speed(self, joint, rpm):
        return self.send("SPEED {} {}".format(joint.upper(), rpm))

    def gripper_open(self):
        return self.send("OPEN GRIPPER")

    def gripper_close(self):
        return self.send("CLOSE GRIPPER")

    def set_all_speeds(self, rpm):
        return self.send("SPEED ALL {}".format(rpm))

    def wrist_servo_home(self):
        return self.send("WRIST_SERVO HOME")

    def wrist_servo_us(self, pulse_us):
        return self.send("WRIST_SERVO US {}".format(pulse_us))

    def wrist_servo_angle(self, degrees):
        """Absolute 0..180 degrees; 90 degrees = 1500us HOME."""
        return self.send("WRIST_SERVO ANGLE {}".format(degrees))

    def wrist_servo_speed(self, us_per_second):
        return self.send("WRIST_SERVO SPEED {}".format(us_per_second))

    def wrist_servo_acceleration(self, us_per_second_squared):
        return self.send("WRIST_SERVO ACCEL {}".format(us_per_second_squared))

    def gripper_us(self, pulse_us):
        return self.send("GRIPPER US {}".format(pulse_us))

    def gripper_speed(self, us_per_second):
        return self.send("GRIPPER SPEED {}".format(us_per_second))

    def gripper_acceleration(self, us_per_second_squared):
        return self.send("GRIPPER ACCEL {}".format(us_per_second_squared))

    def capabilities(self):
        return self.send("CAPABILITIES")["data"]
