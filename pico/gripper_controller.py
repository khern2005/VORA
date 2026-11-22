
from machine import Pin, PWM

class Gripper:
    def __init__(self):
        self.servo = PWM(Pin(8))
        self.servo.freq(50)

        self.open_angle = 60
        self.close_angle = 120

        self.current_angle = None
        self.state = "UNKNOWN"

        # No PWM command until explicitly requested.
        self.servo.duty_u16(0)

    def set_angle(self, angle):
        if angle < 0 or angle > 180:
            print("Invalid servo angle")
            return False

        # Standard servo PWM:
        # 1000 us = 0 degrees
        # 1500 us = 90 degrees
        # 2000 us = 180 degrees
        pulse_us = 1000 + (angle / 180) * 1000

        duty = int(pulse_us * 65535 / 20000)
        self.servo.duty_u16(duty)

        self.current_angle = angle
        return True

    def open(self):
        if self.set_angle(self.open_angle):
            self.state = "OPEN"
            print("Gripper commanded OPEN")

    def close(self):
        if self.set_angle(self.close_angle):
            self.state = "CLOSED"
            print("Gripper commanded CLOSED")

    def stop_signal(self):
        self.servo.duty_u16(0)
        self.state = "SIGNAL OFF"
        print("Gripper PWM signal disabled")

    def status(self):
        print("Gripper status:", self.state)
        print("Servo angle:", self.current_angle)
        print("Open angle:", self.open_angle)
        print("Close angle:", self.close_angle)
