"""VORA position-only forward kinematics, relative to VORA_base, in millimeters.

Based on CoppeliaSim HOME-frame joint centers and axes recorded 2026-11-18.
No CoppeliaSim connection, motor commands, or third-party libraries required.

Joint angle order: base, shoulder, elbow, wrist stepper, wrist-rotation servo.
All inputs are in degrees; J5=0 degrees corresponds to the calibrated servo
HOME of 90 physical degrees.
"""

from math import cos, radians, sin
import sys

# Each axis is the joint's positive rotation axis at calibrated HOME,
# expressed in the VORA_base coordinate frame (millimeters).
JOINTS = (
    ((-98.0, 19.0, 166.0), (0.0, 0.0, 1.0)),   # J1 base
    ((-98.0, 9.0, 294.0),  (0.0, 1.0, 0.0)),   # J2 shoulder
    ((-368.0, 41.0, 294.0), (0.0, -1.0, 0.0)), # J3 elbow
    ((-368.0, 9.0, 490.0), (0.0, -1.0, 0.0)),  # J4 wrist stepper
    ((-207.0, 30.0, 500.0), (1.0, 0.0, 0.0)),  # J5 wrist rotation
)

TCP_HOME_MM = (-97.0, 28.0, 470.0)


def rotate_about_axis(point, center, axis, angle_degrees):
    """Rotate a point about an axis using Rodrigues' rotation formula."""
    vx, vy, vz = (point[i] - center[i] for i in range(3))
    ax, ay, az = axis  # unit vector from CoppeliaSim
    angle = radians(angle_degrees)
    c, s = cos(angle), sin(angle)

    dot = ax * vx + ay * vy + az * vz
    cross = (ay * vz - az * vy,
             az * vx - ax * vz,
             ax * vy - ay * vx)
    v = (vx, vy, vz)
    return tuple(center[i] + v[i] * c + cross[i] * s
                 + axis[i] * dot * (1.0 - c) for i in range(3))


def forward_kinematics(angles_degrees):
    """Return (X, Y, Z) TCP position in mm relative to VORA_base.

    Angles: (J1, J2, J3, J4, J5) in degrees, relative to HOME.
    HOME joint axes/centers use a fixed reference frame. Therefore,
    Rodrigues rotations are applied distal-to-proximal (J5 to J1).
    This is equivalent to the product of exponentials T1*T2*...*T5.
    """
    if len(angles_degrees) != 5:
        raise ValueError('Provide exactly five joint angles (J1 ... J5).')

    point = TCP_HOME_MM
    for (center, axis), angle in zip(reversed(JOINTS),
                                     reversed(angles_degrees)):
        point = rotate_about_axis(point, center, axis, float(angle))
    return point


def print_xyz(name, angles):
    x, y, z = forward_kinematics(angles)
    print(f'{name}: X={x:.2f} mm, Y={y:.2f} mm, Z={z:.2f} mm')
    return (x, y, z)


def run_tests():
    # CoppeliaSim reported readings (rounded to 0.1 mm or 1 mm).
    samples = (
        ('HOME',               (0, 0, 0, 0, 0),  (-97.0, 28.0, 470.0)),
        ('Base +15 deg',       (15, 0, 0, 0, 0), (-99.4, 28.0, 470.0)),
        ('Shoulder +15 deg',   (0, 15, 0, 0, 0), (-51.5, 28.0, 463.7)),
    )
    for name, angles, expected in samples:
        actual = print_xyz(name, angles)
        errors = [abs(a - e) for a, e in zip(actual, expected)]
        assert max(errors) <= 0.11, f'{name}: CoppeliaSim mismatch {errors}'
    print('PASS: all three recorded CoppeliaSim positions match within rounding.')


if __name__ == '__main__':
    if len(sys.argv) == 1 or sys.argv[1:] == ['--test']:
        run_tests()
    elif len(sys.argv) == 6:
        try:
            angles = tuple(float(s) for s in sys.argv[1:])
            print_xyz('FK', angles)
        except ValueError as e:
            raise SystemExit(f'Invalid joint angle: {e}')
    else:
        raise SystemExit('Usage: python vora_forward_kinematics.py [J1 J2 J3 J4 J5 | --test]')
