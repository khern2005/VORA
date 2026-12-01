"""VORA Stage 5: offline XYZ inverse kinematics (never commands motors).

Uses the HOME-calibrated 5-axis forward kinematics in
vora_forward_kinematics.py.  All joint angles are in degrees, all Cartesian
coordinates are millimeters relative to the fixed VORA_base frame.

The fifth positioning axis (wrist rotation servo) is held at its CURRENT angle
for these initial position-only IK tests; the first four joints are optimized.
This solver does NOT implement collision checking, safe trajectories, joint
feedback, homing, or motor control. Do NOT send its solutions to the Pico.
"""
import argparse
import math
import sys
from dataclasses import dataclass
from typing import Tuple

from vora_forward_kinematics import forward_kinematics

# Normal working limits, NOT the extended SLEEP traversal limits.
LOWER = (-90.0, 0.0, -20.0, -45.0, -90.0)
UPPER = ( 90.0, 180.0, 200.0, 225.0, 90.0)
MAX_ERROR_MM = 1.0


@dataclass
class IKResult:
    joint_degrees: Tuple[float, float, float, float, float]
    reached_mm: Tuple[float, float, float]
    error_mm: float
    accepted: bool
    note: str


def solve_ik(target_mm, current_degrees=(0, 0, 0, 0, 0)):
    """Numerical position-only IK, constrained to VORA's working limits.

    current_degrees represents an externally *confirmed* pose. J5 stays fixed.
    The optimization uses deterministic multiple initial guesses. It does not
    prove global reachability or safety of an intervening joint-space path.
    """
    try:
        import numpy as np
        from scipy.optimize import least_squares
    except ImportError as exc:
        raise RuntimeError("Missing dependency: run 'py -m pip install numpy scipy'") from exc

    target = np.asarray(target_mm, dtype=float)
    current = np.asarray(current_degrees, dtype=float)
    if target.shape != (3,) or not np.isfinite(target).all():
        raise ValueError("XYZ target requires three finite coordinates (millimeters).")
    if current.shape != (5,) or not np.isfinite(current).all():
        raise ValueError("Current pose requires five finite joint angles (degrees).")
    low, high = np.asarray(LOWER), np.asarray(UPPER)
    if np.any(current < low) or np.any(current > high):
        raise ValueError("Current pose is outside WORKING limits. Do not solve from SLEEP; first confirm HOME.")

    wrist = float(current[4])  # J5 held at known/current angle
    free_low = low[:4]
    free_high = high[:4]

    def fk4(q4):
        return np.asarray(forward_kinematics((*q4, wrist)), dtype=float)

    def residual(q4):
        return fk4(q4) - target

    # Seed with current configuration, HOME-like values and varied poses.
    # These make local optimization more reliable but are NOT exhaustive.
    seeds = [current[:4],
             np.array([0.0, 0.0, 0.0, 0.0]),
             np.array([0.0, 30.0, 0.0, 0.0]),
             np.array([0.0, 60.0, 45.0, 0.0]),
             np.array([0.0, 90.0, 90.0, 0.0]),
             np.array([0.0, 60.0, -10.0, 45.0])]
    for b in (-60.0, 0.0, 60.0):
        for shoulder in (20.0, 75.0, 140.0):
            for elbow in (0.0, 100.0):
                seeds.append(np.array([b, shoulder, elbow, 40.0]))

    candidates = []
    best_miss = None
    for seed in seeds:
        seed = np.clip(seed, free_low, free_high)
        opt = least_squares(residual, seed, bounds=(free_low, free_high),
                            method="trf", x_scale=[45, 60, 60, 60],
                            max_nfev=350, ftol=1e-10, xtol=1e-10, gtol=1e-10)
        q = tuple(float(x) for x in opt.x) + (wrist,)
        position = tuple(float(x) for x in fk4(opt.x))
        error = math.dist(position, tuple(target))
        if best_miss is None or error < best_miss[2]:
            best_miss = (q, position, error)
        if error <= MAX_ERROR_MM:
            # Tie-break by travel from the supplied current joint configuration.
            travel = float(np.linalg.norm((np.asarray(q) - current) / (high - low)))
            candidates.append((travel, error, q, position))

    if not candidates:
        q, position, error = best_miss
        return IKResult(q, position, error, False,
                        "NO VERIFIED IK SOLUTION within 1.0 mm (numerical search, not a proof of unreachability).")

    candidates.sort(key=lambda x: (x[0], x[1]))
    _, error, q, position = candidates[0]
    return IKResult(q, position, error, True,
                    "Position-only numerical solution. NOT collision-, path-, or hardware-verified.")


def print_result(target_mm, result):
    print("OFFLINE IK ONLY -- no connection to Pico or motors")
    print("Target XYZ (mm):   " + ", ".join(f"{v:.2f}" for v in target_mm))
    print("J1..J5 angles (deg): " + ", ".join(f"{v:.3f}" for v in result.joint_degrees))
    print("FK result XYZ (mm): " + ", ".join(f"{v:.3f}" for v in result.reached_mm))
    print(f"Position error:     {result.error_mm:.4f} mm")
    print("Status: " + ("MATHEMATICAL POSITION MATCH" if result.accepted else "TARGET REJECTED"))
    print(result.note)


def run_tests():
    print("Running three focused OFFLINE IK tests ...")
    # 1. Current HOME pose has an exact known target.
    a = solve_ik((-97.0, 28.0, 470.0))
    assert a.accepted and a.error_mm < 0.01, "HOME test failed"
    print("PASS 1: HOME target")

    # 2. Test all five joint axes using a previous CoppeliaSim measurement,
    #    J5 held at +20 degrees (simulated J5 configuration).
    target = (-1.7386890178029817, 55.653671927011075, 467.71478156497824)
    b = solve_ik(target, (0, 0, 0, 0, 20))
    assert b.accepted and b.error_mm <= MAX_ERROR_MM, "Combined-pose test failed"
    print(f"PASS 2: known five-axis FK target, error={b.error_mm:.4f} mm")

    # 3. An obviously distant target must not be accepted.
    c = solve_ik((3000.0, 3000.0, 3000.0))
    assert not c.accepted, "Distant target was incorrectly accepted"
    print("PASS 3: distant target rejected")


def main():
    parser = argparse.ArgumentParser(description="VORA offline XYZ IK solver, simulation only")
    parser.add_argument("xyz", nargs="*", type=float, metavar="XYZ", help="Target X Y Z in mm")
    parser.add_argument("--current", nargs=5, type=float, default=[0, 0, 0, 0, 0],
                        metavar=("J1", "J2", "J3", "J4", "J5"),
                        help="Currently confirmed joint angles in degrees; J5 remains fixed")
    parser.add_argument("--test", action="store_true", help="Run three offline software tests")
    args = parser.parse_args()
    if args.test:
        if args.xyz:
            parser.error("--test does not accept XYZ coordinates")
        run_tests()
    else:
        if len(args.xyz) != 3:
            parser.error("provide X Y Z in mm, or use --test")
        result = solve_ik(tuple(args.xyz), tuple(args.current))
        print_result(args.xyz, result)
        if not result.accepted:
            raise SystemExit(2)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, RuntimeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(2)
