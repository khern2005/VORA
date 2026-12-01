"""VORA Stage 6: joint-space planning, CoppeliaSim collision-preview, guarded Pico MOVEJ.

Uses measured VORA_base-frame forward kinematics and the validated Stage 5 IK.
No Pico firmware changes. Default operations never command a motor.

Planning assumes the fourth stepper axes travel roughly along joint-linear paths;
the Pico's MOVEJ uses axis-specific acceleration, so real inter-axis timing can
vary. Sampling a nominal path is NOT collision clearance for a physical robot.
"""
import argparse
import csv
import json
import math
import pathlib
import sys
import time
from datetime import datetime, timezone

from vora_forward_kinematics import forward_kinematics
from vora_keepout import check_tcp, check_path, policy
from vora_inverse_kinematics import LOWER, UPPER, MAX_ERROR_MM, solve_ik

NAMES = ("base", "shoulder", "elbow", "wrist")
EXPECTED_LIMITS = dict(zip(NAMES, zip(LOWER, UPPER)))
JOINT_COUNT = 5
MODEL_NAME = "VORA_Stage6_plan_v2_keepout"
MAX_INCREMENT_DEG = 2.0
START_TOLERANCE_DEG = 0.30
END_TOLERANCE_DEG = 0.30


def finite_vector(values, length, label):
    if len(values) != length:
        raise ValueError(f"{label} must contain {length} values")
    result = tuple(float(v) for v in values)
    if not all(math.isfinite(v) for v in result):
        raise ValueError(f"{label} must contain finite numbers")
    return result


def check_limits(angles, label="joint angles"):
    angles = finite_vector(angles, JOINT_COUNT, label)
    for i, (v, lo, hi) in enumerate(zip(angles, LOWER, UPPER), start=1):
        if not lo - 1e-7 <= v <= hi + 1e-7:
            raise ValueError(f"{label}: J{i}={v:.4f} outside [{lo}, {hi}] degrees")
    return angles


def path_samples(start, goal):
    """Equal joint-angle fractions for offline review, with fixed J5 servo."""
    if abs(start[4] - goal[4]) > 1e-8:
        raise ValueError("Stage 6 only moves the four steppers; J5 must remain fixed")
    steps = max(1, math.ceil(max(abs(goal[i] - start[i]) for i in range(4)) / MAX_INCREMENT_DEG))
    samples = []
    for k in range(steps + 1):
        u = k / steps
        angles = tuple(start[i] + u * (goal[i] - start[i]) for i in range(5))
        check_limits(angles, f"waypoint {k}")
        xyz = forward_kinematics(angles)
        samples.append({"step": k, "joints_deg": [round(q, 8) for q in angles],
                        "tcp_xyz_mm": [round(float(v), 6) for v in xyz]})
    return samples


def make_plan(xyz, start, max_rpm=0.2):
    xyz = finite_vector(xyz, 3, "XYZ")
    start = check_limits(start, "current pose")
    max_rpm = float(max_rpm)
    if not math.isfinite(max_rpm) or max_rpm <= 0:
        raise ValueError("Motion speed must be a finite positive RPM")
    # Reject target and starting TCP if either is inside the operational no-go zone.
    # This is not equivalent to checking any of the physical links against the base.
    check_tcp(forward_kinematics(start), 'start pose')
    check_tcp(xyz, 'requested target')
    result = solve_ik(xyz, start)
    if not result.accepted or result.error_mm > MAX_ERROR_MM:
        raise ValueError(f"IK REJECTED: {result.note}; best error {result.error_mm:.3f} mm")
    goal = check_limits(result.joint_degrees, "IK solution")
    samples = path_samples(start, goal)
    # Reject the whole proposed nominal joint-linear path if its TCP enters the zone.
    # This only rejects plans; it does not automatically find another path.
    check_path(samples)
    return {
        "type": MODEL_NAME,
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "reference_frame": "VORA_base",
        "units": {"xyz": "mm", "joint_angles": "degrees", "speed": "joint-output RPM"},
        "current_joints_deg": list(start),
        "goal_joints_deg": list(goal),
        "target_xyz_mm": list(xyz),
        "reached_xyz_mm": list(result.reached_mm),
        "fk_start_xyz_mm": list(forward_kinematics(start)),
        "ik_error_mm": result.error_mm,
        "max_rpm": max_rpm,
        "workspace_keepout": policy(),
        "waypoints": samples,
        "limitations": [
            "Joint-linear interpolation is an approximation of Pico MOVEJ acceleration timing",
            "No physical joint encoders; reported positions are commanded pulse counts",
            "Excluded TCP box does not exclude arm-link collision volumes",
            "Full mesh collision review is NOT run for fast-mode physical execution",
            "No obstacle, cable, gravity/load, emergency-stop, or swept-volume certification",
            "Physical motion requires human-reviewed simulation and confirmed robot reference",
        ],
    }


def _lua_preview(plan):
    joints = ['J1_base', 'J2_shoulder', 'J3_elbow', 'J4_wrist', 'J5_wrist_servo']
    links = ['VORA_base', 'VORA_shoulderBase', 'VORA_shoulder',
             'VORA_elbow', 'VORA_wrist', 'VORA_gripper']
    pairs = [(i + 1, j + 1) for i in range(len(links)) for j in range(i + 2, len(links))]
    # Pair numbers are 1-based Lua array indices. Adjacent shapes are deliberately excluded.
    a = ',\n  '.join('{' + ', '.join(f'{q:.8f}' for q in p['joints_deg']) + '}' for p in plan['waypoints'])
    return ("-- VORA Stage 6: simulator-only sampled self-interference check.\n"
            "-- Run with simulation STOPPED from the CoppeliaSim Lua console using dofile().\n"
            "-- Does not drive physical motors; restores all five joint angles afterward.\n"
            "local sim = require('sim')\n"
            "local jointNames = {" + ', '.join(json.dumps(s) for s in joints) + "}\n"
            "local linkNames = {" + ', '.join(json.dumps(s) for s in links) + "}\n"
            "local pairIds = {" + ', '.join('{' + str(i) + ',' + str(j) + '}' for i,j in pairs) + "}\n"
            "local path = {\n  " + a + "\n}\n"
            "local joints, shapes, saved = {}, {}, {}\n"
            "for i,n in ipairs(jointNames) do joints[i]=sim.getObject('/'..n); saved[i]=sim.getJointPosition(joints[i]) end\n"
            "for i,n in ipairs(linkNames) do shapes[i]=sim.getObject('/'..n) end\n"
            "local checks, hits, near, firstHit = 0, 0, 0, nil\n"
            "local ok,err=xpcall(function()\n"
            "  for k,q in ipairs(path) do\n"
            "    for i,deg in ipairs(q) do sim.setJointPosition(joints[i], math.rad(deg)) end\n"
            "    for _,ij in ipairs(pairIds) do\n"
            "      checks=checks+1\n"
            "      local result=sim.checkCollision(shapes[ij[1]],shapes[ij[2]])\n"
            "      if result>0 then\n"
            "        hits=hits+1\n"
            "        if not firstHit then firstHit=string.format('step %d: %s vs %s', k-1, linkNames[ij[1]],linkNames[ij[2]]) end\n"
            "        if hits<=8 then print('VORA COLLISION step '..(k-1)..': '..linkNames[ij[1]]..' vs '..linkNames[ij[2]]) end\n"
            "      else\n"
            "        local nearResult, data=sim.checkDistance(shapes[ij[1]],shapes[ij[2]],0.020)\n"
            "        if nearResult>0 then\n"
            "          near=near+1\n"
            "          if not firstHit then firstHit=string.format('step %d: gap %.1f mm: %s vs %s',k-1,data[7]*1000,linkNames[ij[1]],linkNames[ij[2]]) end\n"
            "          if near<=8 then print(string.format('VORA CLOSE step %d: %.2f mm %s vs %s',k-1,data[7]*1000,linkNames[ij[1]],linkNames[ij[2]])) end\n"
            "        end\n"
            "      end\n"
            "    end\n"
            "  end\n"
            "end,debug.traceback)\n"
            "for i,q in ipairs(saved) do sim.setJointPosition(joints[i],q) end\n"
            "if not ok then error('VORA review FAILED, joint positions restored: '..err) end\n"
            "print(string.format('VORA review: %d poses, %d selected mesh-pair checks, %d overlaps, %d under-20mm gaps', #path, checks, hits, near))\n"
            "if hits>0 or near>0 then print('REJECT for physical execution. First issue: '..firstHit) else print('No selected overlaps or under-20mm gaps. This is NOT complete safety clearance.') end\n")


def write_plan(plan, directory):
    out = pathlib.Path(directory).resolve()
    out.mkdir(parents=True, exist_ok=True)
    planfile, csvfile, luafile = (out / 'vora_plan.json', out / 'vora_path.csv', out / 'vora_preview.lua')
    planfile.write_text(json.dumps(plan, indent=2) + '\n', encoding='utf-8')
    with csvfile.open('w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(['step', 'base_deg', 'shoulder_deg', 'elbow_deg', 'wrist_deg',
                         'wrist_servo_sim_deg', 'X_mm', 'Y_mm', 'Z_mm'])
        for w in plan['waypoints']:
            writer.writerow([w['step'], *w['joints_deg'], *w['tcp_xyz_mm']])
    luafile.write_text(_lua_preview(plan), encoding='utf-8')
    return planfile, csvfile, luafile


def open_pico(port):
    try:
        from vora_link import VoraClient
    except ImportError as e:
        raise RuntimeError('Install pyserial: python -m pip install pyserial') from e
    pico = VoraClient(port)
    pico.open()
    try:
        hello = pico.handshake()
    except Exception:
        pico.close()
        raise
    return pico, hello


def read_software_pose(state):
    if not isinstance(state, dict):
        raise ValueError('Pico returned invalid status payload')
    if not state.get('hardware_motion_enabled'):
        raise ValueError('Pico indicates hardware motion is disabled')
    motion = state.get('motion') or {}
    if motion.get('fault'):
        raise ValueError('Motion fault: ' + str(motion['fault']))
    if motion.get('reference_uncertain'):
        raise ValueError('Pico joint reference uncertain; physical recovery required')
    if motion.get('active'):
        raise ValueError('Pico has active movement')
    joints = state.get('joints') or {}
    angles = []
    for name in NAMES:
        d = joints.get(name)
        if not isinstance(d, dict):
            raise ValueError('Missing Pico joint status: ' + name)
        if not d.get('homed') or d.get('coordinate_reference') != 'manual_home':
            raise ValueError(name + ' software reference not established')
        if d.get('stopped') or not d.get('enabled') or d.get('outside_limits'):
            raise ValueError(name + ' STOPPED, disabled, or outside limits')
        limits = d.get('limits')
        if limits is None or any(x is None for x in limits) or len(limits) != 2:
            raise ValueError(name + ' missing working-angle limits')
        lo, hi = EXPECTED_LIMITS[name]
        if abs(float(limits[0]) - lo) > 0.05 or abs(float(limits[1]) - hi) > 0.05:
            raise ValueError(name + ' firmware limits differ from simulated model')
        if d.get('moving') or abs(float(d['target']) - float(d['angle'])) > START_TOLERANCE_DEG:
            raise ValueError(name + ' still has pending software motion')
        angles.append(float(d['angle']))
    wrist = state.get('wrist_servo') or {}
    if not wrist.get('signal_on'):
        raise ValueError('Wrist servo signal is off; its position is not established')
    current = wrist.get('commanded_angle_deg')
    target = wrist.get('target_angle_deg')
    if current is None or target is None or abs(float(current) - float(target)) > 0.5:
        raise ValueError('Wrist servo PWM setpoint has not finished moving')
    angles.append(float(current) - 90.0)  # servo physical 90 = CoppeliaSim J5 0
    return check_limits(angles, 'Pico software-reported pose')


def same_pose(expected, observed, tolerance=START_TOLERANCE_DEG):
    return len(expected) == len(observed) and all(abs(float(a) - float(b)) <= tolerance for a,b in zip(expected, observed))


def load_plan(filename):
    p = json.loads(pathlib.Path(filename).read_text(encoding='utf-8'))
    if p.get('type') != MODEL_NAME:
        raise ValueError('Not a VORA Stage 6 keep-out v6.1 plan; regenerate old plans')
    start = check_limits(p['current_joints_deg'], 'plan start')
    goal = check_limits(p['goal_joints_deg'], 'plan destination')
    expected = finite_vector(p['target_xyz_mm'], 3, 'plan XYZ')
    if p.get('workspace_keepout') != policy():
        raise ValueError('TCP box changed or absent; regenerate the plan')
    check_tcp(forward_kinematics(start), 'plan start')
    check_tcp(expected, 'planned target')
    rpm = float(p['max_rpm'])
    if not math.isfinite(rpm) or rpm <= 0:
        raise ValueError('Planned speed must be a finite positive RPM')
    if abs(start[4] - goal[4]) > 1e-8:
        raise ValueError('J5 changed; stage 6 keeps wrist servo fixed')
    if math.dist(forward_kinematics(goal), expected) > MAX_ERROR_MM:
        raise ValueError('Planned goal does not reach requested XYZ')
    planned = path_samples(start, goal)
    check_path(planned)
    original = p.get('waypoints')
    if not isinstance(original, list) or len(original) != len(planned):
        raise ValueError('Plan waypoints modified or absent')
    for old,new in zip(original, planned):
        if old.get('step') != new['step'] or not same_pose(old.get('joints_deg',[]),new['joints_deg'],1e-6):
            raise ValueError('Plan waypoint sequence modified')
    return p


def cmd_inspect(port):
    pico, hello = open_pico(port)
    try:
        s = pico.status()
        print('Connected:', hello.get('version'))
        for name in NAMES:
            j = s['joints'][name]
            print(f"{name:<9} angle={j['angle']:>8} deg  homed={j['homed']}  limits={j['limits']}  moving={j['moving']}")
        print('Wrist servo:', s.get('wrist_servo'))
        print('Motion:', s.get('motion'))
        try:
            print('SOFTWARE pose (not verified physically):', read_software_pose(s))
            print('READ-ONLY preflight: software conditions appear ready. Physical reference still needs human confirmation.')
        except ValueError as e:
            print('READ-ONLY preflight blocked:', e)
    finally:
        pico.close()


def cmd_execute(port, filename, reviewed, reference_confirmed, timeout_s):
    if not reviewed or not reference_confirmed:
        raise ValueError('Refusing motion: --reviewed-simulation and --reference-confirmed both required')
    p = load_plan(filename)
    start, goal = p['current_joints_deg'], p['goal_joints_deg']
    print('Requested motion from plan:')
    print(' Start:', [round(x,3) for x in start])
    print(' Goal: ', [round(x,3) for x in goal])
    print(' Pico command: MOVEJ ' + ' '.join(f'{v:.4f}' for v in goal[:4]) + f" {p['max_rpm']}")
    print('J5 servo stays at its current setpoint; no gripper command will be sent.')
    print('WARNING: physical sensors absent; a software-completed MOVEJ is not proof of physical arrival.')
    confirmation = input('With an independent physical power cutoff available, type EXECUTE MOVEJ: ').strip()
    if confirmation != 'EXECUTE MOVEJ':
        raise ValueError('No motion: operator did not confirm')

    pico, _ = open_pico(port)
    started = False
    try:
        status = pico.status()
        observed = read_software_pose(status)
        if not same_pose(start, observed):
            raise ValueError(f'Pico software pose {observed} differs from plan start {start}; regenerate the plan')
        print('Preflight passed (software only). Sending ONE MOVEJ command ...')
        reply = pico.movej(*[round(a, 4) for a in goal[:4]], max_rpm=p['max_rpm'])
        started = True
        print('MOVEJ acknowledged:', reply.get('message', 'OK'))
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            time.sleep(0.4)
            motion = pico.motion_status()
            if motion.get('fault'):
                raise RuntimeError('Pico motion fault: ' + str(motion['fault']))
            if motion.get('active'):
                continue
            final = pico.status()
            if final.get('motion', {}).get('fault'):
                raise RuntimeError('Pico motion fault after completion')
            if any(final['joints'][name].get('moving') for name in NAMES):
                continue
            reported = tuple(float(final['joints'][name]['angle']) for name in NAMES)
            if not same_pose(goal[:4], reported, END_TOLERANCE_DEG):
                raise RuntimeError(f'Software final joint angles {reported} differ from commanded {goal[:4]}')
            print('SOFTWARE motion completed. Joint counts:', reported)
            print('Expected FK TCP (not sensor-measured):',
                  tuple(round(x, 2) for x in forward_kinematics(goal)))
            print('Physical arm position remains UNVERIFIED without encoders/inspection.')
            return
        raise RuntimeError('Software completion timeout. Motion state UNKNOWN; inspect status and physical arm before any retry.')
    except Exception:
        if started:
            print('MOTION MAY HAVE STARTED: do not automatically retry. Use independent power cut-off if unsafe.')
        raise
    finally:
        pico.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description='VORA Stage 6 planning and guarded Pico bridge')
    sub = ap.add_subparsers(dest='action', required=True)
    p = sub.add_parser('plan', help='Offline IK + joint path samples + CoppeliaSim Lua collision preview')
    p.add_argument('x', type=float)
    p.add_argument('y', type=float)
    p.add_argument('z', type=float)
    p.add_argument('--current', type=float, nargs=5, metavar=('J1','J2','J3','J4','J5'), required=True)
    p.add_argument('--rpm', type=float, default=0.2)
    p.add_argument('--out', default='vora_plan_output')
    i = sub.add_parser('inspect', help='Read-only Pico handshake, status and preflight; never moves')
    i.add_argument('--port', required=True)
    e = sub.add_parser('execute', help='Operator-confirmed single MOVEJ; never called by voice logic')
    e.add_argument('--port', required=True)
    e.add_argument('--plan', required=True)
    e.add_argument('--reviewed-simulation', action='store_true')
    e.add_argument('--reference-confirmed', action='store_true')
    e.add_argument('--timeout', type=float, default=900.0)
    a = ap.parse_args(argv)
    if a.action == 'plan':
        plan = make_plan((a.x, a.y, a.z), a.current, a.rpm)
        paths = write_plan(plan, a.out)
        print('Target: ', [round(x, 3) for x in plan['target_xyz_mm']])
        print('IK goal:', [round(x, 3) for x in plan['goal_joints_deg']])
        print('FK TCP: ', [round(x, 3) for x in plan['reached_xyz_mm']])
        print('FK error:', round(plan['ik_error_mm'], 4), 'mm')
        print('Nominal joint-linear samples:', len(plan['waypoints']))
        print('Offline only. Move profile/collisions are NOT certified.')
        for path in paths:
            print('Saved:', path)
    elif a.action == 'inspect':
        cmd_inspect(a.port)
    else:
        if not (0 < a.timeout <= 3600):
            raise ValueError('Timeout must be 0..3600 seconds')
        cmd_execute(a.port, a.plan, a.reviewed_simulation, a.reference_confirmed, a.timeout)


if __name__ == '__main__':
    try:
        main()
    except (ValueError, RuntimeError, OSError) as ex:
        print('ERROR:', ex, file=sys.stderr)
        sys.exit(2)
