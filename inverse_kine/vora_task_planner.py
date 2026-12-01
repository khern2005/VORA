"""VORA Stage 7.2: unified named-location offline task planner.

Each named TCP station can be used as source or destination. This version can
plan explicit J5 wrist-rotation servo commands and gripper OPEN/CLOSE/US
commands for a future Pi5 orchestrator. No serial client is ever invoked here.

IMPORTANT: grasp orientation is only J5 wrist roll (relative to HOME). The
four-stepper IK is position-only and does not enforce full TCP tool direction.
All generated movements are SIMULATION-ONLY and not cleared for hardware.
"""
import argparse
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys

from vora_forward_kinematics import forward_kinematics
from vora_stage6 import check_limits, finite_vector, make_plan, path_samples
from vora_keepout import check_tcp, check_path
from vora_position_library import (load_library, DEFAULT_LIBRARY,
                                   DEFAULT_OPEN_US, DEFAULT_CLOSE_US,
                                   parse_joint_order, STEP_NAMES)

TASK_VERSION = 'VORA_Stage7_2_offline_pick_place'
MOVE_MIN_DURATION_S = 2.0
MOVE_DEG_PER_SIM_SECOND = 9.0  # rendering only
GRIPPER_ACTION_HOLD_S = 1.0
WRIST_DEG_PER_SIM_SECOND = 35.0  # rendering only; NOT physical servo rate


def read_registry(path):
    """Compatibility shim; v7.2 positions, no voice parser."""
    return load_library(path, auto_upgrade=False)


def _raised(p, z_offset):
    return (p[0], p[1], p[2] + z_offset)


def _move_duration(plan):
    start, goal = plan['current_joints_deg'], plan['goal_joints_deg']
    return round(max(MOVE_MIN_DURATION_S,
                     max(abs(a-b) for a,b in zip(start,goal))/MOVE_DEG_PER_SIM_SECOND),3)


def _command_gripper(action, pulse):
    if action == 'OPEN':
        return 'GRIPPER OPEN' if pulse == DEFAULT_OPEN_US else f'GRIPPER US {pulse}'
    if action == 'CLOSE':
        return 'GRIPPER CLOSE' if pulse == DEFAULT_CLOSE_US else f'GRIPPER US {pulse}'
    raise ValueError('Invalid gripper action')


def _format_angle(v):
    return f'{float(v):.4f}'.rstrip('0').rstrip('.') if abs(v)>1e-9 else '0'


def _servo_plan(start, roll_deg, name):
    """J5 only, all other joints held; full FK keep-out sampling."""
    roll = float(roll_deg)
    if not math.isfinite(roll) or not -90 <= roll <= 90:
        raise ValueError('J5 wrist-roll angle must be within [-90,+90]')
    goal = (*start[:4], roll)
    check_limits(goal, 'wrist orientation target')
    n = max(1, math.ceil(abs(roll - start[4]) / 2.0))
    waypoints = []
    for k in range(n+1):
        t = k/n
        q = (*start[:4], start[4] + t*(roll-start[4]))
        xyz = forward_kinematics(q)
        waypoints.append({'step': k, 'joints_deg': [round(v,8) for v in q],
                          'tcp_xyz_mm':[round(v,6) for v in xyz]})
    check_path(waypoints)
    return {'type':'wrist_servo', 'name':name,
            'command': f'WRIST_SERVO ANGLE {_format_angle(90.0+roll)}',
            'servo_target_physical_deg': round(90.0+roll,4),
            'sim_wrist_roll_deg': roll,
            'simulation_duration_s': round(max(1.0,abs(roll-start[4])/WRIST_DEG_PER_SIM_SECOND),3),
            'plan':{'current_joints_deg': list(start), 'goal_joints_deg':list(goal),
                    'waypoints':waypoints, 'target_xyz_mm':list(forward_kinematics(goal))}}


def build_task(registry, pickup_id, destination_id, start_joints, rpm=0.2,
               pickup_roll_override=None, placement_roll_override=None):
    locations = registry['locations']
    if pickup_id not in locations or destination_id not in locations:
        raise ValueError('Choose two saved location IDs from the shared library')
    src, dst = locations[pickup_id], locations[destination_id]
    pickup = finite_vector(src['tcp_xyz_mm'], 3, 'pickup TCP')
    place = finite_vector(dst['tcp_xyz_mm'], 3, 'placement TCP')
    pickup_hover = _raised(pickup, src['approach_z_mm'])
    place_hover = _raised(place, dst['approach_z_mm'])
    for key, record, contact, hover in (
        ('pickup', src, pickup, pickup_hover), ('placement', dst, place, place_hover)):
        check_tcp(contact, key)
        if record.get('approach_joint_angles_deg') is None:
            check_tcp(hover, key+' hover')
        else:
            check_tcp(forward_kinematics(record['approach_joint_angles_deg']), key+' joint hover')
    pickup_roll = float(src['wrist_roll_deg'] if pickup_roll_override is None else pickup_roll_override)
    place_roll = float(dst['wrist_roll_deg'] if placement_roll_override is None else placement_roll_override)
    for label, rec, roll in (('pickup',src,pickup_roll), ('placement',dst,place_roll)):
        if (rec.get('joint_angles_deg') is not None or rec.get('approach_joint_angles_deg') is not None):
            if abs(roll-rec['wrist_roll_deg'])>0.001:
                raise ValueError(label+' roll override conflicts with saved joint pose; edit the location instead')
    cur = check_limits(start_joints, 'task starting joint angles')
    steps=[]

    def gripper(event, action, pulse):
        steps.append({'type':'gripper','name':event,'action':action,
                      'command':_command_gripper(action,pulse),
                      'target_pulse_us':pulse,
                      'simulation_hold_s':GRIPPER_ACTION_HOLD_S,
                      'note':'Open-loop PWM target; neither grasp nor release is detected.'})

    def orient(name, roll):
        nonlocal cur
        # Avoid adding redundant commands/zero-motion segments.
        if abs(roll-cur[4])<1e-8:
            return
        step = _servo_plan(cur, roll, name)
        steps.append(step)
        cur = tuple(step['plan']['goal_joints_deg'])

    def move(name, xyz=None, joints=None, order=''):
        """Resolve an XYZ IK or exact joint pose, then optionally sequence steppers.

        All submoves have sampled TCP keep-out checks. Stage 10.3 performs
        a fast FK TCP-box review, not mesh clearance, before each MOVEJ.
        """
        nonlocal cur
        if joints is not None:
            goal = check_limits(joints, name+' saved joints')
            if abs(goal[4]-cur[4]) > 0.001:
                raise ValueError(name+': wrist roll differs; orient servo before moving joints')
            check_tcp(forward_kinematics(goal), name)
        else:
            if xyz is None: raise ValueError('Movement needs XYZ or saved joint pose')
            try:
                goal = tuple(make_plan(xyz, cur, max_rpm=rpm)['goal_joints_deg'])
            except (ValueError,RuntimeError) as e:
                raise ValueError(f'Stage {name} rejected: {e}') from e
        groups = parse_joint_order(order)
        if not groups:
            groups = [list(STEP_NAMES)]
        for number, group in enumerate(groups, 1):
            qnext = list(cur)
            for part in group:
                idx = STEP_NAMES.index(part)
                qnext[idx] = goal[idx]
            qnext = tuple(check_limits(qnext, name+' segment'))
            if all(abs(qnext[k]-cur[k])<1e-8 for k in range(5)):
                continue
            waypoints = path_samples(cur, qnext)
            check_path(waypoints)
            segment_name = name if len(groups)==1 else name+'_seq'+str(number)+'_'+('_'.join(group))
            plan = {'current_joints_deg':list(cur), 'goal_joints_deg':list(qnext),
                    'waypoints':waypoints, 'target_xyz_mm':list(forward_kinematics(qnext)),
                    'max_rpm':rpm}
            steps.append({'type':'move', 'name':segment_name,
                          'command':'MOVEJ '+' '.join(_format_angle(v) for v in qnext[:4])+' '+str(rpm),
                          'simulation_duration_s':_move_duration(plan), 'plan':plan})
            cur = qnext
        if any(abs(cur[k]-goal[k])>1e-6 for k in range(5)):
            raise RuntimeError(name+': joint sequence failed to reach target')

    def target_pose(rec):
        return rec.get('joint_angles_deg') if rec.get('pose_mode','tcp')=='joints' else None

    def approach_pose(rec):
        return rec.get('approach_joint_angles_deg')

    gripper('open_before_pickup','OPEN',src['gripper_open_us'])
    orient('orient_for_pickup',pickup_roll)
    move('approach_pickup',pickup_hover,approach_pose(src),src.get('approach_order',''))
    move('descend_to_pickup',pickup,target_pose(src),src.get('contact_order',''))
    gripper('grasp_object','CLOSE',src['gripper_close_us'])
    move('lift_object',pickup_hover,approach_pose(src),src.get('retract_order',''))
    orient('orient_for_placement',place_roll)
    move('approach_destination',place_hover,approach_pose(dst),dst.get('approach_order',''))
    move('descend_to_destination',place,target_pose(dst),dst.get('contact_order',''))
    gripper('release_object','OPEN',dst['gripper_open_us'])
    move('retract_from_destination',place_hover,approach_pose(dst),dst.get('retract_order',''))
    return {
        'type':TASK_VERSION,'created_utc':datetime.now(timezone.utc).isoformat(),
        'frame':'VORA_base','units':'mm',
        'pickup_id':pickup_id,'destination_id':destination_id,
        'pickup_label':src['label'],'destination_label':dst['label'],
        'pickup_tcp_mm':list(pickup),'destination_tcp_mm':list(place),
        'pickup_wrist_roll_deg':pickup_roll, 'placement_wrist_roll_deg':place_roll,
        'pickup_pose_mode':src.get('pose_mode','tcp'), 'placement_pose_mode':dst.get('pose_mode','tcp'),
        'initial_joints_deg':list(start_joints),'final_joints_deg':list(cur),
        'steps':steps,'safety_state':'OFFLINE_ONLY_NOT_APPROVED_FOR_HARDWARE',
        'assumptions':[
            'J5 wrist-roll servo angle only; no independent full 3D tool orientation constraint.',
            'Open-loop gripper PWM commands do not verify object grasp/release.',
            'Saved XYZ are TCP grasp/release points, not object centers.',
            'Straight +Z approach/retract may not be suitable for all object geometries.',
            'Nominal joint-linear waypoints are not the exact physical Pico acceleration trajectory.',
            'Object placement and occupancy are not automatically tracked across tasks.',
            'Central keep-out is TCP-only. Dynamic collisions, table, people, cables and loads are not verified.',
            'No physical motion; an eventual executor must verify reference, stepper completion, servo settling, and fault state.'
        ]}


def _timeline(task):
    rows=[]
    time_s=0.0
    q=list(task['initial_joints_deg'])
    rows.append((0.0,'START','START',*q))
    for st in task['steps']:
        if st['type']=='gripper':
            rows.append((round(time_s,4),st['name'],st['action'],*q))
            time_s += float(st['simulation_hold_s'])
            rows.append((round(time_s,4),st['name'],'HOLD',*q))
        else:
            waypoints=st['plan']['waypoints']
            duration=float(st['simulation_duration_s'])
            for k,wp in enumerate(waypoints):
                if k==0: continue
                ti=time_s + duration*k/(len(waypoints)-1)
                rows.append((round(ti,4),st['name'],'WRIST' if st['type']=='wrist_servo' else 'MOVE',*wp['joints_deg']))
            time_s += duration
            q=list(st['plan']['goal_joints_deg'])
    rows.append((round(time_s,4),'DONE','DONE',*q))
    return rows

def _lua_path(filename):
    return json.dumps(str(Path(filename).resolve()).replace('\\', '/'))


def generate_collision_review(task):
    # This script is run via dofile() in CoppeliaSim with simulation stopped.
    # Separate GRIPPER commands are not part of geometric checks.
    joint_names = ['J1_base','J2_shoulder','J3_elbow','J4_wrist','J5_wrist_servo']
    mesh_names = ['VORA_base','VORA_shoulderBase','VORA_shoulder','VORA_elbow','VORA_wrist','VORA_gripper']
    pairs = [(i+1,j+1) for i in range(6) for j in range(i+2,6)]
    poses=[]
    for st in task['steps']:
        if st['type'] in ('move', 'wrist_servo'):
            for w in st['plan']['waypoints']:
                poses.append((st['name'],w['joints_deg']))
    lines = [
        '-- VORA Stage 7: OFFLINE sampled mesh clearance review; simulation MUST be stopped.',
        '-- Geometry is reviewed only at sampled joint-linear poses; not Pico temporal synchronization.',
        'local sim=require("sim")',
        'local jointNames='+_lua_str_list(joint_names),
        'local meshNames='+_lua_str_list(mesh_names),
        'local pairIds={'+','.join('{'+str(i)+','+str(j)+'}' for i,j in pairs)+'}',
        'local poses={',
    ]
    for name, q in poses:
        lines.append('  {name='+json.dumps(name)+',q={'+','.join(f'{v:.9f}' for v in q)+'}},')
    lines += [
        '}',
        'local joints,meshes,saved={},{},{}',
        'for i,n in ipairs(jointNames) do joints[i]=sim.getObject("/"..n); saved[i]=sim.getJointPosition(joints[i]) end',
        'for i,n in ipairs(meshNames) do meshes[i]=sim.getObject("/"..n) end',
        'local hit,near,checks=0,0,0',
        'local ok,err=xpcall(function()',
        ' for idx,row in ipairs(poses) do',
        '  for i,v in ipairs(row.q) do sim.setJointPosition(joints[i],math.rad(v)) end',
        '  for _,ij in ipairs(pairIds) do',
        '   checks=checks+1',
        '   local a,b=ij[1],ij[2]',
        '   local res=sim.checkCollision(meshes[a],meshes[b])',
        '   if res>0 then',
        '    hit=hit+1',
        '    if hit<=12 then print("COLLISION "..row.name.." sample "..idx..": "..meshNames[a].." vs "..meshNames[b]) end',
        '   else',
        '    local close,data=sim.checkDistance(meshes[a],meshes[b],0.020)',
        '    if close>0 then',
        '     near=near+1',
        '     if near<=12 then print(string.format("NEAR %.1f mm %s: %s vs %s",data[7]*1000,row.name,meshNames[a],meshNames[b])) end',
        '    end',
        '   end',
        '  end',
        ' end',
        'end,debug.traceback)',
        'for i,v in ipairs(saved) do sim.setJointPosition(joints[i],v) end',
        'if not ok then error("VORA TASK preview failed: "..err) end',
        'print(string.format("TASK REVIEW: %d poses, %d pair checks, %d overlaps, %d under-20mm gaps",#poses,checks,hit,near))',
        'if hit>0 or near>0 then print("REJECT these segments pending manual investigation.") else print("No issues among selected pairs. NOT full environment or physical clearance.") end',
    ]
    return '\n'.join(lines)+'\n'


def _lua_str_list(words):
    return '{'+','.join(json.dumps(x) for x in words)+'}'



def pico_command_manifest(task):
    """Explicit firmware command targets; never sends anything over serial."""
    events=[]
    for i,step in enumerate(task['steps'],start=1):
        kind=step['type']
        events.append({'index':i,'phase':step['name'],
                       'type':'joint_move' if kind=='move' else kind,
                       'command':step['command'],
                       'expected_joint_end_deg':step['plan']['goal_joints_deg'] if kind!='gripper' else None,
                       'wait_for':'MOTION STATUS completion + STATUS/fault/re-reference checks' if kind=='move' else
                          'servo-setpoint settling and gripper observation (no measured grasp)'
                          if kind=='gripper' else 'wrist-servo target settling and STATUS/fault checks'})
    return {'type':'VORA_stage7_2_PICO_COMMAND_PREVIEW',
            'safety_state':'OFFLINE_ONLY_DO_NOT_SEND_TO_HARDWARE',
            'firmware':'VORA Motion 4.6.2',
            'protocol':'Future Pi5 orchestration; firmware currently handles each command separately',
            'initial_joints_deg':task['initial_joints_deg'],
            'events':events,
            'notes':['No execution code in this package. ACK means accepted, not arrived.',
                     'MOVEJ sets J1..J4; J5 uses WRIST_SERVO ANGLE with 90 deg physical neutral.',
                     'GRIPPER OPEN/CLOSE/US are confirmed against attached Motion 4.6.2 firmware.',
                     'Check status and actual reference before any supervised physical integration.',
                     'Custom gripper US pulse must be calibrated; firmware does not sense grasp force.']}


def export_task(task, output_dir):
    out=Path(output_dir).resolve()
    out.mkdir(parents=True,exist_ok=True)
    (out/'vora_task_plan.json').write_text(json.dumps(task,indent=2)+'\n',encoding='utf-8')
    timeline=out/'vora_task_timeline.csv'
    with timeline.open('w',encoding='utf-8',newline='') as f:
        w=csv.writer(f)
        w.writerow(['time_s','phase','action','J1_deg','J2_deg','J3_deg','J4_deg','J5_deg'])
        w.writerows(_timeline(task))
    (out/'vora_task_review.lua').write_text(generate_collision_review(task),encoding='utf-8')
    template=Path(__file__).with_name('VORA_Task_Animator_Template.lua').read_text(encoding='utf-8')
    template=template.replace('__TIMELINE_PATH__',_lua_path(timeline))
    template=template.replace('__PICKUP_XYZ__',','.join(str(v/1000.0) for v in task['pickup_tcp_mm']))
    (out/'vora_task_animator.lua').write_text(template,encoding='utf-8')
    commands=pico_command_manifest(task)
    (out/'vora_task_pico_commands.json').write_text(json.dumps(commands,indent=2)+'\n',encoding='utf-8')
    (out/'vora_task_pico_commands.txt').write_text(
        'OFFLINE COMMAND PREVIEW — DO NOT EXECUTE ON PHYSICAL ROBOT\n'
        + '\n'.join(f'{e["index"]:02d} {e["phase"]:26s} {e["command"]}' for e in commands['events'])+'\n',
        encoding='utf-8')
    return out


def main(argv=None):
    ap=argparse.ArgumentParser(description='VORA 7.2 reusable TCP station planner. OFFLINE ONLY.')
    ap.add_argument('--library',default=str(DEFAULT_LIBRARY))
    sub=ap.add_subparsers(dest='action',required=True)
    sub.add_parser('list')
    p=sub.add_parser('plan')
    p.add_argument('pickup_id');p.add_argument('placement_id')
    p.add_argument('--current',type=float,nargs=5,default=[0]*5)
    p.add_argument('--rpm',type=float,default=0.2)
    p.add_argument('--pickup-roll',type=float,default=None)
    p.add_argument('--placement-roll',type=float,default=None)
    p.add_argument('--out',default='vora_task_output')
    a=ap.parse_args(argv)
    try:
        lib=read_registry(a.library)
        if a.action=='list':
            for key,r in sorted(lib['locations'].items()):
                print(key,':',r['label'],r['tcp_xyz_mm'],'roll',r['wrist_roll_deg'])
            return 0
        task=build_task(lib,a.pickup_id,a.placement_id,a.current,a.rpm,
                        a.pickup_roll,a.placement_roll)
        output=export_task(task,a.out)
        print('OFFLINE plan ready:',a.pickup_id,'->',a.placement_id)
        for st in task['steps']:
            print(st['name'],':',st['command'])
        print('Collision review: dofile('+_lua_path(output/'vora_task_review.lua')+')')
        print('Animator script:',output/'vora_task_animator.lua')
        print('Physical execution is disabled.')
        return 0
    except (ValueError,KeyError,RuntimeError,OSError) as e:
        print('REJECTED:',e,file=sys.stderr)
        return 2

if __name__=='__main__':
    sys.exit(main())
