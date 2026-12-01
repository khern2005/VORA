"""VORA 7.2: offline queued transfers using any saved station as either role.

No inventory tracking: queue plans assume each specified pickup station is
occupied at that instant. Physical execution intentionally not implemented.
"""
from datetime import datetime, timezone
import csv
import json
from pathlib import Path

from vora_task_planner import (build_task, export_task, _timeline,
                               generate_collision_review, _lua_path,
                               pico_command_manifest)
from vora_stage6 import check_limits


def _normalized_pair(spec):
    if isinstance(spec,dict):
        return (spec['pickup_id'],spec['destination_id'],
                spec.get('pickup_roll'),spec.get('placement_roll'))
    if isinstance(spec,(tuple,list)) and len(spec)==2:
        return (*spec,None,None)
    if isinstance(spec,(tuple,list)) and len(spec)==4:
        return tuple(spec)
    raise ValueError('Each transfer needs a pickup_id and destination_id')


def make_sequence(library,pairs,start_joints=(0,0,0,0,0),rpm=0.2):
    if not pairs:
        raise ValueError('Queue needs at least one transfer')
    q=check_limits(start_joints,'sequence starting joint angles')
    tasks=[]
    for i,raw in enumerate(pairs,start=1):
        pickup,dest,pick_roll,place_roll=_normalized_pair(raw)
        if pickup not in library['locations'] or dest not in library['locations']:
            raise ValueError(f'Queue item {i} contains unknown location')
        try:
            task=build_task(library,pickup,dest,q,rpm,pick_roll,place_roll)
        except (ValueError,RuntimeError) as e:
            raise ValueError(f'Queue item {i} {pickup}->{dest} rejected: {e}') from e
        tasks.append(task)
        q=tuple(task['final_joints_deg'])
    return tasks


def export_sequence(tasks,directory):
    if not tasks: raise ValueError('No tasks to export')
    out=Path(directory).resolve()
    out.mkdir(parents=True,exist_ok=True)
    rows=[]; pickup_markers=[]; steps=[]; jobs=[]; events=[]
    offset=0.0
    for i,task in enumerate(tasks,start=1):
        sub=out/f'task_{i:02d}_{task["pickup_id"]}_to_{task["destination_id"]}'
        export_task(task,sub)
        local=_timeline(task)
        pickup_markers.append({'id':str(i),'xyz_mm':task['pickup_tcp_mm']})
        for t,phase,action,*angles in local:
            rows.append((round(offset+t,4),f'{i:02d}/{phase}',action,*angles,str(i)))
        offset+=local[-1][0]
        steps.extend(task['steps'])
        jobs.append({'task_number':i,'pickup_id':task['pickup_id'],
                     'destination_id':task['destination_id'],
                     'pickup_tcp_mm':task['pickup_tcp_mm'],
                     'placement_tcp_mm':task['destination_tcp_mm'],
                     'pickup_wrist_roll_deg':task['pickup_wrist_roll_deg'],
                     'placement_wrist_roll_deg':task['placement_wrist_roll_deg'],
                     'initial_joints_deg':task['initial_joints_deg'],
                     'final_joints_deg':task['final_joints_deg'],
                     'files_directory':str(sub)})
        for e in pico_command_manifest(task)['events']:
            events.append({**e,'task_number':i,'index':len(events)+1})
    file=out/'vora_sequence_timeline.csv'
    with file.open('w',encoding='utf8',newline='') as f:
        w=csv.writer(f)
        w.writerow(['time_s','phase','action','J1_deg','J2_deg','J3_deg','J4_deg','J5_deg','task_number'])
        w.writerows(rows)
    (out/'vora_sequence_review.lua').write_text(generate_collision_review({'steps':steps}),encoding='utf8')
    objects='{'+','.join('['+json.dumps(p['id'])+']={'+','.join(f'{x/1000:.9f}' for x in p['xyz_mm'])+'}' for p in pickup_markers)+'}'
    template=Path(__file__).with_name('VORA_Sequence_Animator_Template.lua').read_text(encoding='utf8')
    template=template.replace('__TIMELINE_PATH__',_lua_path(file)).replace('__OBJECT_POINTS__',objects)
    (out/'vora_sequence_animator.lua').write_text(template,encoding='utf8')
    commands={'type':'VORA_stage7_2_multi_transfer_command_preview',
              'safety_state':'OFFLINE_ONLY_DO_NOT_SEND_TO_HARDWARE',
              'firmware':'VORA Motion 4.6.2','events':events,
              'notes':['No real-world inventory or object-position updates',
                       'Each MOVEJ needs actual completion/fault handling before another command',
                       'J5 and gripper are open-loop servo targets; no force or position feedback']}
    (out/'vora_sequence_pico_commands.json').write_text(json.dumps(commands,indent=2)+'\n',encoding='utf8')
    (out/'vora_sequence_pico_commands.txt').write_text(
       'OFFLINE COMMAND PREVIEW — DO NOT EXECUTE ON PHYSICAL ROBOT\n'+
       '\n'.join(f'{e["index"]:02d} task {e["task_number"]} {e["phase"]:26s} {e["command"]}' for e in events)+'\n',
       encoding='utf8')
    manifest={'type':'VORA_Stage7_2_offline_multi_transfer',
              'generated_utc':datetime.now(timezone.utc).isoformat(),
              'reference_frame':'VORA_base','units':'mm',
              'safety_state':'OFFLINE_ONLY_NOT_APPROVED_FOR_HARDWARE',
              'number_of_tasks':len(tasks),'total_visualization_seconds':round(offset,3),
              'tasks':jobs,
              'limitations':['No object occupancy tracking; stations can be reused in any role.',
                             'J5 wrist roll only; no full gripper orientation IK.',
                             'Selected sampled collision pairs only; not physical safety clearance.',
                             'No actual servo/stepper feedback or synchronization check.']}
    (out/'vora_sequence_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf8')
    return out
