"""Three focused Stage 7.2 OFFLINE tests. No simulator or motors are connected."""
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from vora_position_library import (load_library, upgrade_legacy_library,
                                   save_library, set_location, remove_location)
from vora_position_manager import parse_xyz_text
from vora_task_planner import build_task, export_task, pico_command_manifest
from vora_task_sequence import make_sequence, export_sequence


def expect_value_error(fn, part=None):
    try:
        fn()
    except ValueError as e:
        if part and part not in str(e): raise AssertionError('Wrong rejection: '+str(e))
        return
    raise AssertionError('Invalid input was accepted')


def test_library():
    # Old split source and destination lists merge into one; retain conflicting IDs.
    legacy={'frame':'VORA_base','units':'mm',
            'objects':{'shared':{'spoken_name':'Original source','pickup_tcp_mm':[112.818,-28.171,584.222],'approach_z_mm':40}},
            'destinations':{'shared':{'spoken_name':'Original destination','place_tcp_mm':[-61.471,28,652.363],'approach_z_mm':40}}}
    converted,notes=upgrade_legacy_library(legacy)
    assert set(converted['locations'])=={'shared','shared_place'}
    assert notes and converted['locations']['shared']['gripper_close_us']==2500
    with TemporaryDirectory() as d:
        file=Path(d)/'vora_locations.json'
        file.write_text(json.dumps(legacy),encoding='utf8')
        updated=load_library(file,auto_upgrade=True)
        assert (Path(d)/'vora_locations.backup.json').exists()
        assert updated==load_library(file)
        rec=updated['locations']['shared']
        rec['wrist_roll_deg']=15
        changed=set_location(updated,'shared',rec)
        save_library(changed,file)
        assert load_library(file)['locations']['shared']['wrist_roll_deg']==15
        changed=remove_location(changed,'shared_place')
        assert 'shared_place' not in changed['locations']
        assert parse_xyz_text('X=-97 Y=28 Z=470')==[-97,28,470]
        expect_value_error(lambda:set_location(changed,'bad ID',rec))
        rec['wrist_roll_deg']=150
        expect_value_error(lambda:set_location(changed,'shared',rec),'wrist roll')
    print('PASS 1: one library, backwards migration/backup, editing & validation')


def test_task():
    lib=load_library()
    a=lib['locations']['demo_cube'].copy()
    a['gripper_close_us']=2150
    a['gripper_open_us']=850
    lib=set_location(lib,'demo_cube',a)
    b=lib['locations']['demo_tray'].copy()
    b['gripper_open_us']=900
    lib=set_location(lib,'demo_tray',b)
    task=build_task(lib,'demo_cube','demo_tray',(0,0,0,0,0),4.5,15,-10)
    commands=pico_command_manifest(task)['events']
    kinds=[p['type'] for p in task['steps']]
    assert kinds.count('move')==6
    assert all(st['plan']['max_rpm']==4.5 and float(st['command'].split()[-1])==4.5 for st in task['steps'] if st['type']=='move')
    assert kinds.count('wrist_servo')==2
    assert [s['command'] for s in task['steps'] if s['type']=='gripper']==[
        'GRIPPER US 850','GRIPPER US 2150','GRIPPER US 900']
    assert [s['command'] for s in task['steps'] if s['type']=='wrist_servo']==[
        'WRIST_SERVO ANGLE 105','WRIST_SERVO ANGLE 80']
    assert len(commands)==11
    assert all(abs(st['plan']['goal_joints_deg'][4]-15)<1e-5 for st in task['steps'] if st['name']=='descend_to_pickup')
    assert abs(task['final_joints_deg'][4]+10)<1e-6
    with TemporaryDirectory() as d:
        out=export_task(task,d)
        assert 'DO NOT EXECUTE' in (out/'vora_task_pico_commands.txt').read_text()
        assert 'WRIST_SERVO ANGLE 105' in (out/'vora_task_pico_commands.txt').read_text()
        assert 'sim.checkCollision' in (out/'vora_task_review.lua').read_text()
        assert 'orient_for_placement' in (out/'vora_task_review.lua').read_text()
        assert 'sysCall_actuation' in (out/'vora_task_animator.lua').read_text()
        timeline=list(csv.DictReader((out/'vora_task_timeline.csv').open()))
        assert any(row['action']=='WRIST' for row in timeline)
    print('PASS 2: custom wrist roll & PWM, six FK/IK legs, explicit read-only Pico command preview')


def test_queue_and_safety():
    lib=load_library()
    # Reuse a location as pickup THEN placement in the same queue, and reverse roles.
    pairs=[{'pickup_id':'demo_cube','destination_id':'demo_tray',
            'pickup_roll':15,'placement_roll':-10},
           {'pickup_id':'demo_tray','destination_id':'demo_cube',
            'pickup_roll':-10,'placement_roll':0}]
    tasks=make_sequence(lib,pairs,(0,0,0,0,0))
    assert len(tasks)==2
    assert tasks[0]['destination_id']==tasks[1]['pickup_id']
    assert tasks[0]['final_joints_deg']==tasks[1]['initial_joints_deg']
    with TemporaryDirectory() as d:
        out=export_sequence(tasks,d)
        manifest=json.loads((out/'vora_sequence_manifest.json').read_text())
        assert manifest['number_of_tasks']==2
        assert 'OFFLINE_ONLY' in manifest['safety_state']
        assert len(list(csv.DictReader((out/'vora_sequence_timeline.csv').open())))>20
        assert 'WRIST' in (out/'vora_sequence_timeline.csv').read_text()
        assert 'sysCall_actuation' in (out/'vora_sequence_animator.lua').read_text()
        assert 'sim.checkCollision' in (out/'vora_sequence_review.lua').read_text()
        assert len(json.loads((out/'vora_sequence_pico_commands.json').read_text())['events'])>=18
    bad=set_location(lib,'bad_base',{'label':'Forbidden','tcp_xyz_mm':[-87.127,31.336,220.199],
                    'approach_z_mm':40,'wrist_roll_deg':0,'gripper_close_us':2500,
                    'gripper_open_us':800,'note':''})
    expect_value_error(lambda:build_task(bad,'bad_base','demo_tray',(0,0,0,0,0)),'KEEP-OUT')
    print('PASS 3: reversible reusable stations, continuous queued joints, keep-out rejection')


if __name__=='__main__':
    test_library()
    test_task()
    test_queue_and_safety()
    print('ALL THREE OFFLINE TESTS PASS. No robot movement was commanded.')
