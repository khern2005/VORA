"""VORA 7.2 headless editor for a unified TCP location library."""
import argparse
from pathlib import Path
import sys
from vora_position_library import DEFAULT_LIBRARY,load_library,set_location,remove_location,save_library


def main(argv=None):
    ap=argparse.ArgumentParser(description='VORA saved station library (either pickup or placement)')
    ap.add_argument('--library',default=str(DEFAULT_LIBRARY))
    sub=ap.add_subparsers(dest='cmd',required=True)
    sub.add_parser('list')
    sub.add_parser('upgrade',help='Upgrade Stage 7.1 positions preserving original backup')
    save=sub.add_parser('save')
    save.add_argument('id');save.add_argument('x',type=float);save.add_argument('y',type=float);save.add_argument('z',type=float)
    save.add_argument('--label',default=None);save.add_argument('--approach',type=float,default=50.0)
    save.add_argument('--roll',type=float,default=0.0)
    save.add_argument('--close-us',type=int,default=2500)
    save.add_argument('--open-us',type=int,default=800)
    save.add_argument('--note',default='')
    # Save a joint-defined station without entering its derived TCP coordinates.
    j=sub.add_parser('save-joints',help='Save exact J1..J5; derived XYZ stored automatically')
    j.add_argument('id'); j.add_argument('angles',nargs=5,type=float)
    j.add_argument('--label',default=None);j.add_argument('--approach',type=float,default=50.0)
    j.add_argument('--approach-joints',nargs=5,type=float,default=None)
    j.add_argument('--approach-order',default='')
    j.add_argument('--contact-order',default='')
    j.add_argument('--retract-order',default='')
    j.add_argument('--close-us',type=int,default=2500)
    j.add_argument('--open-us',type=int,default=800)
    j.add_argument('--note',default='')
    for flag in ('approach-order','contact-order','retract-order'):
        save.add_argument('--'+flag,default='')
    save.add_argument('--approach-joints',nargs=5,type=float,default=None)
    delete=sub.add_parser('delete');delete.add_argument('id')
    a=ap.parse_args(argv)
    try:
        lib=load_library(a.library,auto_upgrade=(a.cmd=='upgrade'))
        if a.cmd=='upgrade': print('Library current:',Path(a.library).resolve());return 0
        if a.cmd=='list':
            for k,v in sorted(lib['locations'].items()):
                print(f'{k:22} {v["label"]:24} {v.get("pose_mode","tcp")} XYZ={v["tcp_xyz_mm"]} joints={v.get("joint_angles_deg")}')
            return 0
        if a.cmd in ('save','save-joints'):
            is_joint=a.cmd=='save-joints'
            data={'label':a.label or a.id.replace('_',' '),
                  'pose_mode':'joints' if is_joint else 'tcp',
                  'joint_angles_deg':a.angles if is_joint else None,
                  'tcp_xyz_mm':None if is_joint else [a.x,a.y,a.z],
                  'approach_z_mm':a.approach, 'wrist_roll_deg':a.angles[4] if is_joint else a.roll,
                  'approach_joint_angles_deg':a.approach_joints,
                  'approach_order':a.approach_order,
                  'contact_order':a.contact_order,
                  'retract_order':a.retract_order,
                  'gripper_close_us':a.close_us, 'gripper_open_us':a.open_us,
                  'note':a.note}
            lib=set_location(lib,a.id,data)
        else: lib=remove_location(lib,a.id)
        save_library(lib,a.library)
        print('Saved:',Path(a.library).resolve())
        return 0
    except (ValueError,KeyError,OSError) as e:
        print('ERROR:',e,file=sys.stderr)
        return 2

if __name__=='__main__':sys.exit(main())
