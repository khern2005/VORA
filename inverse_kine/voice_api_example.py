"""Read-only, headless example. No motion or automatic reference confirmation."""
import argparse
from vora_controller import RobotController
from vora_position_library import load_library


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--port',required=True);a=p.parse_args()
    robot=RobotController(); robot.connect(a.port)
    try:
        print(robot.status())
        print('Saved station IDs:', list(load_library()['locations']))
        # After genuine physical confirmation and supervised authorization:
        # robot.initialize(operator_confirmed=authorized_sleep)
        # robot.confirm_reference(operator_confirmed=authorized_home)
        # robot.configure_speeds(motion=selected_rpm)
        # robot.transfer(load_library(), pickup_id, destination_id,
        #                operator_confirmed=authorized_motion)
    finally:robot.disconnect()

if __name__=='__main__':main()
