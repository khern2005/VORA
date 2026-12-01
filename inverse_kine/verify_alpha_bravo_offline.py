#!/usr/bin/env python3
"""Offline smoke check of Alpha/Bravo both directions, without a serial connection.

Uses FakeWithAccel from the supplied Stage 10.3 test suite.
"""
from pathlib import Path
import tempfile
from vora_controller import RobotController
from vora_position_library import load_library,DEFAULT_LIBRARY
from test_stage10_3_fast import FakeWithAccel

library=load_library()
print('Location source:', Path(DEFAULT_LIBRARY).resolve())
print('Available stations:', list(library['locations']))
if not {'alpha','bravo'}.issubset(library['locations']):
    raise SystemExit('ERROR: Alpha and Bravo must both exist in the active station library.')
for src,dest in [('alpha','bravo'),('bravo','alpha')]:
    with tempfile.TemporaryDirectory() as d:
        pico=FakeWithAccel()
        controller=RobotController(output=d,client_factory=lambda port:(pico,{}),
                                  log=lambda msg:None,sleep=lambda secs:None)
        controller.connect('FAKE_PICO_NO_HARDWARE')
        controller.initialize(operator_confirmed=True)
        preview=controller.plan_transfer(library,src,dest)
        names=[step['name'] for step in controller.pending[1]]
        assert any(name=='return_HOME_after_transfer' for name in names), names
        assert preview.goal==(0.0,0.0,0.0,0.0,0.0), preview.goal
        result=controller.execute(preview,operator_confirmed=True)
        assert result==(0.0,0.0,0.0,0.0,0.0),result
        print(f'PASS {src} -> {dest}: {len(names)} steps, final HOME (fake controller only)')
print('PASS: no real hardware opened. Physical path and excluded box are NOT validated.')
print('NOTE: Stock Stage 10.3 does not close the gripper after returning HOME.')
