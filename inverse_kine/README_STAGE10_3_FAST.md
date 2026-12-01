# VORA Stage 10.3 — Fast TCP-box MOVEJ

## Why pre-command latency should drop
Stage 10.2 launched a new Python process for every execute() call and rebuilt
python-fcl mesh BVH models before inspecting hundreds of samples. Stage 10.3
instead uses FK and an in-process TCP exclusion-box check. It no longer runs
mesh collision preflight by default. The normal MOVEJ and physical motor loop
are unchanged. Start/recovery and automatic transfer return-HOME are unchanged.

## Workspace box (YOU MUST SET THIS FOR YOUR ROBOT)
Edit **vora_workspace_box.json** at the root of this folder:

    x_min, x_max, y_min, y_max, z_min, z_max

All units are millimeters relative to VORA_base. Values shipped are a
conservative **rectangular envelope** around the older central 250-mm-radius
cylinder for z<=425 mm, NOT a newly verified safe workspace. The box is an
**excluded volume**: TCP points within all three ranges are rejected, including
points on its faces. The box may prohibit more positions than the old cylinder.
Restart the controller after editing the file.

## Execution
- move_joints(...) and joint-mode saved locations use FK only, NOT IK.
- TCP/XYZ requests and TCP-mode saved locations still use numerical IK.
- The control system checks FK TCP points along nominal 2-degree sampled
  joint paths and a simplified independent-axis acceleration/timing estimate.
- If any sampled TCP is inside the configured box, the entire plan is rejected.
- No FCL or simulator subprocess is launched during live execution.
- Individual MOVEJ phases and joint group sequencing behave exactly as before.
- Transfer / transfer_queue still append the final HOME movement.
- Existing public RobotController method signatures are unchanged.

## Limitations
This mode DOES NOT CHECK self-collision, arm-link clearance, carried object
geometry, obstacles, people, or cable routing. TCP-only tests cannot guarantee
collision avoidance even if every sampled TCP is outside the box. The actual
Pico trajectory can differ from both modeled paths. Keep a physical stop or
power cutoff accessible, supervise first trials, and use low-risk empty-gripper
movements to validate the new box.

## Dependencies and optional collision tools
Normal Pi operation: `pip install -r requirements_pi.txt` (numpy, scipy,
pyserial). `python-fcl` is no longer needed to run Stage 10.3.

For separate off-line 3D mesh tests, install
`pip install -r requirements_optional_mesh.txt`, provide your calibrated
`vora_collision_model.npz`, and run `python vora_portable_review.py validate`.
These optional mesh tools do not run in the fast live path.

## Installation
Extract all files into a new Stage 10.3 folder. Transfer your current saved
`vora_locations.json`. Your previously calibrated `.npz` may be retained for
optional review, but is not used during fast MOVEJ execution.

## Test (no hardware)
Run `python test_stage10_3_fast.py` before first robot movement.
The tests use a fake Pico and never send motor pulses.
