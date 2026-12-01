# UPDATE: Stage 10.3 is active. Read README_STAGE10_3_FAST.md for the faster TCP-box preflight and its limits.

# VORA Stage 10.2 — Compact Control Center

This is the **complete Stage 10.2 host-side source project**. It is designed for the
Pico **Motion 4.6.2** firmware you have already flashed and tested. **It does not
modify or include a replacement Pico firmware**.

## Stage 10.2: Initialize + Reset SLEEP fixes

The **Initialize / Wake** button still calls `RobotController.initialize(operator_confirmed=True)`.
There are **no new button presses, dialogs, or voice-facing function names**.
The single click now handles these Pico Motion 4.6.2 states:

- **Fresh Pico boot at calibrated physical SLEEP:** executes `CONFIRM STARTUP [RPM]`, waits for the stepper HOME result, and restores needed HOME servo setpoints.
- **Healthy Pico at saved SLEEP counts:** uses `WAKE` when eligible, otherwise `RETURN HOME ALL`; wrist and gripper finish at their HOME setpoints. No SLEEP re-teach occurs.
- **Healthy Pico already at HOME:** treats Initialize as an idempotent one-click ready action and restores servo HOME setpoints if required; no unnecessary stepper movement.
- **STOP with no latched motion fault:** releases STOP with `RESET_STOP`; if the robot is at saved SLEEP or HOME counts, resumes the appropriate startup flow and restores any disabled servo PWM.
- **Motion fault + reference uncertain + preserved calibrated HOME/LIMIT data:** invokes the **existing `set_home_reference()` recovery method**, which uses `RECOVER HOME CONFIRM [RPM]` and restores HOME servo setpoints. The one Initialize click is the operator's physical-position assertion; no second confirmation is requested.
- **Lost/unknown joint reference, disabled drivers, or manual JOG after an uncertain fault:** does **not** guess the position or silently redefine HOME. Physically align the robot at calibrated HOME and use **Set HOME** in Manual / Recovery.

**Important physical assumption:** Recovery to HOME from a latched motion fault depends on retained **open-loop** counts. Only press Initialize for such recovery if the robot's actual physical pose still agrees with those counts and the route is clear; a lost-step event cannot be detected or corrected automatically without sensors. There is no additional checkbox, but the operator remains responsible for this assessment.

**Reset SLEEP (current pose)** records the current software step counts with `SET SLEEP ALL` **without any requirement that HOME or limits be set**, consistent with Pico Motion 4.6.2. It neither sends `SET HOME ALL` nor overwrites HOME. The Pico itself rejects SLEEP capture while a motion fault is latched. In that case use **Initialize** for eligible retained-coordinate recovery, or manual **Set HOME** if recovery cannot be trusted; then move into the desired physically supported SLEEP pose and press **Reset SLEEP**.

Do **not** click Reset SLEEP while physically at HOME unless you intentionally want HOME and SLEEP to become the same pose. Do **not** click Initialize while a faulted robot has physically shifted relative to its retained pulse counts.

This update does not modify the Pico firmware, the collision planner, transfer sequencing, joint enable controls, or the voice API. Successful transfers still return HOME automatically.

## What's changed from Stage 9.1

- **Position Library:** One shared saved-location list, supporting TCP or five-joint
  targets. The redundant offline **Build Transfers from Saved Locations** panel is
  removed. Joint sequencing and approach-pose fields remain available behind
  **Show optional approach pose and joint sequencing**.
- **Live Robot Control:** Connect, Initialize/Wake, HOME, SLEEP, direct joint and XYZ
  motion, saved location movement/transfer, gripper, capture-to-library, STOP.
  Normal button presses don't require a second checkbox/dialog or a separate
  **Confirm Reference** action.
- **Manual / Recovery:** JOG ±5°, FIND, individual stepper driver ENABLE/DISABLE,
  Release STOP, Recover HOME, manual Set HOME, servo setpoints, diagnostics and STOP.
  JOG and FIND work during normal operation as well as in recovery.
- **Firmware defaults:** Motion at **5 RPM**, JOG/FIND at **2 RPM**, wake/park
  at **2 RPM**, read from Motion 4.6.2 `CAPABILITIES` when available. User-selected
  changes via `configure_speeds()` are still supported. Stage 10 does **not**
  impose extra host-side speed caps; existing firmware limits still apply.
- **Reset SLEEP (Stage 10.2):** A single button in Manual / Recovery records the
  robot's **current** step counts and settled servo setpoints as SLEEP, using
  Motion 4.6.2 `SET SLEEP ALL`. This action does not execute `SET HOME`, alter
  HOME or working joint limits, or require an additional confirmation action.
  Only use it while the arm is physically in the intended supported SLEEP pose.
  A captured SLEEP reference is volatile and may be lost on Pico reset.
- **Return HOME after transfers (Stage 10.2):** Every live `transfer()` or
  `transfer_queue()` includes a return-to-HOME leg after its final retract.
  That leg is included in the same preflight, export, and continuous MOVEJ
  execution. Queued transfers return HOME once after the whole queue, not
  between objects. No unreviewed return motion is attempted after STOP/fault.

## Before starting — copy your personal calibration files

The original ZIPs provided to ChatGPT **do not include your exported calibrated**
`vora_collision_model.npz`. Stage 10 does not invent a replacement.

From the previously working Stage 9/9.1 folder, copy into this Stage 10 folder:

- `vora_collision_model.npz` — required for standalone automatic collision preflight.
- `vora_locations.json` — your actual saved locations (replace included examples).

If the mesh file is absent or fails validation, planned physical movements are
rejected automatically. The program does not silently bypass the preflight.

## Windows setup (Python 3.12, recommended)

1. Extract the ZIP to a new folder named `VORA_Stage10`.
2. Open PowerShell in that folder and run:

   ```powershell
   py -3.12 -m venv .venv
   .\.venv\Scripts\python.exe -m pip install -r requirements_pi.txt
   ```

   The first command creates an isolated Python 3.12 environment. The second
   installs numpy, scipy, pyserial and python-fcl. You do not need the optional
   CoppeliaSim remote API package for daily Stage 10 operation.
3. Run `Start_VORA_Position_Manager.bat` or:

   ```powershell
   .\.venv\Scripts\python.exe vora_position_manager.py
   ```

4. Test the portable model if your calibrated file is present:

   ```powershell
   .\.venv\Scripts\python.exe vora_portable_review.py validate
   ```

5. To run offline host tests: `Run_Offline_Tests.bat`.

## Pi 5 (64-bit OS, graphical desktop)

```bash
cd ~/VORA_Stage10
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements_pi.txt
python vora_portable_review.py validate
python vora_position_manager.py
```

Install `python3-venv` and `python3-tk` with your Linux package manager if absent.
Use a compatible 64-bit Python version with a published Python-FCL ARM64 wheel.
Do not copy the Windows `.venv` to the Pi. For headless voice control, the
separately developed voice service may reuse `RobotController` methods without
launching Tkinter. Only **one** process may own the Pico USB serial device.

## Normal use

1. Power and support the robot as required, connect the Pico USB cable, open the app.
2. **Connect** to the selected COM/tty device.
3. With the robot physically in its intended, supported SLEEP pose, click
   **Initialize / Wake**. That action is your operator assertion of the starting
   pose. The GUI waits for the firmware's settled software HOME result and then
   allows normal commands; it does not perform a second confirmation step.
4. Use **MOVE JOINTS**, **MOVE XYZ**, **MOVE TO**, **TRANSFER**, or gripper controls.
   Automatic limit, keep-out, sampled mesh checking, and Pico fault handling remain.
   After a successful **TRANSFER** (including a transfer queue), the controller
   automatically moves to joint HOME (0, 0, 0, 0, 0).
5. Click **HOME** for a planned move to joint-zero, or **SLEEP** for supported
   parking via HOME.
6. Use **SOFTWARE STOP** to request interruption. A software STOP is **not**
   an electrical emergency power disconnect.

**The robot has no absolute joint encoders.** Software HOME means the controller
reached the expected pulse coordinates; it does not independently prove physical
alignment. If it did not move correctly, use supervised recovery rather than
trusting the calculated position.

## Manual / Recovery

- **JOG −5° / +5°:** Firmware JOG command at its configured default speed.
- **FIND:** The existing firmware's test movement/return routine.
- **ENABLE / DISABLE:** Sends the matching driver control command for one of the
  four steppers. This can release motor holding torque, depending on the installed
  driver; support the arm. Changing enable states invalidates automatic position
  reference because the arm could move without counted STEP pulses.
- **Release STOP:** Unlatches STOP flags; it does not reset a motion fault.
- **Recover HOME:** Existing `set_home_reference()` uses the Motion 4.6.2
  preserved-reference recovery routine when eligible, otherwise the manual
  re-zero path. Do this only when the actual joint pose is known.
- **Set HOME (re-zero):** At the physically aligned CAD HOME pose, sends existing
  `SET HOME ALL` and restores the working limits, and accepts that operator
  calibration in the session. This is not a command to move the arm home.
- **Reset SLEEP (current pose):** At the intended physical supported parking pose,
  press once to store current software step counts and servo setpoints using
  `SET SLEEP ALL`. This updates SLEEP independently of HOME. Afterward normal
  **SLEEP** and **Initialize / Wake** operate with the newly recorded pose.
  The firmware still stores this SLEEP capture in RAM, not permanent flash.

The live `RobotController` API and public method names are preserved for voice
integration (`initialize`, `move_joints`, `move_xyz`, `transfer`, `manual_motion`,
`set_home_reference`, `request_stop`, etc.). New: `set_stepper_enabled(joint, bool)`.

## Notes / limitations

- Pico Motion 4.6.2 is required; earlier firmware will fail the version handshake.
- Motor movement is open-loop. Driver-enable changes and faults can invalidate
  the reference. A physical reference cannot be recreated from pulse counts alone.
- Preflight checks sampled selected mesh pairs and the central TCP keep-out;
  they are not full swept-volume, environment, human, cable or load checks.
- Saved demo stations are illustrative, not real pickup locations.
- No speech recognition service is included here; the existing controller
  is callable from the separately developed voice application.
- `Reset SLEEP` requires a known, physically supported parking pose. It records
  open-loop counts, not an encoder-verified physical pose. **Set HOME** alone
  does not capture SLEEP. Servo PWM must be initialized and settled for the
  sleep reference to be usable for parking.
- If COM access is denied, close any other serial monitor or voice service that
  holds the Pico port. One process at a time.

## Testing

`test_stage10.py` and `test_stage10_1.py` cover defaults, single-action
initialization, manual JOG/FIND, enable/disable, independent SLEEP reference
recording, and automatic return-to-HOME after one or multiple transfers using a
simulated Pico. They do **not** prove physical robot behavior. Verify the new
SLEEP and transfer-return actions at the robot before routine use.

## Regression tests for the one-click startup change

Run `python test_stage10_2.py` alongside the Stage 10 and 10.1 tests. The new suite includes eligible retained-coordinate recovery, refusal to move from a missing reference, RESET_STOP from a valid SLEEP pose, repeated initialization at HOME, and independent SLEEP capture before HOME calibration. Tests use simulated Pico state; they do **not** verify the robot's physical pose, loads, or collision clearance.
