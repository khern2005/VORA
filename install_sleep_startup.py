#!/usr/bin/env python3
"""Small, fail-closed VORA update: supervised SLEEP startup before readiness check.
No robot is connected or moved by this installer.
"""
from pathlib import Path
from datetime import datetime
import ast
import shutil
import sys

ROOT = Path(__file__).resolve().parent
# The file is intended to run from ~/vora/ with the script copied there.
voice = Path('inverse_kine/vora_voice_stage9_unified.py')
if not voice.is_file():
    raise SystemExit('Run this installer from ~/vora (missing inverse_kine/vora_voice_stage9_unified.py)')

source = voice.read_text()
old = '''        state = robot.connect(PORT)
        connected = True
        validate_status(state)
        print("\\nSOFTWARE JOINT ANGLES (not encoder measurements):")'''
new = '''        state = robot.connect(PORT)
        connected = True
        # Fresh boot: unhomed steppers are expected at calibrated SLEEP, not READY.
        # Stage 9 validates its own SLEEP calibration and startup conditions.
        joints = ("base", "shoulder", "elbow", "wrist")
        if not all(state["joints"][j].get("homed") for j in joints):
            motion = state.get("motion", {})
            if motion.get("fault") or motion.get("fault_details") or motion.get("active"):
                raise RuntimeError("Motion fault/active: recover before SLEEP initialization")
            if not state.get("hardware_motion_enabled") or any(
                state["joints"][j].get("stopped") or
                not state["joints"][j].get("enabled") or
                state["joints"][j].get("pulse_backend") != "software"
                for j in joints
            ):
                raise RuntimeError("STOP, disabled motor, or backend issue: recover before startup")
            print("\\nVORA reports unhomed joints: this may be a fresh SLEEP startup.")
            print("Stage 9 initialize() may physically move SLEEP -> HOME.")
            print("Do NOT confirm if the pose is unknown or a motor/driver fault remains.")
            print("Check physical calibrated SLEEP including both servos; no payload;")
            print("arm supported; full motion path clear; independent cutoff accessible.")
            if input("Physically at calibrated SLEEP and safe to initialize? Type SLEEP VERIFIED: ").strip() != "SLEEP VERIFIED":
                print("Canceled: no initialization requested")
                return
            robot.initialize(operator_confirmed=True)
            state = robot.status()
            print("\\nInitialization finished according to software. Verify physical HOME below.")
        validate_status(state)
        print("\\nSOFTWARE JOINT ANGLES (not encoder measurements):")'''
if old not in source or source.count(old) != 1:
    if 'Physically at calibrated SLEEP and safe to initialize?' in source:
        print('SLEEP startup prompt already installed. Nothing changed.')
        sys.exit(0)
    raise SystemExit('Voice file differs from expected version. No changes made; manual merge required.')
modified = source.replace(old, new, 1)
ast.parse(modified, filename=str(voice))
archive = Path('_archive') / 'voice_before_sleep_startup' / datetime.now().strftime('%Y%m%d_%H%M%S')
archive.mkdir(parents=True, exist_ok=False)
shutil.copy2(voice, archive / voice.name)
tmp = voice.with_suffix('.py.tmp')
tmp.write_text(modified)
tmp.replace(voice)
print('Updated:', voice)
print('Backup:', archive / voice.name)
print('No hardware connected or moved by installer.')
