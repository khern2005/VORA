@echo off
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" (
  ".venv\Scripts\python.exe" test_stage10.py
  ".venv\Scripts\python.exe" test_stage10_1.py
) else (
  py -3.12 test_stage10.py
  py -3.12 test_stage10_1.py
)
pause
