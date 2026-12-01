@echo off
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" (
  ".venv\Scripts\python.exe" vora_position_manager.py
) else (
  py -3.12 vora_position_manager.py
)
if errorlevel 1 (
 echo.
 echo Stage 10 could not launch. See README_STAGE10.md for setup.
 pause
)
