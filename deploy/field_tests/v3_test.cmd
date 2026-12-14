@echo off
rem Robot v3 test-day menu (2026-12-15): double-click, or run from a terminal. Needs .venv_fw (pyserial).
chcp 65001 > nul
cd /d "%~dp0..\.."
if not exist ".venv_fw\Scripts\python.exe" (
  echo .venv_fw not found: see deploy\firmware\README.md
  pause
  exit /b 1
)
".venv_fw\Scripts\python.exe" deploy\field_tests\v3_menu.py
pause
