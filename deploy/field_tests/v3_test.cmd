@echo off
rem Robot v3 menu: check, hang walk, or floor walk. Needs .venv_fw (pyserial).
setlocal
chcp 65001 > nul
set "PYTHONIOENCODING=utf-8"
cd /d "%~dp0..\.."
if not exist ".venv_fw\Scripts\python.exe" (
  echo .venv_fw not found: see deploy\firmware\README.md
  pause
  exit /b 1
)
".venv_fw\Scripts\python.exe" -u deploy\field_tests\v3_menu.py
pause
