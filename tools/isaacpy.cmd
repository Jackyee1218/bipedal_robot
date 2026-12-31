@echo off
setlocal
rem Run a Python script with the Isaac Lab environment (torch, isaaclab, rsl_rl, h5py, cv2 ...).
rem Usage: tools\isaacpy.cmd script.py [args]   |   tools\isaacpy.cmd -c "print(1)"
rem Install location: the ISAACLAB_PATH environment variable if set, otherwise the first of
rem C:\isaaclab (laptop) and D:\isaaclab (desktop) that contains isaaclab.bat.
if not "%ISAACLAB_PATH%"=="" goto run
if exist "C:\isaaclab\isaaclab.bat" set "ISAACLAB_PATH=C:\isaaclab" & goto run
if exist "D:\isaaclab\isaaclab.bat" set "ISAACLAB_PATH=D:\isaaclab" & goto run
echo [isaacpy] Isaac Lab not found in C:\isaaclab or D:\isaaclab; set ISAACLAB_PATH. 1>&2
exit /b 1
:run
rem An active Anaconda or venv prompt, such as (base), would make isaaclab.bat use that Python (KeyError: EXP_PATH).
if exist "%ISAACLAB_PATH%\_isaac_sim\python.bat" set "CONDA_PREFIX=" & set "VIRTUAL_ENV="
rem Isaac Sim loads every folder in PATH that exists. This one belongs to the SYSTEM account; now and then Windows reports that it
rem exists and the start fails with WinError 5. What is left of the entry is the Windows folder.
set "PATH=%PATH:\system32\config\systemprofile\AppData\Local\Microsoft\WindowsApps=%"
call "%ISAACLAB_PATH%\isaaclab.bat" -p %*
