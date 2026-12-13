@echo off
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
call "%ISAACLAB_PATH%\isaaclab.bat" -p %*
