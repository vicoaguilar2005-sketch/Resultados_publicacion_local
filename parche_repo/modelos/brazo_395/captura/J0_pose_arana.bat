@echo off
cd /d "%~dp0"
call config.bat
rem Opcional: agrega la referencia, ej.  %PY% J0_pose_arana.py 42.2 76.3 88.4
%PY% J0_pose_arana.py %*
pause
