@echo off
cd /d "%~dp0"
call config.bat
echo === Diagnostico ESP32: puertos, version del firmware y voltaje/temperatura de los servos (NO mueve motores) ===
%PY% J0_diag_esp32.py
echo.
echo ---- Listo. Puedes cerrar. ----
pause
