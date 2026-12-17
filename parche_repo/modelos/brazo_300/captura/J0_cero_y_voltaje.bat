@echo off
cd /d "%~dp0"
echo === UNO R4: lee voltaje (E), lleva los motores a 0. MUEVE LOS MOTORES A CERO ===
python J0_cero_y_voltaje.py
pause
