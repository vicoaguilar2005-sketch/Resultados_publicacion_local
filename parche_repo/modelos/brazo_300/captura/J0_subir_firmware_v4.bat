@echo off
cd /d "%~dp0"
rem Sube firmware/brazo_300/mover_3_motores_v4 al UNO R4 WiFi. Cambia COM3 si el puerto es otro (ver Administrador de dispositivos).
set PUERTO_UNO=COM3
set CLI="%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
set SKETCH=..\..\..\firmware\brazo_300\mover_3_motores_v4
echo === Subir mover_3_motores_v4 al UNO R4 WiFi (no mueve motores) === > J0_subir_firmware_log.txt
%CLI% version >> J0_subir_firmware_log.txt 2>&1
%CLI% board list >> J0_subir_firmware_log.txt 2>&1
%CLI% compile --fqbn arduino:renesas_uno:unor4wifi %SKETCH% >> J0_subir_firmware_log.txt 2>&1
if errorlevel 1 (echo COMPILACION FALLO >> J0_subir_firmware_log.txt & goto fin)
%CLI% upload --fqbn arduino:renesas_uno:unor4wifi -p %PUERTO_UNO% %SKETCH% >> J0_subir_firmware_log.txt 2>&1
if errorlevel 1 (echo SUBIDA FALLO >> J0_subir_firmware_log.txt) else (echo SUBIDA OK >> J0_subir_firmware_log.txt)
:fin
type J0_subir_firmware_log.txt
pause
