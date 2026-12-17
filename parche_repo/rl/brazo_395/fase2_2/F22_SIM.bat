@echo off
cd /d "%~dp0.."
call ..\..\modelos\brazo_395\captura\config.bat
echo ===== FASE 2.2 - RL por regiones, 39.5 cm, SIMULADO (no mueve nada; usa la camara) =====
echo Antes: masa correcta en la punta, arana inmovil en la misma pose, Arduino IDE y otros programas del puerto cerrados.
pause
powershell -NoProfile -ExecutionPolicy Bypass -Command "$env:PYTHONIOENCODING='utf-8'; %PY% -u alcanzar_brazo2.py --kit ..\..\modelos\brazo_395\captura --port %PUERTO% --objetivos-csv fase2_2\objetivos_F22_0g_v2.csv --modo rl --masa 0 --inicio 950 1500 1500 %ID5% --simular 2>&1 | ForEach-Object { $_.ToString() } | Tee-Object -Append -FilePath fase2_2\F22_SIM_log.txt"
echo ---- FIN ----
pause
