@echo off
cd /d "%~dp0.."
call ..\..\modelos\brazo_395\captura\config.bat
echo ===== FASE 2.2 - RL por regiones, 39.5 cm, 14.6 g, las 5 corridas que faltan del 15/12 =====
echo Antes: masa correcta en la punta, arana inmovil en la misma pose, Arduino IDE y otros programas del puerto cerrados.
pause
powershell -NoProfile -ExecutionPolicy Bypass -Command "$env:PYTHONIOENCODING='utf-8'; %PY% -u alcanzar_brazo2.py --kit ..\..\modelos\brazo_395\captura --port %PUERTO% --objetivos-csv fase2_2\objetivos_F22_14p6g_v2_resto.csv --modo rl --masa 14.6 --inicio 950 1500 1500 %ID5% 2>&1 | ForEach-Object { $_.ToString() } | Tee-Object -Append -FilePath fase2_2\F22_14p6g_resto_AUTO_log.txt"
echo ---- FIN ----
pause
