@echo off
cd /d "%~dp0"
call config.bat
rem Uso: J1_395mm_captura_completa_AUTO.bat 27   (la masa en g como argumento). La referencia no lleva argumento.
echo ===== FASE 1 - 39.5 cm - masa %1 g. MUEVE LOS MOTORES =====
powershell -NoProfile -Command "$t=[IO.File]::ReadAllText((Join-Path (Get-Location) 'guion_v5.csv')) -replace '\r?\n', ([string][char]13+[char]10); $h=(([BitConverter]::ToString([Security.Cryptography.SHA1]::Create().ComputeHash([Text.Encoding]::ASCII.GetBytes($t)))) -replace '-','').Substring(0,12).ToLower(); if ($h -ne '56349d781f40') { Write-Host ('ERROR guion sha1 (con fin de linea CRLF) ' + $h + ' : no es el guion del protocolo'); exit 1 } else { Write-Host 'Guion OK 56349d781f40' }"
if errorlevel 1 exit /b 1
powershell -NoProfile -ExecutionPolicy Bypass -Command "$env:PYTHONIOENCODING='utf-8'; %PY% -u captura_v5.py --port %PUERTO% --masa-g %1 --guion guion_v5.csv %ID5% --volt-min %VOLT_MIN% 2>&1 | ForEach-Object { $_.ToString() } | Tee-Object -FilePath J1_captura_log.txt; $u=(Get-ChildItem captura_v5 -Directory | Where-Object {$_.Name -notlike 'SIM_*'} | Sort-Object LastWriteTime -Descending | Select-Object -First 1).FullName; %PY% -u revisar_captura_v5.py $u 2>&1 | ForEach-Object { $_.ToString() } | Tee-Object -Append -FilePath J1_captura_log.txt; %PY% -u sincronizar_v5.py $u 2>&1 | ForEach-Object { $_.ToString() } | Tee-Object -Append -FilePath J1_captura_log.txt"
echo ---- FIN ----
pause
