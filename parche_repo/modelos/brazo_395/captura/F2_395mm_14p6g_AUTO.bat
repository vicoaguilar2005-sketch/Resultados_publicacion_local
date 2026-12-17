@echo off
cd /d "%~dp0"
call config.bat
echo ===== FASE 2.1 - 39.5 cm - HISTERESIS + JACOBIANO, 14.6 g (~17 min). MUEVE LOS MOTORES =====
powershell -NoProfile -Command "$t=[IO.File]::ReadAllText((Join-Path (Get-Location) 'guion_F2_395.csv')) -replace '\r?\n', ([string][char]13+[char]10); $h=(([BitConverter]::ToString([Security.Cryptography.SHA1]::Create().ComputeHash([Text.Encoding]::ASCII.GetBytes($t)))) -replace '-','').Substring(0,12).ToLower(); if ($h -ne 'c62b57da3b0c') { Write-Host ('ERROR guion sha1 (con fin de linea CRLF) ' + $h + ' : no es el guion del protocolo'); exit 1 } else { Write-Host 'Guion OK c62b57da3b0c' }"
if errorlevel 1 exit /b 1
powershell -NoProfile -ExecutionPolicy Bypass -Command "$env:PYTHONIOENCODING='utf-8'; %PY% -u captura_v5.py --port %PUERTO% --masa-g 14.6 --guion guion_F2_395.csv %ID5% --volt-min %VOLT_MIN% 2>&1 | ForEach-Object { $_.ToString() } | Tee-Object -FilePath F2_14p6g_log.txt; $u=(Get-ChildItem captura_v5 -Directory | Where-Object {$_.Name -notlike 'SIM_*'} | Sort-Object LastWriteTime -Descending | Select-Object -First 1).FullName; Write-Host ('Revisando ' + $u); %PY% -u revisar_captura_v5.py $u 2>&1 | ForEach-Object { $_.ToString() } | Tee-Object -Append -FilePath F2_14p6g_log.txt"
echo ---- FIN ----
pause
