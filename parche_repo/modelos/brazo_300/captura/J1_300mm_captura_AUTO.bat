@echo off
cd /d "%~dp0"
rem Uso: J1_300mm_captura_AUTO.bat MASA [DESDE_INDICE] [SEGUNDOS]
rem   referencia 0 g de 10 min:  J1_300mm_captura_AUTO.bat 0 0 600
rem   captura completa 14.6 g:   J1_300mm_captura_AUTO.bat 14.6
rem   continuar tras un corte:   J1_300mm_captura_AUTO.bat 14.6 648   (indice que imprime el programa al cortarse)
set MASA=%1
set DESDE=%2
if "%DESDE%"=="" set DESDE=0
set SEG=%3
if "%SEG%"=="" set SEG=0
echo ===== FASE 1 - 30 cm - masa %MASA% g, desde indice %DESDE%. MUEVE LOS MOTORES =====
powershell -NoProfile -Command "$t=[IO.File]::ReadAllText((Join-Path (Get-Location) 'guion_v4.0_vel1200.csv')) -replace '\r?\n', ([string][char]13+[char]10); $h=(([BitConverter]::ToString([Security.Cryptography.SHA1]::Create().ComputeHash([Text.Encoding]::ASCII.GetBytes($t)))) -replace '-','').Substring(0,12).ToLower(); if ($h -ne '49962a48c0e6') { Write-Host ('ERROR guion sha1 (con fin de linea CRLF) ' + $h + ' : no es el guion del protocolo'); exit 1 } else { Write-Host 'Guion OK 49962a48c0e6' }"
if errorlevel 1 exit /b 1
powershell -NoProfile -ExecutionPolicy Bypass -Command "$env:PYTHONIOENCODING='utf-8'; python -u captura_v4.py --port auto --masa-g %MASA% --desde-indice %DESDE% --solo-segundos %SEG% --guion guion_v4.0_vel1200.csv --final 550 2500 2500 --sin-offset-id5 2>&1 | ForEach-Object { $_.ToString() } | Tee-Object -FilePath J1_300_log.txt; $u=(Get-ChildItem captura_v4 -Directory | Where-Object {$_.Name -notlike 'SIM_*'} | Sort-Object LastWriteTime -Descending | Select-Object -First 1).FullName; python -u revisar_captura_v4.py $u 2>&1 | ForEach-Object { $_.ToString() } | Tee-Object -Append -FilePath J1_300_log.txt; python -u sincronizar_v4.py $u 2>&1 | ForEach-Object { $_.ToString() } | Tee-Object -Append -FilePath J1_300_log.txt"
echo ---- FIN ----
pause
