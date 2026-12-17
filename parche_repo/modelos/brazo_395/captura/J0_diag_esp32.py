# J0_diag_esp32.py: lista puertos COM, pregunta "I" a cada CH340/Arduino y busca arduino-cli. Solo lee; no mueve motores.
import os, sys, time, glob, shutil
out = []
def p(*a):
    s = ' '.join(str(x) for x in a); print(s, flush=True); out.append(s)
try:
    import serial, serial.tools.list_ports
except Exception as e:
    p('ERROR pyserial:', e); sys.exit(1)
ports = list(serial.tools.list_ports.comports())
p('PUERTOS:', len(ports))
for q in ports:
    p(f'  {q.device} | {q.description} | VID={q.vid and hex(q.vid)} PID={q.pid and hex(q.pid)} | {q.hwid}')
for q in ports:
    if not (q.vid in (0x1A86, 0x2341, 0x10C4, 0x0403) or 'CH340' in (q.description or '').upper()):
        continue
    p(f'--- {q.device}: preguntando I (DTR/RTS apagados)')
    try:
        s = serial.Serial(); s.port, s.baudrate, s.timeout = q.device, 115200, 0.2
        if q.vid == 0x1A86 or 'CH340' in (q.description or '').upper():
            s.dtr = False; s.rts = False
        s.open(); time.sleep(1.5); s.reset_input_buffer()
        s.write(b'S0\n'); time.sleep(0.2); s.reset_input_buffer(); s.write(b'I\n')
        t0 = time.time(); resp = []
        while time.time() - t0 < 2.5:
            l = s.readline().decode(errors='replace').strip()
            if l and not l.startswith('D '): resp.append(l)
            if l.startswith('INFO'): break
        if any('mover_3_motores_v5' in r for r in resp):
            s.reset_input_buffer(); s.write(b'E\n'); t0 = time.time()
            while time.time() - t0 < 3:
                l = s.readline().decode(errors='replace').strip()
                if l.startswith('ELEC') or l.startswith('Error'):
                    p('   ELEC:', l); break
            else:
                p('   ELEC: sin respuesta')
        s.close()
        p('   respuesta:', resp[-3:] if resp else 'NADA')
    except Exception as e:
        p('   error:', repr(e))
cands = [shutil.which('arduino-cli')] + glob.glob(r'C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe') \
        + glob.glob(os.path.expandvars(r'%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe'))
p('ARDUINO-CLI:', [c for c in cands if c])
p('ESP32 core:', glob.glob(os.path.expandvars(r'%LOCALAPPDATA%\Arduino15\packages\esp32\hardware\esp32\*')))
p('SCServo lib:', glob.glob(os.path.expandvars(r'%USERPROFILE%\Documents\Arduino\libraries\SCServo*')) + glob.glob(os.path.expandvars(r'%USERPROFILE%\OneDrive\Documents\Arduino\libraries\SCServo*')) + glob.glob(os.path.expandvars(r'%USERPROFILE%\OneDrive\Documentos\Arduino\libraries\SCServo*')))
open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'J0_diag_esp32.txt'), 'w', encoding='utf-8').write('\n'.join(out))
