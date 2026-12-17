# J0_cero_y_voltaje.py: brazo 300 mm (UNO R4, mover_3_motores_v4). Lee estado (E), manda despacio a 0,0,0 y vuelve a leer.
import serial, time, serial.tools.list_ports as L, re, os
out = []
def p(*a):
    s = ' '.join(str(x) for x in a); print(s, flush=True); out.append(s)
ps = list(L.comports())
for q in ps: p(f'puerto {q.device} | {q.description} | VID={q.vid and hex(q.vid)}')
ard = [q.device for q in ps if q.vid == 0x2341]
if len(ard) != 1:
    p('ERROR: no encontre exactamente un Arduino (VID 2341):', ard)
else:
    s = serial.Serial(ard[0], 115200, timeout=0.2)
    t0 = time.time()
    while time.time() - t0 < 4:
        l = s.readline()
        if l: p('  arranque:', l.decode(errors='replace').strip())
    def cmd(c, espera=1.5, filtro=None):
        s.reset_input_buffer(); s.write((c + '\n').encode()); t0 = time.time(); r = []
        while time.time() - t0 < espera:
            l = s.readline().decode(errors='replace').strip()
            if l and not l.startswith('D ') and (filtro is None or l.startswith(filtro)): r.append(l)
        return r
    cmd('S0', 0.3)
    info = cmd('I', 2.0); [p('  I ->', l) for l in info]
    if not info: p('AVISO: la placa no respondio a I')
    p('--- ANTES'); antes = cmd('E', 2.0, 'SERVO'); [p(l) for l in antes]
    if any('volt_dV=-1' in l for l in antes) or len(antes) < 3:
        p('ERROR: algun servo no responde; NO se mueve nada. Revisa la alimentacion de los servos.')
    else:
        p('--- Mandando a 0,0,0 despacio (V300,20)')
        [p(l) for l in cmd('V300,20', 0.5)]; [p(l) for l in cmd('M0,0,0', 0.5)]
        t0 = time.time()
        while time.time() - t0 < 20:
            e = cmd('E', 1.5, 'SERVO'); pos = [int(m) for m in re.findall(r'pos=(-?\d+)', ' '.join(e))]
            if len(pos) == 3 and all(abs(x) <= 25 for x in pos): break
            time.sleep(1)
        p(f'--- DESPUES ({time.time()-t0:.0f} s)'); [p(l) for l in cmd('E', 2.0, 'SERVO')]
    s.close()
open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'J0_cero_y_voltaje.txt'), 'w', encoding='utf-8').write('\n'.join(out))
