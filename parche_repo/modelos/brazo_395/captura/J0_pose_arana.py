# J0_pose_arana.py (2026-12-17): mide 5 s la pose del ArUco 4 (NO mueve motores) y la escribe en J0_pose_arana.txt.
# Uso: python J0_pose_arana.py [x_ref y_ref yaw_ref]   (referencia opcional para ver si la arana se movio)
# Referencia de la Fase 2.1/2.2 (15/12, marco del area actual corregido): x=42.2 y=76.3 yaw=88.4  [ver LEEME del paquete]
import sys, time, statistics, vision_v4 as V
ref = [float(v) for v in sys.argv[1:4]] if len(sys.argv) >= 4 else None
filas = []
def salida(f):
    if f.get('arana_x_cm') not in (None, ''): filas.append((f['arana_x_cm'], f['arana_y_cm'], f['arana_yaw_deg']))
cam = V.Camara(848, 480, 60)
vis = V.Vision(cam.intr, cam.scale, 848, 480, cada_aruco=6, usar_offset_id5=False)
fl = V.Flujo(cam, vis, salida); fl.iniciar()
t0 = time.monotonic()
while time.monotonic() - t0 < 40 and not vis.lista(): time.sleep(0.3)
if vis.lista():
    vis.congelar(); fl.modo = 'medir'; filas.clear(); time.sleep(5)
fl.detener(); cam.detener()
lin = [f'vision: {V.VERSION_VISION} | area D01..D02 = {V.D01}, {V.D12}, {V.D23}, {V.D03}, {V.D02}']
if filas:
    x, y, w = (statistics.median(c) for c in zip(*filas))
    lin.append(f'ArUco 4: x={x:.1f} cm  y={y:.1f} cm  yaw={w:.1f} deg  ({len(filas)} cuadros)')
    if ref:
        lin.append(f'Diferencia con la referencia ({ref[0]}, {ref[1]}, {ref[2]}): dx={x-ref[0]:+.1f} cm dy={y-ref[1]:+.1f} cm dyaw={w-ref[2]:+.1f} deg')
else:
    lin.append('No se pudo medir la pose del ArUco 4: ' + str(getattr(fl, 'texto', '')))
print('\n'.join(lin)); open('J0_pose_arana.txt', 'w', encoding='utf-8').write('\n'.join(lin) + '\n')
