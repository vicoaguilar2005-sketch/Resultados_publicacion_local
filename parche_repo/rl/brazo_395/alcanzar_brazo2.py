#!/usr/bin/env python3
"""
alcanzar_brazo2.py  (2026-11-25)  Lleva la punta del BRAZO 2 (39.5 cm) a objetivos en el marco de la araña, en
LAZO CERRADO con la RealSense, con la política RL residual (B2RES3_300000) o con el control clásico.

Es alcanzar_v2.py (brazo inicial) adaptado:
  - kit captura_brazo2_v5 (vision_v4, captura_v5, simulador_v5) y firmware mover_3_motores_v5 (ESP32);
  - --masa 0 o 14.6: elige modelo_brazo2_0g.json o modelo_brazo2_14.6g.json y la bandera de masa de la
    observación (19 valores, igual que Brazo2Env, con su misma normalización);
  - revisa voltaje y temperatura de los servos al inicio (comando E, --volt-min 10.5);
  - pose de partida (950, 1500, 1500) y final (0, 0, 0).

Cada paso: observación -> acción (primer paso hacia el inverso del modelo en los dos modos; luego clásico =
jacobiano, rl = jacobiano + política) -> comando = pos + acción x 120 pasos (dentro del rango de los datos) ->
espera a los servos -> mide la punta (mediana de los cuadros en --ventana s). ÉXITO: distancia medida <= --tol-cm
en 2 pasos seguidos. TIMEOUT a --max-pasos. Si la cámara no ve la punta 5 pasos seguidos: SIN_PUNTA.
Protecciones: sobrecarga (|carga| > --carga-max 15 líneas seguidas), placa sin líneas D por 1 s, V500,30.
v2 (2026-11-26, después de que KENON detuvo la prueba de 14.6 g porque los servos se forzaban):
  - Guarda TODAS las líneas de los servos (servos.csv) y la carga máxima de cada paso (pasos.csv).
  - Si |carga| > --carga-objetivo (500) en 10 líneas (0.2 s) de un paso, abandona ESE objetivo (resultado CARGA),
    regresa a la pose de inicio y sigue con el siguiente.
  - Límite de co-contracción: u1 + max(u2, u3) <= --cocontraccion-max (1.45), con u = comando / máximo del firmware.
    Si un comando lo pasa, se baja primero el ID1 (soltar el tendón de en medio). En los datos estáticos la carga
    en reposo sube con ese índice (mediana 40 en < 0.8, 96 en > 1.4); 1.45 deja fuera ~15 % de la zona con datos.
  - Objetivos de --prueba solo del interior: poses con índice <= cocontraccion-max - 0.1, soporte <= 0.15 y punta
    dentro del percentil 5-95 de los datos en cada eje (sin orillas).
  - Anti-vaivén: por motor, si la acción cambia de sentido, la escala de su paso se divide entre 2 (mínimo 0.25);
    si sigue en el mismo sentido, se recupera x1.25 hasta 1. Se aplica igual al clásico y al RL.

v3 (2026-11-26, cajón): --via-lejos. La punta se mueve casi sobre una esfera (2 grados de libertad), así que no
  puede "bajar en vertical". Con --via-lejos pasa antes por puntos del meridiano del objetivo a --via-z (26, 20, 15 cm)
  del lado lejano: llega al objeto desde arriba y desde el fondo del cajón, lejos de la pared del frente y su
  agarradera (donde chocó la punta en la primera prueba del cajón). Sin --via-lejos se comporta igual que la v2.
  pasos.csv agrega la columna meta (V0, V1, ... o F = objetivo final); ox, oy, oz son la meta de ese paso.
v10 (2026-12-15): --objetivos-csv FILE (columnas etiqueta,frente,izq,z): lista de objetivos en ese orden (Fase 2.2,
  RL por regiones). resumen.csv agrega la columna etiqueta. Sin esa opcion se comporta igual que la v9.
v9 (2026-11-27): con --deposito, desde la penultima via va lento (--vel-lenta V250,15, --paso-lento 60) y al LLEGAR se
  queda quieto --asentar-deposito 2.5 s (el objeto colgando deja de mecerse; imprime cuanto se movio la punta).
v8 (2026-11-26): con --deposito el tramo final termina a la PRIMERA medicion a <= --tol-deposito (2.5 cm): LLEGO.
v7 (2026-11-26): --deposito (place): espera el cierre de las mordazas, sube por las vias y verifica que el objeto ya
  no cuelgue de la punta (rojo cerca de la punta en la pose final). Usar con --masa 14.6 y --verificar-rojo.
v6 (2026-11-26): --contacto (punta quieta cerca del objetivo = CONTACTO; los imanes estan en la orilla del objeto) y
  --verificar-rojo (sube por las vias al reves, va a --final y busca rojo en el punto FIJADO del objeto: AGARRADO si
  no lo ve, NO_AGARRADO si lo ve). resumen.csv agrega agarre, cuadros_verif, cuadros_rojo_cerca.
v5 (2026-11-26): --via-rel dz1 dz2 ...: vias a esas alturas SOBRE el objetivo (bajada por el centro del cajon).
v4 (2026-11-26): --sin-mascara-id5. En la v3 la punta se perdio (SIN_PUNTA) al pasar por arriba del cajon: en la pose
  (1443, 1472, 1719) cae a 18 px del centro del ArUco 5, dentro de la zona excluida. Sin esa mascara la camara la vio
  en 179/179 cuadros, a 1.5 cm del modelo.

Uso:
  python alcanzar_brazo2.py --prueba 10 --modo ambos --masa 0 --sin-offset-id5
  python alcanzar_brazo2.py --objetivo 42 0 20 --modo rl --masa 0 --sin-offset-id5
  python alcanzar_brazo2.py --prueba 3 --simular        (sin hardware: el brazo simulado ES el modelo)
Salida: alcances/<fecha>/pasos.csv, resumen.csv y meta.json.
"""
import argparse
import csv
import json
import os
import queue
import re
import sys
import threading
import time
from collections import deque

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
VERSION = 'alcanzar_brazo2 v10 2026-12-15'


def main():
    ap = argparse.ArgumentParser(description='Alcanzar objetivos con el brazo 2 (lazo cerrado)')
    ap.add_argument('--kit', default=os.path.join(AQUI, '..', 'captura_brazo2_v5'))
    ap.add_argument('--port', default='auto')
    ap.add_argument('--modo', choices=('clasico', 'rl', 'ambos'), default='ambos')
    ap.add_argument('--modelo-rl', default=os.path.join(AQUI, 'modelos_brazo2', 'B2RES3_300000.zip'))
    ap.add_argument('--masa', type=float, choices=(0.0, 14.6), default=0.0, help='Masa en la punta (g)')
    ap.add_argument('--objetivo', type=float, nargs=3, default=None)
    ap.add_argument('--prueba', type=int, default=0, help='N objetivos sorteados de los datos')
    ap.add_argument('--objetivos-csv', default=None, help='v10: CSV etiqueta,frente,izq,z (cm), en ese orden')
    ap.add_argument('--semilla', type=int, default=11)
    ap.add_argument('--inicio', type=int, nargs=3, default=[950, 1500, 1500])
    ap.add_argument('--final', type=int, nargs=3, default=[0, 0, 0])
    ap.add_argument('--tol-cm', type=float, default=1.0)
    ap.add_argument('--max-pasos', type=int, default=60)
    ap.add_argument('--paso-max', type=float, default=120.0)
    ap.add_argument('--max-espera', type=float, default=1.0)
    ap.add_argument('--asentar', type=float, default=0.15)
    ap.add_argument('--ventana', type=float, default=0.12)
    ap.add_argument('--carga-max', type=int, default=700)
    ap.add_argument('--carga-objetivo', type=int, default=500, help='|carga| que, 10 lineas en un paso, abandona el objetivo')
    ap.add_argument('--cocontraccion-max', type=float, default=1.45)
    ap.add_argument('--sin-antivaiven', action='store_true')
    ap.add_argument('--via-lejos', action='store_true',
                    help='antes del objetivo pasa por puntos del mismo meridiano de la esfera de la punta, del lado LEJANO '
                         '(llega al objeto desde arriba y desde el fondo del cajon, no por la pared del frente)')
    ap.add_argument('--via-z', type=float, nargs='+', default=[26.0, 20.0, 15.0], help='alturas de los puntos de via (cm)')
    ap.add_argument('--via-rel', type=float, nargs='+', default=None,
                    help='v5: alturas de las vias RELATIVAS al objetivo (cm, ej. 10 8 6 4 2): bajada casi vertical por el '
                         'centro del cajon, sobre el mismo meridiano del objetivo. Reemplaza a --via-z')
    ap.add_argument('--via-tol', type=float, default=1.5)
    ap.add_argument('--contacto', action='store_true',
                    help='v6: en el tramo final, si la punta se queda quieta cerca del objetivo (imanes en la orilla del '
                         'objeto) termina con CONTACTO en vez de seguir empujando hasta TIMEOUT')
    ap.add_argument('--tol-contacto', type=float, default=3.5)
    ap.add_argument('--quieto-cm', type=float, default=0.4)
    ap.add_argument('--verificar-rojo', action='store_true',
                    help='v6: tras EXITO/CONTACTO sube por las vias al reves, va a --final y busca rojo en el punto fijado')
    ap.add_argument('--radio-verif', type=float, default=4.0, help='cm alrededor del punto fijado del objeto')
    ap.add_argument('--deposito', action='store_true',
                    help='v7 PLACE: tras llegar espera --esperar-cierre s (las mordazas las cierra el programa del sensor), '
                         'sube por las vias al reves, va a --final y busca rojo DEBAJO DE LA PUNTA: DEPOSITADO si ya no '
                         'cuelga, NO_DEPOSITADO si sigue (el disco de la estacion es rojo: no sirve mirar el punto)')
    ap.add_argument('--esperar-cierre', type=float, default=4.0)
    ap.add_argument('--vel-lenta', type=int, nargs=2, default=[250, 15],
                    help='v9: con --deposito, velocidad y aceleracion de los servos desde la penultima via (antes V500,30)')
    ap.add_argument('--paso-lento', type=float, default=60.0, help='v9: paso maximo de motor en ese tramo (antes 120)')
    ap.add_argument('--asentar-deposito', type=float, default=2.5,
                    help='v9: s quieto al llegar, para que el objeto colgando deje de mecerse, antes de esperar las mordazas')
    ap.add_argument('--tol-deposito', type=float, default=2.5,
                    help='v8: con --deposito, la PRIMERA vez que la punta queda a <= esto del punto = LLEGO y se detiene '
                         '(el RL ya no corrige: evita que oscile con el objeto colgando)')
    ap.add_argument('--vision-v44', default=os.path.join(AQUI, '..', 'ROSpider_rl_obst_node',
                                                         'vision_nuevo_espacio_udp_v44_deposito.py'))
    ap.add_argument('--via-pasos', type=int, default=20)
    ap.add_argument('--volt-min', type=float, default=10.5)
    ap.add_argument('--simular', action='store_true')
    ap.add_argument('--sin-offset-id5', action='store_true')
    ap.add_argument('--sin-mascara-id5', action='store_true',
                    help='no excluir la zona del ArUco 5 al buscar la punta: al pasar por arriba del cajon la punta '
                         'cae en esa zona de la imagen y se pierde (SIN_PUNTA del 26/11)')
    args = ap.parse_args()
    if args.objetivo is None and args.prueba <= 0 and not args.objetivos_csv:
        ap.error('Da --objetivo X Y Z, --prueba N o --objetivos-csv')

    sys.path.insert(0, os.path.abspath(args.kit))
    sys.path.insert(0, AQUI)
    import captura_v5 as C
    from brazo2_env import Brazo2Env
    norm = Brazo2Env()                       # solo para usar la MISMA normalización que en el entrenamiento
    M = norm.modelos[args.masa]
    centro, medio, c_punta, esc_punta = norm.centro, norm.medio, norm.c_punta, norm.esc_punta
    bandera = 1.0 if args.masa > 0 else 0.0

    LIM_FW = np.array([1900.0, 3000.0, 3000.0])

    def indice_cc(p):
        return p[0] / LIM_FW[0] + max(p[1], p[2]) / LIM_FW[1]

    def limitar_cc(p):
        """Respeta u1 + max(u2, u3) <= cocontraccion_max bajando primero el ID1."""
        p = np.array(p, float)
        u23 = max(p[1], p[2]) / LIM_FW[1]
        if p[0] / LIM_FW[0] + u23 > args.cocontraccion_max:
            p[0] = max(0.0, (args.cocontraccion_max - u23) * LIM_FW[0])
        if p[0] / LIM_FW[0] + max(p[1], p[2]) / LIM_FW[1] > args.cocontraccion_max:
            tope = (args.cocontraccion_max - p[0] / LIM_FW[0]) * LIM_FW[1]
            p[1], p[2] = min(p[1], tope), min(p[2], tope)
        return p

    rng = np.random.default_rng(args.semilla)
    etiquetas = []
    if args.objetivos_csv:
        with open(args.objetivos_csv, newline='', encoding='utf-8') as fh:
            filas = list(csv.DictReader(fh))
        objetivos = [np.array([float(f['frente']), float(f['izq']), float(f['z'])]) for f in filas]
        etiquetas = [f['etiqueta'] for f in filas]
    elif args.objetivo is not None:
        objetivos = [np.array(args.objetivo, float)]
    else:
        objetivos = []
        Yd = M.directo(M.datos * 1000)
        y5, y95 = np.percentile(Yd, 5, axis=0), np.percentile(Yd, 95, axis=0)
        while len(objetivos) < args.prueba:
            k = rng.integers(len(M.datos))
            p = np.clip(M.datos[k] * 1000 + rng.normal(0, 60, 3), M.lo, M.hi)
            y = M.directo(p)
            if (M.soporte(p) <= 0.15 and indice_cc(p) <= args.cocontraccion_max - 0.1
                    and np.all(y >= y5) and np.all(y <= y95)):
                objetivos.append(y)
    modos = ['clasico', 'rl'] if args.modo == 'ambos' else [args.modo]
    politica = None
    if 'rl' in modos:
        from stable_baselines3 import SAC
        politica = SAC.load(args.modelo_rl, device='cpu')
    # v3 (25 valores): + signo del último movimiento y recorrido desde la última inversión de cada motor, y
    # comandos hasta los límites del firmware. Se detecta por el tamaño de la observación de la política.
    v3 = politica is not None and politica.observation_space.shape[0] == 25
    lim_lo = np.zeros(3) if v3 else M.lo
    lim_hi = np.array([1900.0, 3000.0, 3000.0]) if v3 else M.hi

    carpeta = os.path.join(AQUI, 'alcances', ('SIM_' if args.simular else '') + f'{args.masa:g}g_' + time.strftime('%Y%m%d_%H%M%S'))
    os.makedirs(carpeta)
    print(f'Carpeta: {carpeta}\nMasa {args.masa:g} g ({os.path.basename(M.ruta)}) | objetivos: {len(objetivos)} | modos: {modos}',
          flush=True)

    cuadros = deque(maxlen=600)
    lock = threading.Lock()

    cuadros_rojo = []

    def salida(f):
        if 'rojos' in f:
            with lock:
                cuadros_rojo.append(f['rojos'])
        if f.get('detectado') and 'frente_rel_cm' in f:
            with lock:
                cuadros.append((f['t_pc'], f['frente_rel_cm'], f['izq_rel_cm'], f['z_cm']))

    cam = None
    if args.simular:
        import simulador_v5 as S
        S.punta_inventada = lambda pos: M.directo(np.asarray(pos, float))   # el brazo simulado es el modelo
        ser = S.SerialSimulado(inicio=tuple(args.inicio))
        flujo = S.FlujoSimulado(ser, salida, fps=60)
    else:
        import vision_v4 as V
        cam = V.Camara(848, 480, 60)
        if args.verificar_rojo:
            import cv2
            import math
            from medir_objeto_cajon import leer_hsv_red
            hsv_red, linea_red = leer_hsv_red(args.vision_v44)
            print(f'Verificacion por rojo: {linea_red} (sin cambios)', flush=True)

            class VisionRojo(V.Vision):
                buscar_rojo = False

                def procesar(self, color, depth):
                    r, contour = super().procesar(color, depth)
                    if self.buscar_rojo:
                        try:
                            r.update(self._rojo(color, depth))
                        except Exception as exc:          # noqa: BLE001
                            r['obj_ok'] = 0
                            r['obj_error'] = repr(exc)
                    return r, contour

                def _rojo(self, color, depth):            # misma geometria que medir_objeto_cajon.py
                    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
                    mask = np.zeros(hsv.shape[:2], np.uint8)
                    for lo, hi in hsv_red:
                        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
                    excl = self.excl_base.copy()
                    if self.aruco4 is not None:
                        cv2.fillConvexPoly(excl, np.rint(self.aruco4).astype(np.int32), 0)
                    mask = cv2.bitwise_and(mask, cv2.erode(excl, self.k_excl))
                    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.k_morf)
                    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.k_morf)
                    cont, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                    out = []
                    for c in sorted([c for c in cont if cv2.contourArea(c) >= self.area_min], key=cv2.contourArea,
                                    reverse=True)[:5]:
                        m = cv2.moments(c)
                        if not m['m00']:
                            continue
                        uv = np.array([m['m10'] / m['m00'], m['m01'] / m['m00']])
                        d, n, _ = self._prof_blob(depth, c, uv)
                        if d is None or self.pose4 is None:
                            continue
                        sup = self.point3d(uv, d)
                        xy = self.xy_from_pixel(self._pixel(sup - self.z_from_point(sup) * self.plane['normal']))
                        if xy is None:
                            continue
                        ax, ay, yaw = self.pose4['x'] * 100, self.pose4['y'] * 100, math.radians(self.pose4['yaw'])
                        dx, dy = xy[0] - ax, xy[1] - ay
                        out.append((dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)))
                    return {'obj_ok': 1, 'rojos': out}
            vis = VisionRojo(cam.intr, cam.scale, 848, 480, usar_offset_id5=not args.sin_offset_id5)
        else:
            vis = V.Vision(cam.intr, cam.scale, 848, 480, usar_offset_id5=not args.sin_offset_id5)
        flujo = V.Flujo(cam, vis, salida, jpeg_hz=8)
    flujo.iniciar()
    if not args.simular:
        V.servidor_web(flujo, 5000)
        print('Vista en vivo: http://localhost:5000', flush=True)
    print('Calibrando vision...', flush=True)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 60 and not flujo.vis.lista(exigir_offset=not args.sin_offset_id5):
        time.sleep(0.3)
    if not flujo.vis.lista():
        print('ERROR: no se pudo calibrar la vision:', flujo.texto, flush=True)
        sys.exit(1)
    flujo.vis.congelar()
    if flujo.vis.z_offset is None:
        flujo.vis.z_offset = 0.0
    if args.sin_mascara_id5 and not args.simular:
        import cv2
        excl = np.full((vis.alto, vis.ancho), 255, np.uint8)   # igual que medir_objeto_cajon --sin-mascara-id5
        for i, c in vis.last_ref.items():
            if i not in (4, 5):
                cv2.fillConvexPoly(excl, np.rint(c).astype(np.int32), 0)
        vis.excl_base = excl
        print('Mascara del ArUco 5 QUITADA para la punta (--sin-mascara-id5)', flush=True)
    flujo.modo = 'medir'

    def medir(desde):
        fin = time.time() + args.ventana + 0.5
        while time.time() < fin:
            with lock:
                sel = [c for c in cuadros if desde <= c[0] <= desde + args.ventana]
            if sel and sel[-1][0] >= desde + args.ventana - 0.02:
                break
            time.sleep(0.01)
        with lock:
            sel = [c for c in cuadros if desde <= c[0] <= desde + args.ventana]
        if len(sel) < 2:
            return None, len(sel)
        return np.median(np.array(sel)[:, 1:], axis=0), len(sel)

    if not args.simular:
        ser = C.abrir_puerto(args.port)
        time.sleep(2)
        ser.reset_input_buffer()
    eventos = queue.Queue()

    lineas_srv = deque(maxlen=3000)          # (t_pc, max |carga|)
    f_srv = open(os.path.join(carpeta, 'servos.csv'), 'w', newline='', encoding='utf-8')
    w_srv = csv.writer(f_srv)
    w_srv.writerow(C.COLS_SERVO)

    class _Esc:
        def poner(self, fila):
            w_srv.writerow(fila)
            try:
                carga = [abs(int(x)) for x in fila[9:12]]   # fila = [t_pc, t_us, ncmd, pos x3, vel x3, carga x3, ...]
                lineas_srv.append((float(fila[0]), max(carga)))
            except (ValueError, IndexError):
                pass
    enlace = C.Enlace(ser, _Esc(), eventos, args.carga_max, 15)
    enlace.enviar('S0')
    time.sleep(0.2)
    enlace.enviar('I')
    info = enlace.esperar('INFO', 2.0)
    if info is None or 'mover_3_motores_v5' not in info:
        print(f'ERROR: la placa no respondio a "I" como mover_3_motores_v5 ({info})', flush=True)
        sys.exit(1)
    elec = C.leer_electrico(enlace)
    print('Firmware:', info, '| servos', elec, flush=True)
    if min(elec['volt']) < args.volt_min:
        print(f'ERROR: voltaje {min(elec["volt"])} V < {args.volt_min} V. Carga las baterias.', flush=True)
        sys.exit(1)
    enlace.enviar('S20')
    enlace.esperar('OK S', 2.0)
    time.sleep(0.5)

    f_pasos = open(os.path.join(carpeta, 'pasos.csv'), 'w', newline='', encoding='utf-8')
    w_pasos = csv.writer(f_pasos)
    w_pasos.writerow(['t', 'objetivo_n', 'modo', 'paso', 'ox', 'oy', 'oz', 'c1', 'c2', 'c3', 'p1', 'p2', 'p3', 'mx', 'my',
                      'mz', 'n_cuadros', 'dist_cm', 'soporte', 'a_rl1', 'a_rl2', 'a_rl3', 'a_jac1', 'a_jac2', 'a_jac3', 'llego', 'carga_max', 'n_carga_alta', 'esc1', 'esc2', 'esc3', 'meta'])
    resumen = []

    def ir_a(p, vel=500, acc=30):
        enlace.enviar(f'V{vel},{acc}')
        time.sleep(0.05)
        enlace.enviar('M{},{},{}'.format(*[int(v) for v in p]))
        return C.esperar_llegada(enlace, [int(v) for v in p], 50, 15.0)

    def carga_desde(t0):
        cs = [c for t, c in list(lineas_srv) if t >= t0]
        return (max(cs) if cs else 0), sum(1 for c in cs if c > args.carga_objetivo)

    def paso_jac(pos, medida, objetivo):
        J = M.jacobiano(pos)
        dp = 0.7 * np.linalg.solve(J.T @ J + 1e-4 * np.eye(3), J.T @ (objetivo - medida))
        return np.clip(dp / args.paso_max, -1, 1)

    # esfera de la punta del modelo de esta masa (la punta se mueve casi sobre ella: 2 grados de libertad)
    Yd_esf = M.directo(M.datos * 1000)
    _c = np.linalg.lstsq(np.c_[2 * Yd_esf, np.ones(len(Yd_esf))], (Yd_esf ** 2).sum(1), rcond=None)[0]
    ESF_C, ESF_R = _c[:3], float(np.sqrt(_c[3] + _c[:3] @ _c[:3]))

    def vias(obj):
        """Puntos del meridiano del objetivo (mismo azimut alrededor del centro de la esfera) a las alturas --via-z
        mayores que la del objetivo + 2 cm. Del lado lejano: a esas alturas quedan MAS LEJOS que el objeto."""
        if not args.via_lejos:
            return []
        phi = np.arctan2(obj[1] - ESF_C[1], obj[0] - ESF_C[0])
        out = []
        alturas = [obj[2] + dz for dz in args.via_rel] if args.via_rel else args.via_z
        for z in alturas:
            if (not args.via_rel and z < obj[2] + 2) or abs(z - ESF_C[2]) >= ESF_R:
                continue
            rh = np.sqrt(ESF_R ** 2 - (z - ESF_C[2]) ** 2)
            w = np.array([ESF_C[0] + rh * np.cos(phi), ESF_C[1] + rh * np.sin(phi), z])
            _, err, sop = M.inverso(w)
            if err > 2.0:
                print(f'    via {np.round(w, 1).tolist()} descartada: el modelo no la alcanza (error {err:.1f} cm)', flush=True)
                continue
            out.append(w)
        return out

    def verificar_rojo(obj, segundos=3.0):
        """Cuenta cuadros con un blob rojo a <= radio_verif del punto FIJADO (frente, izq) del objeto."""
        with lock:
            cuadros_rojo.clear()
        vis.buscar_rojo = True
        time.sleep(segundos)
        vis.buscar_rojo = False
        with lock:
            F = list(cuadros_rojo)
        n = len(F)
        cerca = sum(1 for rs in F if any(np.hypot(a - obj[0], b - obj[1]) <= args.radio_verif for a, b in rs))
        if n < 10:
            return 'INDETERMINADO', n, cerca
        fr = cerca / n
        return ('NO_AGARRADO' if fr >= 0.5 else 'AGARRADO' if fr <= 0.1 else 'INDETERMINADO'), n, cerca

    estado = {'ultimo_cmd': np.zeros(3)}   # al conectar no se sabe de dónde viene: se asume desde (0, 0, 0)

    def intento(n, objetivo, modo):
        ir_a(args.inicio)
        time.sleep(0.5)
        pos = np.array(args.inicio, float)
        medida, nc = medir(time.time())
        a_prev = np.zeros(3)
        seguidos, sin_ver, resultado, k = 0, 0, 'TIMEOUT', 0
        t_ini = time.time()
        primero = True
        # lado de la holgura al empezar: signo del movimiento con el que se llegó a la pose de inicio
        d_ini = np.array(args.inicio, float) - estado['ultimo_cmd']
        signo = np.where(np.abs(d_ini) > 1e-9, np.sign(d_ini), 1.0)
        recorrido = np.full(3, 200.0)
        enlace.enviar('V500,30')
        escala = np.ones(3)
        a_tot_prev = np.zeros(3)
        metas = [(w, args.via_pasos, args.via_tol, 1, f'V{q}') for q, w in enumerate(vias(objetivo))]
        if args.deposito:
            metas.append((np.asarray(objetivo, float), args.max_pasos, args.tol_deposito, 1, 'F'))
        else:
            metas.append((np.asarray(objetivo, float), args.max_pasos, args.tol_cm, 2, 'F'))
        meta_final = metas[-1][0]
        k, d = 0, float('nan')
        hist, via_pos = [], []
        lento_desde = max(0, len(metas) - 3) if args.deposito else len(metas)   # V2, V3 y F (con 4 vias)
        for i_meta, (meta, max_k, tol_k, n_seg, etiqueta) in enumerate(metas):
          seguidos = 0
          fin_meta = False
          paso_k = args.paso_lento if i_meta >= lento_desde else args.paso_max
          if i_meta == lento_desde and args.deposito:
              enlace.enviar('V{},{}'.format(*args.vel_lenta))
              print(f'    tramo lento desde {etiqueta}: V{args.vel_lenta[0]},{args.vel_lenta[1]}, paso {paso_k:.0f}', flush=True)
          for kk in range(1, max_k + 1):
              k += 1
              enlace.revisar()
              if medida is None:
                  sin_ver += 1
                  if sin_ver >= 5:
                      resultado = 'SIN_PUNTA'
                      fin_meta = True
                      break
                  medida, nc = medir(time.time())
                  continue
              sin_ver = 0
              a_jac = paso_jac(pos, medida, meta)
              a_rl = np.zeros(3)
              if primero:
                  p_obj, _, _ = M.inverso(meta)
                  a = np.clip((p_obj - pos) / paso_k, -1, 1)
              elif modo == 'clasico':
                  a = a_jac
              else:
                  e = meta - medida
                  partes = [(pos - centro) / medio, (medida - c_punta) / esc_punta, (meta - c_punta) / esc_punta,
                            np.clip(e / 5, -3, 3), a_prev, a_jac, [bandera]]
                  if v3:
                      partes += [signo, np.minimum(recorrido / 200.0, 1.0)]
                  obs = np.concatenate(partes).astype(np.float32)
                  a_rl = np.asarray(politica.predict(obs, deterministic=True)[0], float)
                  a = np.clip(a_jac + a_rl, -1, 1)
                  a_prev = np.clip(a_rl, -1, 1)
              if not primero and not args.sin_antivaiven:
                  for i in range(3):
                      if abs(a[i]) > 0.1 and abs(a_tot_prev[i]) > 0.1 and np.sign(a[i]) != np.sign(a_tot_prev[i]):
                          escala[i] = max(0.25, escala[i] * 0.5)
                      else:
                          escala[i] = min(1.0, escala[i] * 1.25)
                  a = a * escala
              a_tot_prev = a.copy()
              primero = False
              nueva = limitar_cc(np.clip(pos + a * paso_k, lim_lo, lim_hi))
              mov = nueva - pos
              for i in range(3):
                  if abs(mov[i]) > 1e-9:
                      sg = np.sign(mov[i])
                      recorrido[i] = recorrido[i] + abs(mov[i]) if sg == signo[i] else abs(mov[i])
                      signo[i] = sg
              pos = nueva
              cmd = [int(round(v)) for v in pos]
              t_cmd = time.time()
              enlace.enviar('M{},{},{}'.format(*cmd))
              llego, _ = C.esperar_llegada(enlace, cmd, 50, args.max_espera)
              time.sleep(args.asentar)
              c_max, n_alta = carga_desde(t_cmd)
              medida, nc = medir(time.time())
              u = enlace.ult
              d = float(np.linalg.norm(meta - medida)) if medida is not None else float('nan')
              w_pasos.writerow([f'{time.time():.3f}', n, modo, k, *np.round(meta, 3), *cmd, *(u[2] if u else ['', '', '']),
                                *(np.round(medida, 3) if medida is not None else ['', '', '']), nc, f'{d:.3f}',
                                f'{float(M.soporte(pos)):.3f}', *np.round(a_rl, 3), *np.round(a_jac, 3), int(llego), c_max, n_alta, *np.round(escala, 2), etiqueta])
              if n_alta >= 10:
                  resultado = 'CARGA'
                  fin_meta = True
                  print(f'    carga {c_max} > {args.carga_objetivo} sostenida en el paso {k}: se abandona el objetivo', flush=True)
                  break
              seguidos = seguidos + 1 if (medida is not None and d <= tol_k) else 0
              if seguidos >= n_seg:
                  if etiqueta == 'F':
                      resultado = 'LLEGO' if args.deposito else 'EXITO'
                      if args.deposito:
                          print(f'    LLEGO al punto de deposito a {d:.2f} cm: se detiene aqui', flush=True)
                          if args.asentar_deposito > 0:
                              t_a = time.time()
                              time.sleep(args.asentar_deposito)
                              with lock:
                                  sel = np.array([c[1:] for c in cuadros if c[0] >= t_a])
                              if len(sel) >= 5:
                                  rango = np.ptp(sel, axis=0)
                                  print(f'    asentado {args.asentar_deposito:.1f} s: la punta se movio (frente, izq, z) '
                                        f'{np.round(rango, 2).tolist()} cm; quedo en {np.round(np.median(sel[-10:], 0), 1).tolist()}',
                                        flush=True)
                  break
              if etiqueta == 'F' and args.contacto and medida is not None:
                  hist.append(np.array(medida, float))
                  if (len(hist) >= 6 and d <= args.tol_contacto and
                          np.max(np.linalg.norm(np.array(hist[-6:]) - hist[-1], axis=1)) < args.quieto_cm):
                      resultado = 'CONTACTO'
                      print(f'    CONTACTO: punta quieta 6 pasos a {d:.2f} cm del objetivo', flush=True)
                      break
          if fin_meta:
              break
          if etiqueta != 'F':
              via_pos.append(pos.copy())
              print(f'    via {etiqueta} {np.round(meta, 1).tolist()}: ' + (f'llego (dist {d:.2f} cm)' if seguidos >= n_seg else f'no llego (dist {d:.2f} cm), sigue'), flush=True)
        estado['ultimo_cmd'] = pos.copy()
        agarre, n_v, n_c = '', 0, 0
        if args.verificar_rojo and not args.simular and resultado in ('EXITO', 'LLEGO', 'CONTACTO', 'TIMEOUT'):
            if args.deposito:
                print(f'    Esperando {args.esperar_cierre:.0f} s a que cierren las mordazas...', flush=True)
                time.sleep(args.esperar_cierre)
            print('    Subiendo por las vias (al reves) y a la pose final...', flush=True)
            for p_v in reversed(via_pos):
                ir_a(p_v, 300, 20)
            ir_a(args.final, 300, 20)
            estado['ultimo_cmd'] = np.array(args.final, float)
            time.sleep(1.0)
            if args.deposito:
                pt, _ = medir(time.time())
                if pt is None:
                    agarre = 'INDETERMINADO'
                    print('    VERIFICACION: no se ve la punta en la pose final', flush=True)
                else:
                    r_v, n_v, n_c = verificar_rojo(pt[:2])
                    agarre = {'AGARRADO': 'DEPOSITADO', 'NO_AGARRADO': 'NO_DEPOSITADO'}.get(r_v, r_v)
                    print(f'    VERIFICACION: {agarre}  (rojo a <= {args.radio_verif} cm DEBAJO de la punta '
                          f'({pt[0]:.1f}, {pt[1]:.1f}) en {n_c} de {n_v} cuadros)', flush=True)
            else:
                agarre, n_v, n_c = verificar_rojo(objetivo)
            if not args.deposito:
                print(f'    VERIFICACION: {agarre}  (rojo a <= {args.radio_verif} cm del punto fijado '
                  f'({objetivo[0]:.1f}, {objetivo[1]:.1f}) en {n_c} de {n_v} cuadros)', flush=True)
        d_fin = float(np.linalg.norm(meta_final - medida)) if medida is not None else float('nan')
        r = {'objetivo_n': n, 'etiqueta': etiquetas[n] if n < len(etiquetas) else '', 'modo': modo, 'masa_g': args.masa, 'resultado': resultado, 'pasos': k,
             'dist_final_cm': round(d_fin, 3), 'segundos': round(time.time() - t_ini, 1),
             'agarre': agarre, 'cuadros_verif': n_v, 'cuadros_rojo_cerca': n_c,
             'ox': round(objetivo[0], 2), 'oy': round(objetivo[1], 2), 'oz': round(objetivo[2], 2)}
        resumen.append(r)
        print(f'  objetivo {n} ({objetivo.round(1).tolist()}) {modo:7s}: {resultado:9s} en {k:2d} pasos, '
              f'dist final {d_fin:.2f} cm, {r["segundos"]} s' + (f' | {agarre}' if agarre else ''), flush=True)

    try:
        for n, obj in enumerate(objetivos):
            for modo in modos:
                intento(n, obj, modo)
                f_pasos.flush()
    except KeyboardInterrupt:
        print('Detenido por el usuario.', flush=True)
    except C.Sobrecarga as exc:
        print(f'ALERTA SOBRECARGA: {exc}. Se detiene.', flush=True)
    except OSError as exc:
        print(f'ERROR de conexion con la placa: {exc}. Se detiene.', flush=True)
    finally:
        try:
            enlace.enviar('V300,20')
            time.sleep(0.1)
            enlace.enviar('M{},{},{}'.format(*args.final))
            print(f'Motores a {tuple(args.final)} (despacio)...', flush=True)
            time.sleep(1.0 if args.simular else 11.0)
            enlace.enviar('S0')
        except Exception as exc:   # noqa: BLE001
            print('No se pudo mandar la pose final:', exc, flush=True)
        enlace.corriendo.clear()
        flujo.detener()
        f_pasos.close()
        f_srv.close()
        try:
            ser.close()
        except Exception:          # noqa: BLE001
            pass
        if cam:
            cam.detener()
        if resumen:
            with open(os.path.join(carpeta, 'resumen.csv'), 'w', newline='', encoding='utf-8') as fh:
                w = csv.DictWriter(fh, fieldnames=list(resumen[0].keys()))
                w.writeheader()
                w.writerows(resumen)
            print('\nRESUMEN')
            for modo in modos:
                rs = [r for r in resumen if r['modo'] == modo]
                if not rs:
                    continue
                ex = np.mean([r['resultado'] == 'EXITO' for r in rs]) * 100
                dd = np.array([r['dist_final_cm'] for r in rs], float)
                pp = np.array([r['pasos'] for r in rs], float)
                print(f'  {modo:7s}: {len(rs)} intentos, exito {ex:.0f} %, dist final mediana {np.nanmedian(dd):.2f} cm '
                      f'(max {np.nanmax(dd):.2f}), <= 1.2 cm al final {100 * np.mean(dd <= 1.2):.0f} %, pasos mediana {np.median(pp):.0f}')
        json.dump({'version': VERSION, 'args': vars(args), 'firmware': info, 'simulado': args.simular},
                  open(os.path.join(carpeta, 'meta.json'), 'w'), indent=1, default=str)
        print(f'Guardado en {carpeta}', flush=True)


if __name__ == '__main__':
    main()
