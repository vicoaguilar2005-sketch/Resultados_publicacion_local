"""
vision_nuevo_espacio_udp_v44_deposito.py  (base: v43_obstaculos, 802 líneas, md5 af9c196c...)

v44 (19/11) agrega la ESTACIÓN DE DEPÓSITO con el ArUco 7 (DICT_4X4_1000 ID 7: mismo patrón que DICT_4X4_50 ID 7):
  - pose del ArUco 7 con paralaje (centro a DEPOSITO_ALTURA_CM = 5.0 cm del piso);
  - punto de depósito a DEPOSITO_OFFSET_M = 0.113 m del centro del ArUco, HACIA LA LEYENDA IMPRESA
    ("ArUco DICT_4X4_1000 | ID 7"), es decir, hacia el borde inferior del marcador (esquinas 3-2);
    la punta debe llegar ahí a DEPOSITO_Z_PUNTO_M = 0.088 m;
  - campo nuevo del paquete UDP 'deposito' (ver deposito_desde_aruco);
  - la estación (huella de los STL: 150 x 230 mm) se excluye de la detección de obstáculos;
  - en la imagen: huella (naranja), flecha ArUco -> punto, punto de depósito (rojo) y flecha ENTRADA (verde,
    lado por el que debe llegar la araña). Si la flecha no apunta al disco rojo, el ArUco está girado.

---- v43 ----
vision_v5_mision.py  (generado por crear_vision_v5.py v1 desde la v43; ver ese script para el detalle)

v5 (24/11): la v43 + lo que ocupa el nodo RL del brazo, en el MISMO paquete UDP (claves nuevas: seq, t,
punta, deposito, objeto, vision). Ningún color ni umbral de detección cambia. La punta la mide
vision_v4.py (importado sin cambios, debe estar en la misma carpeta).
Uso (cmd):  set PARALAJE=1 ... (igual que la v43)  &&  python vision_v5_mision.py
Variables nuevas: ALTURA_DEPOSITO_CM (5.0), YAW_DEPOSITO_OFFSET_DEG (0), PUNTA_RADIO_M (0.70; 0 = sin límite),
V4_CADA_ARUCO (6), V4_OFFSET_ID5 (1), OBS_CADA (1), JPEG_HZ (8), CAM_MODO (1280x720x30).

Texto original de la v43:
vision_nuevo_espacio_udp_v43_obstaculos.py  (base: v42_paralaje, 494 líneas, md5 bb03edc1...)

v43 (12/11) agrega OBSTÁCULOS al paquete UDP, con el detector por contornos RGB de KENON:
  - cada caja detectada se manda como 1-4 CÍRCULOS a lo largo de su lado largo (campo 'obstaculos':
    {"x", "y", "r", "radio", "caja"} en m), más la caja misma (campo 'cajas': x, y, largo, ancho, ang, h);
  - la huella sale de la CARA DE ARRIBA proyectada a la altura medida con la profundidad (paralaje),
    no del contorno proyectado al piso;
  - la araña se excluye con un cilindro de RADIO_ARANA_M + MARGEN_EXCLUSION_M alrededor del CENTRO DE GIRO
    (antes: 0.38 m alrededor del ArUco en el piso, y la caja se borraba justo cuando la araña la rodeaba);
  - una caja tapada por la araña NO se borra del seguimiento.
Lo demás (poses con paralaje, área, panel) es igual que la v42. OFFSET_MARCADOR_M ahora también define el
centro de la exclusión: por defecto 0.080 (calibración del 10/11).
"""
import math
import traceback
import socket
import json
import time
import os
from collections import deque

import cv2
import numpy as np
import pyrealsense2 as rs
from flask import Flask, Response
import sys        # [v5]
import threading  # [v5]
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # [v5]
import vision_v4 as V4   # [v5] punta con la matemática de la captura (se importa SIN cambios)

# Geometria medida: distancias ENTRE CENTROS de los ArUco 0-3 (asi las usa REF_CM).
LADO_CM = 15.0
# 2026-12-15: area ACTUAL medida con cinta ENTRE CENTROS de los ArUco 0-3 (validada: punta en reposo 43 cm con cinta = 43.0 cm de vision).
# Valores del area anterior (1.70 x 2.67 m, hasta el 01/12): 267.2, 169.7, 268.2, 165.3, 319.5. Ver docs/protocolo_2026_12/.
D01, D12, D23, D03, D02 = 178.5, 102.0, 179.1, 101.5, 205.0
Y2 = (D02**2 + D01**2 - D12**2) / (2 * D01)
X2 = math.sqrt(max(0, D02**2 - Y2**2))
A = (D03**2 - D23**2 + D02**2) / (2 * D02)
B = math.sqrt(max(0, D03**2 - A**2))
UX, UY = X2 / D02, Y2 / D02
X3, Y3 = max([(A*UX-B*UY, A*UY+B*UX), (A*UX+B*UY, A*UY-B*UX)], key=lambda p:p[0])
REF_CM = np.array([[0, 0], [0, D01], [X2, Y2], [X3, Y3]], np.float32)

WIDTH, HEIGHT, FPS = 1280, 720, 30
N_XY, N_PLANE = 25, 40
ID5_HEIGHT_CM = 22.5  # cajon elevado 26/11 (antes 16.0)
HEMISPHERE_RADIUS_CM = 2.5
WINDOW = 9
SMOOTH = 0.25
# Correccion opcional de Z a partir del marcador ID5 a altura conocida.
# Se activa SOLO cuando el ID5 esta visible y estable, y se limita a 3 cm.
ENABLE_Z_REFERENCE = True
Z_REF_MAX_CORRECTION_CM = 3.0
Z_REF_SAMPLES = 35
Z_REF_MAX_STD_CM = 0.45
MIN_VALID = 7
HSV_ORANGE = [((5, 90, 75), (25, 255, 255))]
HSV_RED = [((0, 90, 65), (10, 255, 255)), ((170, 90, 65), (179, 255, 255))]

UDP_IP = os.getenv('ROSPIDER_IP', '192.168.149.1')  # IP de la Jetson
UDP_PORT = int(os.getenv('ROSPIDER_PORT', '5005'))
# Ajustar offsets midiendo la orientacion real de ambos ArUcos.
YAW_ARANA_OFFSET_DEG = float(os.getenv('YAW_ARANA_OFFSET_DEG', '0'))
YAW_CAJON_OFFSET_DEG = float(os.getenv('YAW_CAJON_OFFSET_DEG', '0'))
# Solo para el DIBUJO (no cambia el paquete UDP): distancia del ArUco 4 al centro de giro,
# hacia el frente de la araña (mismo valor que offset_marcador_m de los nodos).
OFFSET_MARCADOR_M = float(os.getenv('OFFSET_MARCADOR_M', '0.080'))
LARGO_VECTOR_M = 0.30
# Corrección de paralaje de los ArUcos elevados (araña y cajón): el rayo de la cámara se corta
# con un plano paralelo al piso a la altura del ArUco. Necesita el plano Z calibrado; hasta
# entonces el estado es CALIBRANDO. PARALAJE=0 regresa al cálculo original (como si el ArUco
# estuviera en el piso).
PARALAJE = os.getenv('PARALAJE', '1') != '0'
ALTURA_ARANA_CM = float(os.getenv('ALTURA_ARANA_CM', '29.3'))   # centro del ArUco 4 sobre el piso

# =====================================================================================================  [v5]
# v5: constantes nuevas. NINGUNA es de color.
WIDTH, HEIGHT, FPS = (int(v) for v in os.getenv('CAM_MODO', f'{WIDTH}x{HEIGHT}x{FPS}').lower().split('x'))  # [v5]
PUNTA_RADIO_M = float(os.getenv('PUNTA_RADIO_M', '0.70'))                   # [v5] búsqueda de la punta alrededor del ArUco 4
V4_CADA_ARUCO = int(os.getenv('V4_CADA_ARUCO', '6'))                        # [v5] igual que alcanzar_v2 / vision_v4
V4_OFFSET_ID5 = os.getenv('V4_OFFSET_ID5', '0') != '0'   # [v5-final] por defecto SIN corrección del ID5 (como el modelo)
OBS_CADA = max(1, int(os.getenv('OBS_CADA', '1')))                          # [v5] 1 = cajas en cada cuadro (como la v43)
JPEG_HZ = float(os.getenv('JPEG_HZ', '8'))                                  # [v5] vista en vivo
VERSION_V5 = 'vision_v5_mision v1 2026-11-24 + final v1 2026-11-27'   # [v5-final]
V4_SIN_MASCARA_ID5 = os.getenv('V4_SIN_MASCARA_ID5', '1') != '0'      # [v5-final] la punta se busca también sobre el ArUco 5
ROJOS_RADIO_CM = float(os.getenv('ROJOS_RADIO_CM', '90'))            # [v5-final] blobs rojos a <= esto del ArUco 4
OBJETO_V4 = os.getenv('OBJETO_V4', '1') != '0'                        # [v5-final] 'objeto' = primer blob de 'rojos'
VERSION_CAJON = 'cajon_v5 v3 2026-11-26'   # [v5-cajon]
CAJON_LARGO_M = float(os.getenv('CAJON_LARGO_M', '0.22'))            # [v5-cajon] a lo largo del eje lateral
CAJON_ANCHO_M = float(os.getenv('CAJON_ANCHO_M', '0.20'))            # [v5-cajon] a lo largo de DIR
CAJON_DESPLAZ_M = float(os.getenv('CAJON_DESPLAZ_M', '0.15'))        # [v5-cajon] ArUco 5 -> centro del ROI
CAJON_ROI_ALTURA_CM = float(os.getenv('CAJON_ROI_ALTURA_CM', '16.0'))  # [v5-cajon] plano de proyeccion del ROI
CAJON_VISIBLE_MIN_PCT = float(os.getenv('CAJON_VISIBLE_MIN_PCT', '85'))   # [v5-cajon] % minimo del ROI sin tapar para opinar
CAJON_DIR = os.getenv('CAJON_DIR', 'auto').lower()                   # [v5-cajon] auto | +x | -x | +y | -y
if CAJON_DIR not in ('auto', '+x', '-x', '+y', '-y'):                # [v5-cajon]
    raise ValueError(f'CAJON_DIR={CAJON_DIR!r}: usa auto, +x, -x, +y o -y')
# v44: estación de depósito (ArUco 7). Medidas de KENON (19/11) y de los STL base_jaruco (150x150x50 mm) +
# Caja_recoleccion (150x80x50 mm): huella de 230 mm a lo largo del eje ArUco -> punto y 150 mm de ancho.
ID_DEPOSITO = 7
DEPOSITO_ALTURA_CM = float(os.getenv('DEPOSITO_ALTURA_CM', '0.5'))     # centro del ArUco 7 sobre el piso (26/11: hoja en el piso, ~0.5 cm [por confirmar]; antes 5.0)
DEPOSITO_OFFSET_M = float(os.getenv('DEPOSITO_OFFSET_M', '0.160'))     # centro del ArUco -> punto de depósito (26/11; antes 0.113)
DEPOSITO_HACIA = os.getenv('DEPOSITO_HACIA', 'contrario').lower()        # 'leyenda' (montaje del 17/11) | 'contrario' (26/11: el ArUco quedó enfrente, la leyenda del lado de la araña)
if DEPOSITO_HACIA not in ('leyenda', 'contrario'):
    raise ValueError(f'DEPOSITO_HACIA={DEPOSITO_HACIA!r}: usa leyenda o contrario')
DEPOSITO_Z_PUNTO_M = float(os.getenv('DEPOSITO_Z_PUNTO_M', '0.088'))   # altura a la que debe llegar la punta
DEPOSITO_LARGO_M = float(os.getenv('DEPOSITO_LARGO_M', '0.230'))
DEPOSITO_ANCHO_M = float(os.getenv('DEPOSITO_ANCHO_M', '0.150'))
DEPOSITO_ATRAS_M = float(os.getenv('DEPOSITO_ATRAS_M', '0.075'))       # centro del ArUco -> extremo de atrás
DEPOSITO_ALTO_CM = float(os.getenv('DEPOSITO_ALTO_CM', '16.0'))        # alto para tapar su silueta [por confirmar]
DEPOSITO_MARGEN_M = float(os.getenv('DEPOSITO_MARGEN_M', '0.03'))
udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
app = Flask(__name__)
pipe = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS)
config.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, FPS)
profile = pipe.start(config)
align = rs.align(rs.stream.color)
scale = profile.get_device().first_depth_sensor().get_depth_scale()
intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()

# Aplicar filtros a profundidad ya alineada. Esto conserva el sistema de
# coordenadas de color; se evita decimation, que alteraria la resolucion.
spatial = rs.spatial_filter()
spatial.set_option(rs.option.filter_magnitude, 2)
spatial.set_option(rs.option.filter_smooth_alpha, 0.5)
spatial.set_option(rs.option.filter_smooth_delta, 20)
spatial.set_option(rs.option.holes_fill, 0)
temporal = rs.temporal_filter()
temporal.set_option(rs.option.filter_smooth_alpha, 0.35)
temporal.set_option(rs.option.filter_smooth_delta, 20)
temporal.set_option(rs.option.holes_fill, 0)

aruco = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
if hasattr(cv2.aruco, 'ArucoDetector'):
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(aruco, parameters)
    def detect(gray): return detector.detectMarkers(gray)
else:
    parameters = cv2.aruco.DetectorParameters_create()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    def detect(gray): return cv2.aruco.detectMarkers(gray, aruco, parameters=parameters)

last_ref = {}
xy_samples = []
plane_samples = []
H = None
plane = None
plane_rms = None
histories = {'ID5': deque(maxlen=WINDOW), 'CONTINUUM': deque(maxlen=WINDOW), 'TARGET': deque(maxlen=WINDOW)}
filtered = {}
id5_raw_history = deque(maxlen=Z_REF_SAMPLES)
z_reference_offset = None


def marker_center(c):
    return np.asarray(c, np.float32).reshape(4, 2).mean(axis=0)

def xy_from_pixel(uv):
    if H is None: return None
    return cv2.perspectiveTransform(np.asarray(uv, np.float32).reshape(1,1,2), H)[0,0]

def point3d(uv, depth_cm):
    return np.array(rs.rs2_deproject_pixel_to_point(intr, [float(uv[0]),float(uv[1])], float(depth_cm)/100), dtype=float)*100

def depth_patch(depth, uv, radius=3):
    x, y = np.rint(uv).astype(int)
    h, w = depth.shape
    patch = depth[max(0,y-radius):min(h,y+radius+1), max(0,x-radius):min(w,x+radius+1)]
    valid = patch[patch>0]
    if valid.size < MIN_VALID: return None
    return float(np.median(valid))*scale*100

def marker_depth_points(depth, corners, grid=(0.30,0.50,0.70)):
    pts = []
    for i in (0,1,2,3):
        if i not in corners: continue
        c = corners[i]
        for s in grid:
            for t in grid:
                uv = (1-s)*(1-t)*c[0]+s*(1-t)*c[1]+s*t*c[2]+(1-s)*t*c[3]
                d = depth_patch(depth, uv, 2)
                if d is not None: pts.append(point3d(uv,d))
    return np.asarray(pts, float).reshape(-1,3)

def fit_plane(points):
    if len(points)<100: return None, None
    # RANSAC sencillo, seguido de refinamiento SVD y control de cobertura.
    rng = np.random.default_rng(2026)
    best = None
    best_count = 0
    threshold = 1.2  # cm; ajustar tras comprobar datos reales
    for _ in range(180):
        a,b,c = points[rng.choice(len(points),3,replace=False)]
        n = np.cross(b-a,c-a)
        length = np.linalg.norm(n)
        if length<1e-8: continue
        n /= length
        inliers = np.abs((points-a)@n)<threshold
        count = int(inliers.sum())
        if count>best_count:
            best_count, best = count, inliers
    if best is None or best_count < max(100, int(0.45*len(points))): return None,None
    pts = points[best]
    origin = pts.mean(axis=0)
    _,_,vh = np.linalg.svd(pts-origin,full_matrices=False)
    normal = vh[-1]
    if np.dot(normal,-origin)<0: normal=-normal
    residual = (pts-origin)@normal
    rms = float(np.sqrt(np.mean(residual**2)))
    return {'origin':origin,'normal':normal},rms

def z_from_point(p):
    if plane is None: return None
    return float(np.dot(p-plane['origin'],plane['normal']))

def filter_z(name,z):
    histories[name].append(float(z))
    median = float(np.median(histories[name]))
    previous = filtered.get(name)
    filtered[name] = median if previous is None else previous*(1-SMOOTH)+median*SMOOTH
    return filtered[name]

def corrected_z(z):
    # Un offset local medido NO corrige errores dependientes de distancia.
    # Conservar Z bruta para verificarlo experimentalmente.
    return z if z_reference_offset is None else z + z_reference_offset


def robust_marker_depth(depth, corners, radius=2):
    # Mediana de una rejilla interior del ArUco, evitando bordes y fondo.
    pts = []
    c = np.asarray(corners, np.float32).reshape(4, 2)
    for a in (0.30, 0.50, 0.70):
        for b in (0.30, 0.50, 0.70):
            uv = (1-a)*(1-b)*c[0] + a*(1-b)*c[1] + a*b*c[2] + (1-a)*b*c[3]
            d = depth_patch(depth, uv, radius)
            if d is not None:
                pts.append((uv, d))
    if len(pts) < 5:
        return None
    xyz = np.array([point3d(uv, d) for uv, d in pts])
    heights = np.array([z_from_point(q) for q in xyz])
    med = np.median(heights)
    mad = np.median(np.abs(heights-med))
    ok = np.abs(heights-med) <= max(0.8, 3*1.4826*mad)
    if np.sum(ok) < 5:
        return None
    return float(np.median(heights[ok]))


def update_z_reference(raw):
    global z_reference_offset
    id5_raw_history.append(raw)
    if len(id5_raw_history) < Z_REF_SAMPLES:
        return
    a = np.asarray(id5_raw_history, float)
    if np.std(a) <= Z_REF_MAX_STD_CM:
        candidate = ID5_HEIGHT_CM - float(np.median(a))
        if abs(candidate) <= Z_REF_MAX_CORRECTION_CM:
            z_reference_offset = candidate


def color_blob(hsv, exclusion, ranges):
    mask = np.zeros(hsv.shape[:2],np.uint8)
    for lo,hi in ranges:
        mask |= cv2.inRange(hsv,np.array(lo,np.uint8),np.array(hi,np.uint8))
    mask = cv2.bitwise_and(mask,exclusion)
    kernel = np.ones((5,5),np.uint8)
    mask = cv2.morphologyEx(mask,cv2.MORPH_OPEN,kernel)
    mask = cv2.morphologyEx(mask,cv2.MORPH_CLOSE,kernel)
    contours,_ = cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    contours = [c for c in contours if cv2.contourArea(c)>=70]
    if not contours: return None
    c = max(contours,key=cv2.contourArea)
    m = cv2.moments(c)
    if not m['m00']: return None
    uv = np.array([m['m10']/m['m00'],m['m01']/m['m00']],float)
    return uv,c

def center_blob_depth(depth, contour, uv):
    # Seleccionar SOLO el interior central del marcador; evitar bordes/fondo.
    x,y,w,h = cv2.boundingRect(contour)
    mask = np.zeros((h,w),np.uint8)
    local = contour-np.array([[[x,y]]],dtype=contour.dtype)
    cv2.drawContours(mask,[local],-1,255,-1)
    yy,xx = np.ogrid[y:y+h,x:x+w]
    radius = max(3,min(w,h)*0.22)
    central = ((xx-uv[0])**2+(yy-uv[1])**2 <= radius**2)
    vals = depth[y:y+h,x:x+w][(mask>0)&central]
    vals = vals[vals>0]
    if vals.size<MIN_VALID: return None
    # Mediana y MAD para rechazar saltos/fondo.
    med = float(np.median(vals))
    mad = float(np.median(np.abs(vals.astype(float)-med)))
    tolerance = max(3.0,3.5*1.4826*mad)
    vals = vals[np.abs(vals.astype(float)-med)<=tolerance]
    if vals.size<MIN_VALID: return None
    return float(np.median(vals))*scale*100

# ---- paralaje
def _rayo(uv):
    r = np.asarray(rs.rs2_deproject_pixel_to_point(intr, [float(uv[0]), float(uv[1])], 1.0), float)
    return r / np.linalg.norm(r)

def _pixel(p_cm):
    return np.asarray(rs.rs2_project_point_to_pixel(intr, [float(v) / 100.0 for v in p_cm]), np.float32)

def xy_elevado_cm(uv, h_cm):
    """Píxel de un punto que está a h_cm sobre el piso -> (x, y) cm del área.
    Corta el rayo con el plano a h_cm, baja ese punto al piso y le aplica la homografía."""
    if H is None or plane is None:
        return None
    r = _rayo(uv)
    n, o = plane['normal'], plane['origin']
    den = float(np.dot(r, n))
    if abs(den) < 1e-9:
        return None
    t = (h_cm + float(np.dot(o, n))) / den
    if t <= 0:
        return None
    return xy_from_pixel(_pixel(t * r - h_cm * n))

# ---- dibujo de vectores de dirección (solo visual)
def pixel_de_xy_m(puntos_m, h_cm=0.0):
    """(x, y) en m del área, a h_cm sobre el piso -> píxeles (inverso de la pose)."""
    p = np.asarray(puntos_m, np.float32).reshape(-1, 1, 2) * 100.0
    uv = cv2.perspectiveTransform(p, np.linalg.inv(H)).reshape(-1, 2)
    if not PARALAJE or plane is None or h_cm == 0.0:
        return uv
    n, o = plane['normal'], plane['origin']
    salida = []
    for q in uv:
        r = _rayo(q)
        piso = (float(np.dot(o, n)) / float(np.dot(r, n))) * r
        salida.append(_pixel(piso + h_cm * n))
    return np.asarray(salida, float)

def _ip(uv):
    return tuple(int(round(float(v))) for v in uv)

def texto_con_borde(image, texto, pos, color, escala=0.6):
    cv2.putText(image, texto, pos, cv2.FONT_HERSHEY_SIMPLEX, escala, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(image, texto, pos, cv2.FONT_HERSHEY_SIMPLEX, escala, color, 1, cv2.LINE_AA)

def flecha_mundo(image, p0_m, angulo_deg, largo_m, color, grosor, h_cm=0.0):
    a = math.radians(angulo_deg)
    p1_m = (p0_m[0] + largo_m * math.cos(a), p0_m[1] + largo_m * math.sin(a))
    px = pixel_de_xy_m([p0_m, p1_m], h_cm)
    cv2.arrowedLine(image, _ip(px[0]), _ip(px[1]), color, grosor, cv2.LINE_AA, tipLength=0.15)
    return px[1]

def dibujar_vectores(image, esquinas, pose, offset_deg, nombre, color_eje, es_arana, messages, h_cm=0.0):
    """Flecha gruesa: eje esquina 0 -> esquina 1 del ArUco (como en la v4.1).
    Araña: verde = frente (yaw que se envía), morada = izquierda, punto cian = centro de giro.
    Cajón: verde = yaw con YAW_CAJON_OFFSET_DEG (solo si el offset no es 0)."""
    c = marker_center(esquinas)
    v = esquinas[1] - esquinas[0]
    cv2.arrowedLine(image, _ip(c), _ip(c + 1.6 * v), color_eje, 3, cv2.LINE_AA, tipLength=0.25)
    yaw = pose['yaw']
    eje = (yaw - offset_deg + 180) % 360 - 180
    p0 = (pose['x'], pose['y'])
    if es_arana or offset_deg != 0:
        punta = flecha_mundo(image, p0, yaw, LARGO_VECTOR_M, (0, 255, 0), 2, h_cm)
        texto_con_borde(image, 'FRENTE' if es_arana else 'YAW', _ip(punta + (6, -6)), (0, 255, 0), 0.5)
    if es_arana:
        flecha_mundo(image, p0, yaw + 90.0, 0.6 * LARGO_VECTOR_M, (255, 0, 255), 2, h_cm)
        a = math.radians(yaw)
        cg = (p0[0] + OFFSET_MARCADOR_M * math.cos(a), p0[1] + OFFSET_MARCADOR_M * math.sin(a))
        cv2.circle(image, _ip(pixel_de_xy_m([cg], h_cm)[0]), 6, (255, 255, 0), -1, cv2.LINE_AA)
    texto_con_borde(image, f'{nombre} yaw {yaw:+.0f} deg', (_ip(c)[0] + 14, _ip(c)[1] - 14), (255, 255, 255))
    messages.append(f'{nombre}: X={pose["x"]*100:.1f} Y={pose["y"]*100:.1f} cm  yaw={yaw:+.1f} deg '
                    f'(eje 0->1 del ArUco {eje:+.1f} deg, offset {offset_deg:+.1f})')

# =====================================================================================================
# v43: OBSTÁCULOS POR CONTORNOS (detección RGB de KENON, 11/11) + paralaje + cajas como círculos
# =====================================================================================================
# Parámetros (variables de entorno). La araña se excluye con un CILINDRO de radio RADIO_ARANA_M +
# MARGEN_EXCLUSION_M alrededor del CENTRO DE GIRO (ArUco 4 + OFFSET_MARCADOR_M hacia el frente), del piso
# hasta ALTURA_ARANA_CM: en la imagen se tapa la unión de los dos círculos (abajo y arriba), porque el
# cuerpo elevado se ve corrido por el paralaje. Antes era un círculo de 0.38 m alrededor del ArUco en el piso.
RADIO_ARANA_M = float(os.getenv('RADIO_ARANA_M', '0.26'))          # medido por KENON (patas abiertas)
MARGEN_EXCLUSION_M = float(os.getenv('MARGEN_EXCLUSION_M', '0.04'))
EXCLUIR_CAJON_M = float(os.getenv('EXCLUIR_CAJON_M', '0.27'))
OBS_MIN_HEIGHT_CM = float(os.getenv('OBS_MIN_HEIGHT_CM', '5'))       # más bajo que esto = piso
OBS_PARALAJE = os.getenv('OBS_PARALAJE', '1') != '0'                 # corregir con la altura medida
OBS_MAX_CIRCULOS = int(os.getenv('OBS_MAX_CIRCULOS', '4'))           # círculos por caja (lado largo)
OBS_MARGEN_M = float(os.getenv('OBS_MARGEN_M', '0.01'))              # se suma al radio de cada círculo (la huella medida sale ~5 mm más chica)
RGB_MIN_AREA_PX = int(os.getenv('RGB_MIN_AREA_PX', '750'))
RGB_MAX_AREA_FRAC = 0.12
RGB_COLOR_DIFF = int(os.getenv('RGB_COLOR_DIFF', '28'))
RGB_GRAY_DIFF = int(os.getenv('RGB_GRAY_DIFF', '38'))
RGB_MIN_CONTRAST_FRAC = 0.32
# Seguimiento temporal de cajas (m y s)
OBS_CONFIRMACIONES = 3          # lecturas positivas antes de publicar una caja nueva
OBS_PERSISTENCIA_S = 1.2        # conservar cajas brevemente perdidas
OBS_ASOCIACION_M = 0.22         # distancia máxima entre centros para asociar
OBS_ALPHA = 0.30                # suavizado
OBS_RADIO_INCIERTO_M = 0.03     # margen extra mientras no se ve
ARANA_RECUERDO_S = 1.0          # si se pierde el ArUco 4, se sigue excluyendo su última pose este tiempo

obstacle_tracks = []
obstacle_next_id = 1
ultima_arana = {'pose': None, 't': -1e9}


def centro_giro(pose):
    a = math.radians(pose['yaw'])
    return (pose['x'] + OFFSET_MARCADOR_M * math.cos(a), pose['y'] + OFFSET_MARCADOR_M * math.sin(a))


def _circulo_xy(cx, cy, r, n=28):
    return [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n)]


def tapar_cilindro(roi, cx, cy, r, h_cm):
    """Pone en 0 la silueta en la imagen de un cilindro de radio r (m) del piso hasta h_cm."""
    pts = list(pixel_de_xy_m(_circulo_xy(cx, cy, r), 0.0))
    if h_cm > 0.0:
        pts += list(pixel_de_xy_m(_circulo_xy(cx, cy, r), h_cm))
    hull = cv2.convexHull(np.rint(np.asarray(pts, np.float32)).astype(np.int32))
    cv2.fillConvexPoly(roi, hull, 0)


def altura_contorno_cm(depth, contour, mask_obj):
    """Altura (cm) de la cara de arriba del objeto, con la profundidad: percentil 75 de las alturas sobre el
    piso dentro del contorno (sin el borde). None si no hay datos suficientes. Devuelve también la máscara
    de los píxeles de la cara de arriba (a menos de 3 cm de esa altura)."""
    if plane is None:
        return None, None
    interior = cv2.erode(mask_obj, np.ones((7, 7), np.uint8))
    ys, xs = np.nonzero((interior > 0) & (depth > 0))
    if xs.size < 30:
        return None, None
    paso = max(1, xs.size // 400)
    zs = []
    for u, v in zip(xs[::paso], ys[::paso]):
        d_cm = float(depth[v, u]) * scale * 100.0
        zs.append(z_from_point(point3d((u, v), d_cm)))
    zs = np.asarray(zs, float)
    altos = zs[zs >= OBS_MIN_HEIGHT_CM]
    if altos.size < 15:
        return None, None
    h = float(np.percentile(altos, 75))
    # máscara de la cara de arriba: píxeles cuya altura está a menos de 3 cm de h (muestra densa por bloques)
    arriba = np.zeros_like(mask_obj)
    for u, v, z in zip(xs[::paso], ys[::paso], zs):
        if abs(z - h) <= 3.0:
            cv2.circle(arriba, (int(u), int(v)), max(2, int(paso ** 0.5) + 2), 255, -1)
    arriba = cv2.bitwise_and(arriba, mask_obj)
    return h, arriba


def caja_desde_contorno(contour, h_cm, mask_arriba):
    """Contorno en la imagen -> caja en el piso: (cx, cy, largo, ancho, ang_deg) en m y grados.
    Con OBS_PARALAJE y la altura medida se usa la CARA DE ARRIBA proyectada a su altura (la huella de una
    caja recta); si no, el contorno completo proyectado al piso (más grande: conservador)."""
    pts_xy = None
    if OBS_PARALAJE and h_cm is not None and mask_arriba is not None and cv2.countNonZero(mask_arriba) > 60:
        cs, _ = cv2.findContours(mask_arriba, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if cs:
            hull = cv2.convexHull(max(cs, key=cv2.contourArea)).reshape(-1, 2)
            q = [xy_elevado_cm(p, h_cm) for p in hull]
            if all(v is not None for v in q) and len(q) >= 3:
                pts_xy = np.asarray(q, np.float32) / 100.0
    if pts_xy is None:
        hull = cv2.convexHull(contour).reshape(-1, 2).astype(np.float32)
        pts_xy = cv2.perspectiveTransform(hull.reshape(1, -1, 2), H)[0] / 100.0
    (cx, cy), (w, h), ang = cv2.minAreaRect(pts_xy.astype(np.float32))
    # minAreaRect: 'ang' es la dirección del lado w. Se regresa largo = lado mayor y su dirección.
    if w >= h:
        largo, ancho, ang_l = w, h, ang
    else:
        largo, ancho, ang_l = h, w, ang + 90.0
    return float(cx), float(cy), float(largo), float(ancho), float(ang_l)


def circulos_de_caja(cx, cy, largo, ancho, ang_deg, extra=0.0):
    """Caja -> n círculos a lo largo del lado largo que la cubren (n = ceil(largo/ancho), máx. OBS_MAX_CIRCULOS)."""
    n = max(1, min(OBS_MAX_CIRCULOS, int(math.ceil(largo / max(ancho, 1e-3) - 1e-6))))
    seg = largo / n
    r = math.hypot(seg / 2.0, ancho / 2.0) + OBS_MARGEN_M + extra
    a = math.radians(ang_deg)
    return [(cx + (-largo / 2.0 + seg * (i + 0.5)) * math.cos(a), cy + (-largo / 2.0 + seg * (i + 0.5)) * math.sin(a), r)
            for i in range(n)]


def detectar_obstaculos(depth, image, arana_pose, cajon_pose, visible, display, deposito=None):
    """Candidatos por contraste de color + bordes (detector RGB de KENON). El cartón se estima como el color
    dominante del área. Devuelve cajas {x, y, largo, ancho, ang, h} en m (h en cm o None)."""
    if H is None or not all(i in last_ref for i in range(4)):
        return []
    h_img, w_img = image.shape[:2]
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(image, (5, 5), 0)
    lab = cv2.cvtColor(blur, cv2.COLOR_BGR2LAB)
    poly = np.rint([marker_center(last_ref[i]) for i in range(4)]).astype(np.int32)
    roi = np.zeros((h_img, w_img), np.uint8)
    cv2.fillPoly(roi, [poly], 255)
    roi = cv2.erode(roi, np.ones((25, 25), np.uint8))
    # ArUcos y su cinta
    for c in (visible or {}).values():
        center = marker_center(c)
        r = int(max(24, np.max(np.linalg.norm(c - center, axis=1)) * 1.7))
        cv2.circle(roi, tuple(np.rint(center).astype(int)), r, 0, -1)
    # araña (cilindro alrededor del centro de giro) y cajón
    zonas = []
    if arana_pose is not None:
        cg = centro_giro(arana_pose)
        zonas.append((cg, RADIO_ARANA_M + MARGEN_EXCLUSION_M))
        tapar_cilindro(roi, cg[0], cg[1], RADIO_ARANA_M + MARGEN_EXCLUSION_M, ALTURA_ARANA_CM)
    if cajon_pose is not None:
        zonas.append(((cajon_pose['x'], cajon_pose['y']), EXCLUIR_CAJON_M))
        tapar_cilindro(roi, cajon_pose['x'], cajon_pose['y'], EXCLUIR_CAJON_M, ID5_HEIGHT_CM)
    if deposito is not None:                           # v44: la estación de depósito no es obstáculo
        r_dep = deposito['radio_m'] + DEPOSITO_MARGEN_M
        zonas.append(((deposito['caja_x'], deposito['caja_y']), r_dep))
        tapar_cilindro(roi, deposito['caja_x'], deposito['caja_y'], r_dep, DEPOSITO_ALTO_CM)
    samples = lab[roi > 0]
    if len(samples) < 500:
        return []
    fondo = np.median(samples[::max(1, len(samples) // 25000)], axis=0)
    delta = np.abs(lab.astype(np.float32) - fondo)
    chroma = np.linalg.norm(delta[:, :, 1:], axis=2)
    lum = delta[:, :, 0]
    diferente = ((chroma >= RGB_COLOR_DIFF) | (lum >= RGB_GRAY_DIFF)).astype(np.uint8) * 255
    diferente = cv2.bitwise_and(diferente, roi)
    edges = cv2.Canny(cv2.GaussianBlur(gray, (5, 5), 0), 55, 125)
    edges = cv2.bitwise_and(edges, roi)
    mask = cv2.morphologyEx(diferente, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    found = []
    max_area = float(np.count_nonzero(roi)) * RGB_MAX_AREA_FRAC
    dilated_edges = cv2.dilate(edges, np.ones((5, 5), np.uint8))
    for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:30]:
        area = cv2.contourArea(contour)
        if not RGB_MIN_AREA_PX <= area <= max_area:
            continue
        x, y, cw, ch = cv2.boundingRect(contour)
        if min(cw, ch) < 15 or max(cw, ch) / max(1, min(cw, ch)) > 5.0:
            continue
        hull_area = cv2.contourArea(cv2.convexHull(contour))
        if hull_area <= 0 or area / hull_area < 0.52:
            continue
        objmask = np.zeros((h_img, w_img), np.uint8)
        cv2.drawContours(objmask, [contour], -1, 255, -1)
        n = cv2.countNonZero(objmask)
        if n < RGB_MIN_AREA_PX:
            continue
        if cv2.countNonZero(cv2.bitwise_and(diferente, objmask)) / n < RGB_MIN_CONTRAST_FRAC:
            continue
        boundary = np.zeros((h_img, w_img), np.uint8)
        cv2.drawContours(boundary, [contour], -1, 255, 2)
        if cv2.countNonZero(cv2.bitwise_and(boundary, dilated_edges)) < max(12, int(cv2.arcLength(contour, True) * 0.08)):
            continue
        h_cm, arriba = altura_contorno_cm(depth, contour, objmask)
        cx, cy, largo, ancho, ang = caja_desde_contorno(contour, h_cm, arriba)
        semi_diag = 0.5 * math.hypot(largo, ancho)
        if not 0.025 <= semi_diag <= 0.65:
            continue
        if any(math.hypot(cx - z[0][0], cy - z[0][1]) < z[1] for z in zonas):
            continue
        found.append({'x': cx, 'y': cy, 'largo': largo, 'ancho': ancho, 'ang': ang, 'h': h_cm})
        cv2.drawContours(display, [contour], -1, (0, 0, 255), 2)
    return found


def _ang_cercano(a, ref):
    """a (grados, periodo 180) llevado al equivalente más cercano a ref."""
    return ref + ((a - ref + 90.0) % 180.0 - 90.0)


def seguir_obstaculos(detecciones, ahora, arana_cg):
    """Asociación temporal y suavizado por CAJA. Una ausencia aislada no la elimina, y una caja tapada por la
    araña (centro a menos de su semidiagonal + el radio de exclusión de la araña + 0.10 m) no se elimina."""
    global obstacle_tracks, obstacle_next_id
    disponibles = set(range(len(detecciones)))
    pares = []
    for i, tr in enumerate(obstacle_tracks):
        for j, det in enumerate(detecciones):
            d = math.hypot(tr['x'] - det['x'], tr['y'] - det['y'])
            if d <= OBS_ASOCIACION_M + 0.25 * max(tr['largo'], det['largo']):
                pares.append((d, i, j))
    usados = set()
    for _, i, j in sorted(pares):
        if i in usados or j not in disponibles:
            continue
        tr, det = obstacle_tracks[i], detecciones[j]
        a = OBS_ALPHA
        tr['x'] = (1 - a) * tr['x'] + a * det['x']
        tr['y'] = (1 - a) * tr['y'] + a * det['y']
        tr['largo'] = max(det['largo'], (1 - a) * tr['largo'] + a * det['largo'])   # no encoger de golpe
        tr['ancho'] = max(det['ancho'], (1 - a) * tr['ancho'] + a * det['ancho'])
        tr['ang'] = (1 - a) * tr['ang'] + a * _ang_cercano(det['ang'], tr['ang'])
        if det['h'] is not None:
            tr['h'] = det['h'] if tr['h'] is None else (1 - a) * tr['h'] + a * det['h']
        tr['ultimo'] = ahora
        tr['aciertos'] += 1
        usados.add(i)
        disponibles.remove(j)
    for j in disponibles:
        obstacle_tracks.append({**detecciones[j], 'id': obstacle_next_id, 'ultimo': ahora, 'aciertos': 1})
        obstacle_next_id += 1
    def tapada(tr):
        if arana_cg is None:
            return False
        lim = RADIO_ARANA_M + MARGEN_EXCLUSION_M + 0.5 * math.hypot(tr['largo'], tr['ancho']) + 0.10
        return math.hypot(tr['x'] - arana_cg[0], tr['y'] - arana_cg[1]) < lim
    obstacle_tracks = [tr for tr in obstacle_tracks
                       if ahora - tr['ultimo'] <= OBS_PERSISTENCIA_S or (tr['aciertos'] >= OBS_CONFIRMACIONES and tapada(tr))]
    cajas, circulos = [], []
    for tr in obstacle_tracks:
        if tr['aciertos'] < OBS_CONFIRMACIONES:
            continue
        edad = max(0.0, ahora - tr['ultimo'])
        extra = OBS_RADIO_INCIERTO_M if edad > 0.15 else 0.0
        cajas.append({'id': tr['id'], 'x': round(tr['x'], 3), 'y': round(tr['y'], 3), 'largo': round(tr['largo'], 3),
                      'ancho': round(tr['ancho'], 3), 'ang': round(tr['ang'] % 180.0, 1),
                      'h': None if tr['h'] is None else round(tr['h'], 1), 'visto_hace_s': round(edad, 2)})
        for cx, cy, r in circulos_de_caja(tr['x'], tr['y'], tr['largo'], tr['ancho'], tr['ang'], extra):
            circulos.append({'x': round(cx, 3), 'y': round(cy, 3), 'r': round(r, 3), 'radio': round(r, 3), 'caja': tr['id']})
    return cajas, circulos


def dibujar_cajas(image, cajas, circulos):
    for c in cajas:
        a = math.radians(c['ang'])
        ux, uy, vx, vy = math.cos(a), math.sin(a), -math.sin(a), math.cos(a)
        esq = [(c['x'] + sx * c['largo'] / 2 * ux + sy * c['ancho'] / 2 * vx,
                c['y'] + sx * c['largo'] / 2 * uy + sy * c['ancho'] / 2 * vy) for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
        for h in (0.0, c['h'] or 0.0):
            px = np.rint(pixel_de_xy_m(esq, h)).astype(np.int32)
            cv2.polylines(image, [px], True, (0, 255, 255), 2, cv2.LINE_AA)
        p = _ip(pixel_de_xy_m([(c['x'], c['y'])], c['h'] or 0.0)[0])
        texto_con_borde(image, f"caja {c['id']}: {c['largo']*100:.0f}x{c['ancho']*100:.0f} cm h={c['h'] if c['h'] is not None else '?'}",
                        (p[0] + 10, p[1]), (0, 255, 255), 0.5)
    for o in circulos:
        px = np.rint(pixel_de_xy_m(_circulo_xy(o['x'], o['y'], o['r'], 36), 0.0)).astype(np.int32)
        cv2.polylines(image, [px], True, (255, 0, 255), 1, cv2.LINE_AA)


ultimo_deposito = {'dep': None, 't': -1e9}


def deposito_desde_aruco(c):
    """Esquinas del ArUco 7 en la imagen -> estación de depósito en el mundo (m), o None.
    Dirección ArUco -> punto = del borde de arriba (esquinas 0-1) al de abajo (3-2) del marcador, el lado
    de la leyenda impresa. Se calcula con las esquinas en el mundo (no con yaw ± 90°), así no depende de
    si el marco está espejado."""
    if H is None:
        return None
    if PARALAJE:
        q = [xy_elevado_cm(p, DEPOSITO_ALTURA_CM) for p in c]
        if any(p is None for p in q):
            return None
        q = np.asarray(q, float) / 100.0
    else:
        q = cv2.perspectiveTransform(np.asarray(c, np.float32).reshape(1, 4, 2), H)[0] / 100.0
    centro = q.mean(axis=0)
    eje = q[1] - q[0]
    abajo = (q[3] + q[2]) / 2.0 - (q[0] + q[1]) / 2.0
    if np.linalg.norm(eje) < 1e-5 or np.linalg.norm(abajo) < 1e-5:
        return None
    u = abajo / np.linalg.norm(abajo)
    if DEPOSITO_HACIA == 'contrario':          # 26/11: la caja queda del lado contrario a la leyenda
        u = -u
    punto = centro + DEPOSITO_OFFSET_M * u
    centro_caja = centro + (DEPOSITO_LARGO_M / 2.0 - DEPOSITO_ATRAS_M) * u
    return {'x': float(centro[0]), 'y': float(centro[1]),
            'yaw': float((math.degrees(math.atan2(eje[1], eje[0])) + 180) % 360 - 180),
            'dir_deg': float(math.degrees(math.atan2(u[1], u[0]))),
            'punto_x': float(punto[0]), 'punto_y': float(punto[1]), 'z_punto_m': DEPOSITO_Z_PUNTO_M,
            'caja_x': float(centro_caja[0]), 'caja_y': float(centro_caja[1]),
            'largo_m': DEPOSITO_LARGO_M, 'ancho_m': DEPOSITO_ANCHO_M,
            'radio_m': float(0.5 * math.hypot(DEPOSITO_LARGO_M, DEPOSITO_ANCHO_M))}


def dibujar_deposito(image, dep, messages):
    a = math.radians(dep['dir_deg'])
    u = (math.cos(a), math.sin(a)); v = (-u[1], u[0])
    cx, cy, L, W = dep['caja_x'], dep['caja_y'], dep['largo_m'], dep['ancho_m']
    esq = [(cx + sx * L / 2 * u[0] + sy * W / 2 * v[0], cy + sx * L / 2 * u[1] + sy * W / 2 * v[1])
           for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
    for h in (0.0, DEPOSITO_ALTURA_CM):
        px = np.rint(pixel_de_xy_m(esq, h)).astype(np.int32)
        cv2.polylines(image, [px], True, (0, 140, 255), 2, cv2.LINE_AA)
    p0 = pixel_de_xy_m([(dep['x'], dep['y'])], DEPOSITO_ALTURA_CM)[0]
    p1 = pixel_de_xy_m([(dep['punto_x'], dep['punto_y'])], DEPOSITO_Z_PUNTO_M * 100.0)[0]
    cv2.arrowedLine(image, _ip(p0), _ip(p1), (0, 0, 255), 3, cv2.LINE_AA, tipLength=0.2)
    cv2.circle(image, _ip(p1), 9, (0, 0, 255), -1, cv2.LINE_AA)
    afuera = (dep['punto_x'] + 0.30 * u[0], dep['punto_y'] + 0.30 * u[1])
    pa = pixel_de_xy_m([afuera], 0.0)[0]
    pb = pixel_de_xy_m([(dep['punto_x'] + 0.08 * u[0], dep['punto_y'] + 0.08 * u[1])], 0.0)[0]
    cv2.arrowedLine(image, _ip(pa), _ip(pb), (0, 255, 0), 2, cv2.LINE_AA, tipLength=0.2)
    texto_con_borde(image, 'ENTRADA', (_ip(pa)[0] + 6, _ip(pa)[1] + 6), (0, 255, 0), 0.5)
    texto_con_borde(image, 'DEPOSITO (ID7)', (_ip(p0)[0] + 12, _ip(p0)[1] - 12), (0, 140, 255), 0.6)
    messages.append(f"DEPOSITO (ID7): ArUco ({dep['x']*100:.1f}, {dep['y']*100:.1f}) cm -> punto "
                    f"({dep['punto_x']*100:.1f}, {dep['punto_y']*100:.1f}) cm a {DEPOSITO_Z_PUNTO_M*100:.1f} cm de alto, "
                    f"direccion {dep['dir_deg']:+.1f} deg (flecha roja: debe apuntar al disco rojo)"
                    + ('' if dep.get('visto_hace_s', 0.0) < 0.2 else f" [ultima posicion, hace {dep['visto_hace_s']:.1f} s]"))


def dibujar_exclusion_arana(image, arana_pose):
    if arana_pose is None:
        return
    cg = centro_giro(arana_pose)
    r = RADIO_ARANA_M + MARGEN_EXCLUSION_M
    for h in (0.0, ALTURA_ARANA_CM):
        px = np.rint(pixel_de_xy_m(_circulo_xy(cg[0], cg[1], r, 36), h)).astype(np.int32)
        cv2.polylines(image, [px], True, (255, 255, 0), 1, cv2.LINE_AA)


def process(color,depth):
    global H,plane,plane_rms
    image=color.copy()
    gray=cv2.cvtColor(color,cv2.COLOR_BGR2GRAY)
    corners,ids,_=detect(gray)
    visible={}
    if ids is not None:
        for c,i in zip(corners,ids.ravel()):
            if int(i) in range(6) or int(i) == ID_DEPOSITO: visible[int(i)]=np.asarray(c,np.float32).reshape(4,2)
        if visible:
            cv2.aruco.drawDetectedMarkers(image,[visible[i].reshape(1,4,2) for i in visible],np.array(list(visible),np.int32).reshape(-1,1))
    for i in range(4):
        if i in visible: last_ref[i]=visible[i].copy()
    if H is None and all(i in visible for i in range(4)):
        xy_samples.append(np.array([marker_center(visible[i]) for i in range(4)]))
        if len(xy_samples)>=N_XY:
            candidate=cv2.getPerspectiveTransform(np.median(np.stack(xy_samples),axis=0).astype(np.float32),REF_CM)
            if np.isfinite(candidate).all(): H=candidate
            xy_samples.clear()
    if plane is None and all(i in visible for i in range(4)):
        pts=marker_depth_points(depth,visible)
        if len(pts)>=24: plane_samples.append(pts)
        if len(plane_samples)>=N_PLANE:
            candidate,rms=fit_plane(np.vstack(plane_samples))
            if candidate is not None:
                plane,plane_rms=candidate,rms
                id5_raw_history.clear()
                print('Plano Z calibrado. RMS:',round(rms,2),'cm')
            plane_samples.clear()
    # Enviar SOLO poses actuales: si no se ve el ArUco 4, el robot debe detenerse.
    # Yaw = direccion del borde superior (esquina 0 -> esquina 1) en XY mundial.
    # La orientacion fisica del robot/cajon depende de como esten montados los marcadores.
    def pose_aruco(mid, offset_deg, h_cm):
        if mid not in visible or H is None:
            return None
        c = visible[mid]
        if PARALAJE:
            q = [xy_elevado_cm(p, h_cm) for p in c]
            if any(p is None for p in q):
                return None
            q = np.asarray(q, float) / 100.0
        else:
            q = cv2.perspectiveTransform(c.reshape(1, 4, 2), H)[0] / 100.0
        centro = q.mean(axis=0)
        eje = q[1] - q[0]
        if np.linalg.norm(eje) < 1e-5:
            return None
        yaw = (math.degrees(math.atan2(eje[1], eje[0])) + offset_deg + 180) % 360 - 180
        return {'x': float(centro[0]), 'y': float(centro[1]), 'yaw': float(yaw)}
    arana_pose = pose_aruco(4, YAW_ARANA_OFFSET_DEG, ALTURA_ARANA_CM)
    cajon_pose = pose_aruco(5, YAW_CAJON_OFFSET_DEG, ID5_HEIGHT_CM)
    deposito = deposito_desde_aruco(visible[ID_DEPOSITO]) if ID_DEPOSITO in visible else None
    if deposito is not None:
        ultimo_deposito.update(dep=deposito, t=time.monotonic())
    elif ultimo_deposito['dep'] is not None:            # la estación es fija: si se tapa, vale la última
        deposito = dict(ultimo_deposito['dep'])
    if deposito is not None:
        deposito['visto_hace_s'] = round(time.monotonic() - ultimo_deposito['t'], 2)
    area_udp = None
    if H is not None and all(i in last_ref for i in range(4)):
        area_udp = (REF_CM / 100.0).tolist()
    ahora_obst = time.monotonic()
    if arana_pose is not None:
        ultima_arana.update(pose=arana_pose, t=ahora_obst)
    arana_excl = arana_pose if arana_pose is not None else (
        ultima_arana['pose'] if ahora_obst - ultima_arana['t'] <= ARANA_RECUERDO_S else None)
    process.n_cuadro = getattr(process, 'n_cuadro', 0) + 1   # [v5] OBS_CADA=1 -> idéntico a la v43
    if OBS_CADA <= 1 or not hasattr(process, 'obs_cache') or process.n_cuadro % OBS_CADA == 0:
        if H is not None and plane is not None:
            detectadas = detectar_obstaculos(depth, color, arana_excl, cajon_pose, visible, image, deposito)
        else:
            detectadas = []
        cajas, circulos = seguir_obstaculos(detectadas, ahora_obst, centro_giro(arana_excl) if arana_excl else None)
        process.obs_cache = (detectadas, cajas, circulos)
    else:
        detectadas, cajas, circulos = process.obs_cache
    paquete = {
        'estado': ('CALIBRANDO' if H is None or (PARALAJE and plane is None)
                   else 'OK' if arana_pose and cajon_pose else 'SIN_MARCADORES'),
        'arana': arana_pose, 'target': cajon_pose, 'area': area_udp,
        'obstaculos': circulos, 'cajas': cajas, 'deposito': deposito
    }
    paquete.update(V5_EXTRA)   # [v5] seq, t, punta, vision ('deposito' es el de la v44)
    paquete['objeto'] = None   # [v5] se llena abajo con el objeto rojo; el envío UDP se movió al final de process()
    if all(i in last_ref for i in range(4)):
        poly=np.rint([marker_center(last_ref[i]) for i in range(4)]).astype(np.int32)
        cv2.polylines(image,[poly],True,(0,255,0),3,cv2.LINE_AA)
    else:
        for a,b in ((0,1),(1,2),(2,3),(3,0)):
            if a in last_ref and b in last_ref:
                cv2.line(image,tuple(np.rint(marker_center(last_ref[a])).astype(int)),tuple(np.rint(marker_center(last_ref[b])).astype(int)),(0,255,0),3,cv2.LINE_AA)
    if 0 in last_ref:
        origin=tuple(np.rint(marker_center(last_ref[0])).astype(int))
        cv2.drawMarker(image,origin,(255,255,255),cv2.MARKER_CROSS,25,2)
        cv2.circle(image,origin,6,(0,0,255),-1)
    if H is not None:
        dibujar_cajas(image, cajas, circulos)
        dibujar_exclusion_arana(image, arana_excl)
    messages=[f'Obstaculos: {len(cajas)} cajas -> {len(circulos)} circulos | detectadas en este cuadro: {len(detectadas)} | '
              f'exclusion arana r={RADIO_ARANA_M + MARGEN_EXCLUSION_M:.2f} m (centro de giro), paralaje cajas '
              + ('SI' if OBS_PARALAJE else 'NO'),
              f'XY: {"CALIBRADO" if H is not None else f"calibrando {len(xy_samples)}/{N_XY}"}',
              f'Z piso: {f"CALIBRADO RMS={plane_rms:.2f} cm" if plane is not None else f"calibrando {len(plane_samples)}/{N_PLANE}"}',
              f'ArUcos visibles: {sorted(visible)}']
    for i in range(4):
        if i in last_ref:
            x,y=REF_CM[i]
            messages.append(f'ID{i}: X={x:.1f} Y={y:.1f} Z=0 cm'+(' [ultima posicion]' if i not in visible else ''))
    if H is not None:
        messages.append('Paralaje ArUcos: ' + (f'CORREGIDO (arana {ALTURA_ARANA_CM:.1f} cm, cajon {ID5_HEIGHT_CM:.1f} cm)'
                        + ('' if plane is not None else ' - esperando plano Z, estado CALIBRANDO')
                        if PARALAJE else 'SIN CORREGIR (PARALAJE=0)'))
        for mid, pose, off, nombre, col, es_arana, h in ((4, arana_pose, YAW_ARANA_OFFSET_DEG, 'ARANA (ID4)', (255, 128, 0), True, ALTURA_ARANA_CM),
                                                         (5, cajon_pose, YAW_CAJON_OFFSET_DEG, 'CAJON (ID5)', (0, 0, 255), False, ID5_HEIGHT_CM)):
            if pose is None:
                messages.append(f'{nombre}: ' + ('no visible' if mid not in visible else 'esperando plano Z'))
            else:
                dibujar_vectores(image, visible[mid], pose, off, nombre, col, es_arana, messages, h)
        if deposito is not None:
            dibujar_deposito(image, deposito, messages)
        else:
            messages.append('DEPOSITO (ID7): no visible')
        messages.append('Flechas: gruesa = eje 0->1 del ArUco | verde = frente (yaw enviado) | morada = izquierda | '
                        f'punto cian = centro de giro ({OFFSET_MARCADOR_M*100:.1f} cm)')
    if 5 in visible and plane is not None:
        raw = robust_marker_depth(depth, visible[5])
        if raw is not None:
            stable = filter_z('ID5', raw)
            if ENABLE_Z_REFERENCE:
                update_z_reference(raw)
            offset_text = f'{z_reference_offset:+.2f}' if z_reference_offset is not None else 'pendiente'
            messages.append(f'ID5 (real {ID5_HEIGHT_CM:.1f}): Z bruta={raw:.2f} filtrada={stable:.2f} error bruto={stable-ID5_HEIGHT_CM:+.2f} cm')
            messages.append(f'Correccion Z de referencia: {offset_text} cm (solo offset local)')
        else:
            messages.append('ID5: profundidad no valida')
    elif 5 in visible:
        messages.append('ID5: esperando plano Z')
    exclusion=np.full(gray.shape,255,np.uint8)
    for c in visible.values(): cv2.fillConvexPoly(exclusion,np.rint(c).astype(np.int32),0)
    exclusion=cv2.erode(exclusion,np.ones((13,13),np.uint8))
    hsv=cv2.cvtColor(color,cv2.COLOR_BGR2HSV)
    for name,ranges,bgr in [('CONTINUUM',HSV_ORANGE,(0,165,255)),('TARGET',HSV_RED,(0,0,255))]:
        result=color_blob(hsv,exclusion,ranges)
        if result is None:
            messages.append(name+': no detectado')
            continue
        uv,contour=result
        cv2.drawContours(image,[contour],-1,bgr,2)
        cv2.drawMarker(image,tuple(np.rint(uv).astype(int)),bgr,cv2.MARKER_CROSS,17,2)
        xy=xy_from_pixel(uv)
        xytext=f'X~{xy[0]:.1f} Y~{xy[1]:.1f}' if xy is not None else 'XY pendiente'
        d=center_blob_depth(depth,contour,uv)
        if plane is None or d is None:
            messages.append(f'{name}: {xytext} Z=-- cm')
            continue
        surface=point3d(uv,d)
        center=surface.copy()
        if name=='CONTINUUM':
            # Centro geometrico de semiesfera: aprox. 2.5 cm detras
            # de su punto frontal, sobre la linea de observacion.
            center += HEMISPHERE_RADIUS_CM*surface/max(np.linalg.norm(surface),1e-9)
        raw=z_from_point(center)
        stable=filter_z(name,raw)
        if name=='TARGET':   # [v5] XY con paralaje: el punto de la cara de arriba se baja al piso y se le aplica la homografía
            xy_c=xy_from_pixel(_pixel(center-raw*plane['normal']))
            if xy_c is not None and xy is not None:
                paquete['objeto']={'x_cm':round(float(xy_c[0]),2),'y_cm':round(float(xy_c[1]),2),
                                   'z_cm':round(float(corrected_z(stable)),2),'z_bruta_cm':round(float(raw),2),
                                   'x_proy_cm':round(float(xy[0]),2),'y_proy_cm':round(float(xy[1]),2),
                                   'u':round(float(uv[0]),1),'v':round(float(uv[1]),1),'area_px':float(cv2.contourArea(contour))}
        messages.append(f'{name}: {xytext} Z={max(0,corrected_z(stable)):.2f} cm | Z bruta={raw:.2f} cm')
    # [v5-cajon] ROI del cajon + rojo_presente: clave nueva paquete['cajon'] (no toca colores ni la deteccion)
    _pt = v5.get('punta')
    _uv = (_pt['u_px'], _pt['v_px']) if _pt and _pt.get('u_px') is not None and _pt.get('v_px') is not None else None
    paquete['cajon'], _cajon_poly = cajon_v5_calcular(gray.shape, hsv, exclusion, depth, cajon_pose, arana_pose,
                                                      5 in visible, 4 in visible, _uv)
    cajon_v5_dibujar(image, messages, paquete['cajon'], _cajon_poly)
    if V5_EXTRA.get('vision') is not None:   # [v5]
        paquete['vision']['latencia_ms']=round((time.time()-V5_EXTRA['t'])*1000.0,1)
    if OBJETO_V4:   # [v5-final] 'objeto' con la matemática de medir_objeto_cajon (primer blob de 'rojos')
        paquete['objeto_v43'] = paquete.get('objeto')
        _rj = paquete.get('rojos')
        paquete['objeto'] = dict(_rj[0]) if _rj else None
        messages.append('[v5-final] OBJETO (v4, para el hub): ' + (f"X={_rj[0]['x_cm']:.1f} Y={_rj[0]['y_cm']:.1f} "
                        f"Z={_rj[0]['z_cm']:.1f} cm | frente {_rj[0]['frente_cm']:.1f} izq {_rj[0]['izq_cm']:.1f}" if _rj else 'no')
                        + f" | rojos: {len(_rj) if _rj is not None else 'sin dato'}")
    # [v5] envío UDP (movido aquí para incluir 'objeto')
    try:
        udp_sock.sendto(json.dumps(paquete).encode('utf-8'), (UDP_IP, UDP_PORT))
    except OSError as exc:
        if not hasattr(process, '_last_udp_error') or time.monotonic() - process._last_udp_error > 5:
            print('Error UDP:', exc)
            process._last_udp_error = time.monotonic()
    if v5['contorno'] is not None and v5['listo']:   # [v5] dibujo de la punta (solo visual)
        cv2.drawContours(image,[v5['contorno']],-1,(0,255,255),2)
    pt=v5['punta']
    messages.append(f"[v5] {VERSION_V5} | seq {v5['seq']} | fps {paquete['vision']['fps'] if paquete.get('vision') else '?'} | "
                    f"latencia {paquete['vision'].get('latencia_ms') if paquete.get('vision') else '?'} ms | OBS_CADA {OBS_CADA}")
    messages.append('[v5] PUNTA (vision_v4): ' + (f"frente {pt['frente_rel_cm']:.1f} izq {pt['izq_rel_cm']:.1f} z {pt['z_cm']:.1f} cm"
                    if pt else ('no detectada' if v5['listo'] else 'calibrando vision_v4: ' + v5['texto'])))
    ob=paquete.get('objeto')
    messages.append('[v5] OBJETO ROJO (UDP, paralaje corregido): ' + (f"X={ob['x_cm']:.1f} Y={ob['y_cm']:.1f} Z={ob['z_cm']:.1f} cm" if ob else 'no'))
    messages.append('ID5: referencia Z opcional; verificar en varias alturas')
    messages.append('Panel: XY del continuum y del objeto rojo = proyeccion aproximada. UDP v5: objeto con paralaje, punta = vision_v4')   # [v5]
    for c in cajas:
        messages.append(f"Caja {c['id']}: centro ({c['x']:.2f}, {c['y']:.2f}) m, {c['largo']*100:.0f} x {c['ancho']*100:.0f} cm, "
                        f"ang {c['ang']:.0f} deg, h={c['h'] if c['h'] is not None else '?'} cm, visto hace {c['visto_hace_s']:.1f} s")
    panel=np.full((max(220,26*len(messages)+14),WIDTH,3),(35,35,35),np.uint8)
    for j,line in enumerate(messages):
        cv2.putText(panel,line,(12,25+26*j),cv2.FONT_HERSHEY_SIMPLEX,0.53,(255,255,255),1,cv2.LINE_AA)
    return np.vstack((image,panel))

# =====================================================================================================  [v5]
# v5: punta con vision_v4, ciclo por cuadro en su propio hilo
# =====================================================================================================
# =====================================================================================================  [v5-cajon]
# ROI del cajon y rojo_presente (no toca colores: usa color_blob y HSV_RED de este mismo archivo)
# =====================================================================================================
CAJON_V5 = {'dir': None}


def _cajon_v5_direccion(cajon_pose, arana_pose):
    """-> (vector unitario en el area, nombre del lado, fuente) o (None, None, motivo)."""
    a = math.radians(cajon_pose['yaw'])
    ex = np.array([math.cos(a), math.sin(a)])
    ey = np.array([-math.sin(a), math.cos(a)])
    cands = {'+x': ex, '-x': -ex, '+y': ey, '-y': -ey}
    if CAJON_DIR in cands:
        return cands[CAJON_DIR], CAJON_DIR, 'env:' + CAJON_DIR
    if arana_pose is not None:
        v = np.array([arana_pose['x'] - cajon_pose['x'], arana_pose['y'] - cajon_pose['y']])
        if np.linalg.norm(v) > 1e-6:
            nombre = max(cands, key=lambda k: float(np.dot(cands[k], v)))
            CAJON_V5['dir'] = nombre
            return cands[nombre], nombre, 'arana'
    if CAJON_V5['dir'] is not None:
        return cands[CAJON_V5['dir']], CAJON_V5['dir'], 'cache'
    return None, None, 'sin_direccion (no se ve el ArUco 4 y no hay lado previo)'


def cajon_v5_calcular(shape, hsv, exclusion, depth, cajon_pose, arana_pose, aruco5, aruco4, punta_uv):
    """-> (dict para paquete['cajon'], poligono en pixeles o None). rojo_presente = None si no se pudo mirar."""
    out = {'roi_valida': False, 'aruco5_visible': bool(aruco5), 'aruco4_visible': bool(aruco4),
           'rojo_presente': None, 'rojo_area_px': None, 'prof_mediana_mm': None, 'prof_validos_pct': None,
           'punta_dist_roi_px': None, 'dir': None, 'dir_fuente': None, 'motivo': '', 'version': VERSION_CAJON}
    if H is None or plane is None:
        out['motivo'] = 'calibrando (H o plano Z)'
        return out, None
    if cajon_pose is None:
        out['motivo'] = 'sin pose del ArUco 5'
        return out, None
    d, nombre, fuente = _cajon_v5_direccion(cajon_pose, arana_pose)
    if d is None:
        out['motivo'] = fuente
        return out, None
    out['dir'], out['dir_fuente'] = nombre, fuente
    lat = np.array([-d[1], d[0]])
    origen = np.array([cajon_pose['x'], cajon_pose['y']])
    centro = origen + CAJON_DESPLAZ_M * d
    esquinas = np.array([centro - CAJON_LARGO_M / 2 * lat - CAJON_ANCHO_M / 2 * d,
                         centro + CAJON_LARGO_M / 2 * lat - CAJON_ANCHO_M / 2 * d,
                         centro + CAJON_LARGO_M / 2 * lat + CAJON_ANCHO_M / 2 * d,
                         centro - CAJON_LARGO_M / 2 * lat + CAJON_ANCHO_M / 2 * d])
    px = np.asarray(pixel_de_xy_m(esquinas, CAJON_ROI_ALTURA_CM), float)
    if not np.isfinite(px).all():
        out['motivo'] = 'esquinas del ROI no finitas'
        return out, None
    poly = np.rint(px).astype(np.int32)
    h, w = shape[:2]
    dentro = bool(np.all(poly[:, 0] >= 0) and np.all(poly[:, 0] < w) and np.all(poly[:, 1] >= 0) and np.all(poly[:, 1] < h))
    if cv2.contourArea(poly) <= 0 or not dentro:
        out['motivo'] = 'ROI fuera de la imagen o degenerado'
        return out, poly
    out['roi_valida'] = True
    mascara = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(mascara, poly, 255)
    visible_pct = 100.0 * float(np.count_nonzero(cv2.bitwise_and(exclusion, mascara))) / max(float(np.count_nonzero(mascara)), 1.0)
    out['roi_visible_pct'] = round(visible_pct, 1)
    if visible_pct < CAJON_VISIBLE_MIN_PCT:   # ROI tapado (ArUco/exclusion): NO se puede afirmar "sin rojo"
        out['motivo'] = f'ROI tapado ({visible_pct:.0f}% visible)'
        return out, poly
    res = color_blob(hsv, cv2.bitwise_and(exclusion, mascara), HSV_RED)       # MISMA funcion y MISMO HSV_RED
    out['rojo_presente'] = res is not None
    out['rojo_area_px'] = float(cv2.contourArea(res[1])) if res is not None else 0.0
    vals = depth[mascara > 0]
    ok = vals[vals > 0]
    out['prof_validos_pct'] = round(100.0 * ok.size / max(vals.size, 1), 1)
    out['prof_mediana_mm'] = round(float(np.median(ok)) * scale * 1000.0, 1) if ok.size else None
    if punta_uv is not None:
        out['punta_dist_roi_px'] = round(float(cv2.pointPolygonTest(
            poly.reshape(-1, 1, 2).astype(np.float32), (float(punta_uv[0]), float(punta_uv[1])), True)), 1)
    return out, poly


def cajon_v5_dibujar(image, messages, cajon, poly):
    """Solo visual: recuadro del ROI (verde = valido, rojo = no) y una linea en el panel."""
    if poly is not None:
        col = (0, 255, 0) if cajon['roi_valida'] else (0, 0, 255)
        cv2.polylines(image, [poly], True, col, 2, cv2.LINE_AA)
        txt = 'ROI CAJON' + ('' if cajon['rojo_presente'] is None else (' rojo SI' if cajon['rojo_presente'] else ' rojo NO'))
        cv2.putText(image, txt, tuple(int(v) for v in poly[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    rojo = {None: '?', True: 'SI', False: 'NO'}[cajon['rojo_presente']]
    messages.append(f"[v5] CAJON ROI: valida={cajon['roi_valida']} rojo={rojo} area={cajon['rojo_area_px']} px "
                    f"dir={cajon['dir']}({cajon['dir_fuente']}) visible={cajon.get('roi_visible_pct')}% {cajon['motivo']}")


V5_EXTRA = {}
v5 = {'seq': 0, 'v4': None, 'listo': False, 'texto': 'sin cuadros', 't0': None, 'excl': None,
      'contorno': None, 'fps': deque(maxlen=90), 'jpeg': None, 'punta': None}


def _v4():
    if v5['v4'] is None:
        v5['v4'] = V4.Vision(intr, scale, WIDTH, HEIGHT, cada_aruco=V4_CADA_ARUCO, usar_offset_id5=V4_OFFSET_ID5)
    return v5['v4']


def limitar_busqueda_punta(vis4):
    """Lugar (no color): la punta solo se busca dentro de un cilindro de PUNTA_RADIO_M alrededor del ArUco 4."""
    if v5['excl'] is None:
        v5['excl'] = vis4.excl_base.copy()
    if PUNTA_RADIO_M <= 0 or vis4.pose4 is None or H is None or plane is None:
        vis4.excl_base = v5['excl']
        return
    zona = np.zeros_like(v5['excl'])
    p = vis4.pose4
    pts = list(pixel_de_xy_m(_circulo_xy(p['x'], p['y'], PUNTA_RADIO_M, 36), 0.0))
    pts += list(pixel_de_xy_m(_circulo_xy(p['x'], p['y'], PUNTA_RADIO_M, 36), ALTURA_ARANA_CM))
    cv2.fillConvexPoly(zona, cv2.convexHull(np.rint(np.asarray(pts, np.float32)).astype(np.int32)), 255)
    vis4.excl_base = cv2.bitwise_and(v5['excl'], zona)



# =====================================================================================================  [v5-final]
# Rojos con la geometría de medir_objeto_cajon.py (misma HSV_RED de este archivo, sin cambios)
# =====================================================================================================
v5['rojos'] = None


def rojos_v4(vis4, color, depth):
    """-> lista de blobs rojos (hasta 5, del más grande al más chico) a <= ROJOS_RADIO_CM del ArUco 4, cada uno
    {x_cm, y_cm, z_cm, frente_cm, izq_cm, area_px}; [] si no hay; None si vision_v4 aún no tiene pose del ArUco 4."""
    if vis4.pose4 is None or vis4.excl_base is None:
        return None
    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in HSV_RED:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    excl = vis4.excl_base.copy()
    if vis4.aruco4 is not None:
        cv2.fillConvexPoly(excl, np.rint(vis4.aruco4).astype(np.int32), 0)
    mask = cv2.bitwise_and(mask, cv2.erode(excl, vis4.k_excl))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, vis4.k_morf)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, vis4.k_morf)
    cont, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cont = sorted([c for c in cont if cv2.contourArea(c) >= vis4.area_min], key=cv2.contourArea, reverse=True)
    out = []
    ax, ay, yaw = vis4.pose4['x'] * 100, vis4.pose4['y'] * 100, math.radians(vis4.pose4['yaw'])
    for c in cont[:5]:
        m = cv2.moments(c)
        if not m['m00']:
            continue
        uv = np.array([m['m10'] / m['m00'], m['m01'] / m['m00']])
        d, n, _ = vis4._prof_blob(depth, c, uv)
        if d is None:
            continue
        sup = vis4.point3d(uv, d)
        z = vis4.z_from_point(sup) + (vis4.z_offset or 0.0)
        xy = vis4.xy_from_pixel(vis4._pixel(sup - vis4.z_from_point(sup) * vis4.plane['normal']))
        if xy is None:
            continue
        dx, dy = xy[0] - ax, xy[1] - ay
        if math.hypot(dx, dy) > ROJOS_RADIO_CM:
            continue
        out.append({'x_cm': round(float(xy[0]), 2), 'y_cm': round(float(xy[1]), 2), 'z_cm': round(float(z), 2),
                    'frente_cm': round(float(dx * math.cos(yaw) + dy * math.sin(yaw)), 2),
                    'izq_cm': round(float(-dx * math.sin(yaw) + dy * math.cos(yaw)), 2),
                    'area_px': float(cv2.contourArea(c)), 'n_prof': int(n)})
    return out

def paso_v4(color, depth_cruda):
    """Calibra vision_v4 (como alcanzar_v2) y después mide la punta. -> dict 'punta' o None."""
    vis4 = _v4()
    if not v5['listo']:
        if v5['t0'] is None:
            v5['t0'] = time.time()
        v5['texto'] = vis4.calibrar_cuadro(color, depth_cruda)
        if vis4.lista(exigir_offset=V4_OFFSET_ID5):
            vis4.congelar()
            if vis4.z_offset is None:
                vis4.z_offset = 0.0
            v5['listo'] = True
            if V4_SIN_MASCARA_ID5:   # [v5-final] igual que alcanzar_brazo2 --sin-mascara-id5 (26/11)
                excl = np.full((vis4.alto, vis4.ancho), 255, np.uint8)
                for i, c in vis4.last_ref.items():
                    if i not in (4, 5):
                        cv2.fillConvexPoly(excl, np.rint(c).astype(np.int32), 0)
                vis4.excl_base = excl
                print('[v5-final] mascara del ArUco 5 QUITADA para la punta y los rojos')
            print(f'[v5] vision_v4 calibrada en {time.time() - v5["t0"]:.1f} s: {v5["texto"]}')
        return None
    limitar_busqueda_punta(vis4)
    r, contorno = vis4.procesar(color, depth_cruda)
    v5['contorno'] = contorno
    try:                                                   # [v5-final]
        v5['rojos'] = rojos_v4(vis4, color, depth_cruda)
    except Exception as exc:                               # [v5-final] nunca 'sin rojo' por un error
        v5['rojos'] = None
        v5['rojos_error'] = repr(exc)
    if not r.get('detectado') or 'frente_rel_cm' not in r:
        return None
    claves = ('frente_rel_cm', 'izq_rel_cm', 'z_cm', 'x_cm', 'y_cm', 'n_prof', 'mad_prof_mm', 'edad_aruco_ms',
              'u_px', 'v_px', 'area_px')
    return {k: (None if r.get(k) is None else round(float(r[k]), 3)) for k in claves}


def ciclo(color, depth_cruda, depth_filtrada, t_cuadro):
    """Un cuadro: punta (vision_v4, profundidad cruda) + todo lo de la v43 (profundidad filtrada, como antes)."""
    v5['seq'] += 1
    v5['fps'].append(t_cuadro)
    punta = paso_v4(color, depth_cruda)
    v5['punta'] = punta
    f = v5['fps']
    fps = (len(f) - 1) / (f[-1] - f[0]) if len(f) > 1 and f[-1] > f[0] else 0.0
    V5_EXTRA.clear()
    V5_EXTRA.update({'seq': v5['seq'], 't': round(t_cuadro, 3), 'punta': punta,
                     'rojos': v5.get('rojos') if v5['listo'] else None,   # [v5-final]
                     'vision': {'version': VERSION_V5, 'fps': round(fps, 1),
                                'v4': 'OK' if v5['listo'] else 'CALIBRANDO'}})
    return process(color, depth_filtrada)


def bucle_camara():
    ult_jpeg = 0.0
    while True:
        try:
            fs = pipe.wait_for_frames(5000)
            t_cuadro = time.time()
            frames = align.process(fs)
            cf, df = frames.get_color_frame(), frames.get_depth_frame()
            if not cf or not df:
                continue
            depth_cruda = np.asanyarray(df.get_data()).copy()
            filtered_depth = temporal.process(spatial.process(df)).as_depth_frame()
            color = np.asanyarray(cf.get_data()).copy()
            depth = np.asanyarray(filtered_depth.get_data())
            frame = ciclo(color, depth_cruda, depth, t_cuadro)
            if JPEG_HZ > 0 and time.time() - ult_jpeg >= 1.0 / JPEG_HZ:
                ult_jpeg = time.time()
                ok, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 82])
                if ok:
                    v5['jpeg'] = jpg.tobytes()
        except Exception:
            traceback.print_exc()
            time.sleep(0.05)


def stream():
    while True:
        jpg = v5['jpeg']
        if jpg is not None:
            yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpg + b'\r\n'
        time.sleep(1.0 / JPEG_HZ if JPEG_HZ > 0 else 0.2)

@app.route('/')
def home():
    return '<html><body style="margin:0;background:#222"><img src="/video" style="max-width:100%"></body></html>'

@app.route('/video')
def video():
    return Response(stream(),mimetype='multipart/x-mixed-replace; boundary=frame')

if __name__=='__main__':
    try:
        print(f'{VERSION_V5} | UDP -> {UDP_IP}:{UDP_PORT} | {WIDTH}x{HEIGHT}@{FPS} | PUNTA_RADIO_M={PUNTA_RADIO_M} | '
              f'OBS_CADA={OBS_CADA} | vision_v4: {getattr(V4, "VERSION_VISION", "?")}')
        print('Procesa y manda UDP aunque no abras el navegador. Vista: http://localhost:5000')
        threading.Thread(target=bucle_camara, daemon=True).start()
        app.run(host='0.0.0.0',port=5000,threaded=True,use_reloader=False)
    finally:
        pipe.stop()
