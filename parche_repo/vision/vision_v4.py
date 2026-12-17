#!/usr/bin/env python3
"""
vision_v4.py  (2026-11-23)  Visión rápida para captura_v4.py (brazo continuo inicial).

Misma matemática que data_rl_ok_v2.py (homografía de los ArUcos 0-3, plano del piso, paralaje del
ArUco 4 a 29.3 cm, centro de la semiesfera amarilla 2.5 cm detrás de la superficie), pero pensada
para 60 fps. Diferencias con lo que usaba captura_dinamica_v3.py:

  1. La cámara se abre aquí (848x480 a 60 fps por defecto), NO al importar el módulo.
  2. auto_exposure_priority = 0 en la cámara RGB: con poca luz la RealSense baja sola a 15 fps
     para alargar la exposición si esta opción está en 1. Los datasets del 2026-11-20 tienen
     intervalo mediano de 67 ms (= 15 fps), compatible con eso. Ver --prioridad-ae.
  3. Un hilo solo espera cuadros (y anota la hora de llegada) y otro los procesa. Si el proceso se
     atrasa, se descartan cuadros VIEJOS y se cuentan (no se pierden en silencio).
  4. La punta se busca en una ventana (ROI) alrededor de la última detección; si no está ahí, en
     todo el cuadro. El ArUco 4 se detecta cada --cada-aruco cuadros (la araña está quieta).
  5. El JPEG de la vista en vivo se hace a --jpeg-hz, no en cada cuadro.
  6. z SIN recorte a 0 (antes max(0, z) escondía las fallas) y SIN filtros temporales.
     La corrección de offset del ID5 se mide UNA vez en la calibración y se congela (antes cambiaba
     durante la captura). Se guarda en meta.json.
  7. Se guardan métricas de calidad por cuadro: píxel, área del blob, número de píxeles de
     profundidad válidos y su MAD, si se buscó en la ROI o en todo el cuadro, edad de la pose del
     ArUco 4, timestamps de hardware y exposición real (si la cámara los da).
  8. Sin filtro espacial por defecto (--filtro-espacial lo activa): la profundidad del blob ya usa
     mediana + MAD. Esto cambia un poco el ruido respecto a la v3.
"""
import math
import threading
import time
from collections import deque

import cv2
import numpy as np
import pyrealsense2 as rs

VERSION_VISION = 'vision_v4 2026-12-15 area actual'

# ---------------- geometría del área (idéntica a data_rl_ok_v2.py)
LADO_CM = 15.0
# 2026-12-15: area ACTUAL medida con cinta ENTRE CENTROS de los ArUco 0-3 (validada: punta en reposo 43 cm con cinta = 43.0 cm de vision).
# Valores del area anterior (1.70 x 2.67 m, hasta el 01/12): 267.2, 169.7, 268.2, 165.3, 319.5. Ver docs/protocolo_2026_12/.
D01, D12, D23, D03, D02 = 178.5, 102.0, 179.1, 101.5, 205.0
Y2 = (D02**2 + D01**2 - D12**2) / (2 * D01)
X2 = math.sqrt(max(0, D02**2 - Y2**2))
_A = (D03**2 - D23**2 + D02**2) / (2 * D02)
_B = math.sqrt(max(0, D03**2 - _A**2))
UX, UY = X2 / D02, Y2 / D02
X3, Y3 = max([(_A*UX-_B*UY, _A*UY+_B*UX), (_A*UX+_B*UY, _A*UY-_B*UX)], key=lambda p: p[0])
REF_CM = np.array([[0, 0], [0, D01], [X2, Y2], [X3, Y3]], np.float32)

N_XY, N_PLANE = 25, 40
ID5_HEIGHT_CM = 22.5  # cajon elevado 26/11 (antes 16.0)
ALTURA_ARANA_CM = 29.3
HEMISPHERE_RADIUS_CM = 2.5
MIN_VALID = 7
Z_REF_SAMPLES = 35
Z_REF_MAX_STD_CM = 0.45
Z_REF_MAX_CORRECTION_CM = 3.0
HSV_AMARILLO = [((20, 90, 75), (35, 255, 255))]

COLS_CAM = ['t_pc', 't_proc', 'cuadro', 'cuadro_depth', 't_cam_ms', 'dominio_cam', 't_sensor_us', 'exposicion_us',
            'detectado', 'u_px', 'v_px', 'area_px', 'en_roi', 'n_prof', 'mad_prof_mm',
            'x_cm', 'y_cm', 'z_cm', 'x_proy_cm', 'y_proy_cm', 'z_bruta_cm',
            'arana_x_cm', 'arana_y_cm', 'arana_yaw_deg', 'edad_aruco_ms',
            'frente_rel_cm', 'izq_rel_cm', 'z_rel_cm']


def _detector_aruco():
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        det = cv2.aruco.ArucoDetector(dic, p)
        return lambda g: det.detectMarkers(g)
    p = cv2.aruco.DetectorParameters_create()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return lambda g: cv2.aruco.detectMarkers(g, dic, parameters=p)


def marker_center(c):
    return np.asarray(c, np.float32).reshape(4, 2).mean(axis=0)


def fit_plane(points):
    """RANSAC + SVD, igual que data_rl_ok_v2.py."""
    if len(points) < 100:
        return None, None
    rng = np.random.default_rng(2026)
    best, best_count, threshold = None, 0, 1.2
    for _ in range(180):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]
        n = np.cross(b - a, c - a)
        length = np.linalg.norm(n)
        if length < 1e-8:
            continue
        n /= length
        inl = np.abs((points - a) @ n) < threshold
        if int(inl.sum()) > best_count:
            best_count, best = int(inl.sum()), inl
    if best is None or best_count < max(100, int(0.45 * len(points))):
        return None, None
    pts = points[best]
    origin = pts.mean(axis=0)
    _, _, vh = np.linalg.svd(pts - origin, full_matrices=False)
    normal = vh[-1]
    if np.dot(normal, -origin) < 0:
        normal = -normal
    rms = float(np.sqrt(np.mean(((pts - origin) @ normal) ** 2)))
    return {'origin': origin, 'normal': normal}, rms


# ======================================================================= cámara
class Camara:
    """RealSense a la resolución y fps pedidos. Solo abre el flujo; el proceso va en Vision."""

    def __init__(self, ancho=848, alto=480, fps=60, prioridad_ae=False, exposicion=None, ganancia=None):
        self.ancho, self.alto, self.fps = ancho, alto, fps
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, ancho, alto, rs.format.bgr8, fps)
        cfg.enable_stream(rs.stream.depth, ancho, alto, rs.format.z16, fps)
        try:
            self.profile = self.pipe.start(cfg)
        except RuntimeError as exc:
            raise RuntimeError(f'La RealSense no acepto {ancho}x{alto} a {fps} fps ({exc}). '
                               'Corre probar_camara_v4.py --listar para ver los modos.') from exc
        dev = self.profile.get_device()
        self.info = {}
        for k, campo in (('nombre', rs.camera_info.name), ('serie', rs.camera_info.serial_number),
                         ('firmware', rs.camera_info.firmware_version), ('usb', rs.camera_info.usb_type_descriptor)):
            try:
                self.info[k] = dev.get_info(campo)
            except RuntimeError:
                self.info[k] = None
        self.opciones = {}
        for s in dev.query_sensors():
            nombre = s.get_info(rs.camera_info.name)
            if s.supports(rs.option.global_time_enabled):
                s.set_option(rs.option.global_time_enabled, 1)
            if 'RGB' in nombre:
                if s.supports(rs.option.auto_exposure_priority):
                    s.set_option(rs.option.auto_exposure_priority, 1 if prioridad_ae else 0)
                    self.opciones['auto_exposure_priority'] = s.get_option(rs.option.auto_exposure_priority)
                else:
                    self.opciones['auto_exposure_priority'] = 'no soportada'
                if exposicion is not None:
                    s.set_option(rs.option.enable_auto_exposure, 0)
                    s.set_option(rs.option.exposure, float(exposicion))
                if ganancia is not None:
                    s.set_option(rs.option.gain, float(ganancia))
                for op, nom in ((rs.option.enable_auto_exposure, 'auto_exposicion'), (rs.option.exposure, 'exposicion'),
                                (rs.option.gain, 'ganancia')):
                    if s.supports(op):
                        self.opciones[nom] = s.get_option(op)
        self.scale = dev.first_depth_sensor().get_depth_scale()
        self.intr = self.profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.align = rs.align(rs.stream.color)
        self.spatial = rs.spatial_filter()
        self.spatial.set_option(rs.option.filter_magnitude, 2)
        self.spatial.set_option(rs.option.filter_smooth_alpha, 0.5)
        self.spatial.set_option(rs.option.filter_smooth_delta, 20)
        self.spatial.set_option(rs.option.holes_fill, 0)
        usb = str(self.info.get('usb') or '')
        self.aviso_usb = usb.startswith('2')

    def detener(self):
        try:
            self.pipe.stop()
        except RuntimeError:
            pass


def _meta(frame, campo):
    try:
        if frame.supports_frame_metadata(campo):
            return frame.get_frame_metadata(campo)
    except RuntimeError:
        pass
    return ''


# ======================================================================= visión
class Vision:
    """Calibración y proceso por cuadro. No depende de la cámara (sirve con imágenes sintéticas)."""

    def __init__(self, intr, scale, ancho, alto, cada_aruco=6, roi_px=None, usar_offset_id5=True):
        self.intr, self.scale, self.ancho, self.alto = intr, scale, ancho, alto
        self.detect = _detector_aruco()
        f = (ancho * alto) / (1280 * 720)              # los umbrales de la v2 eran para 1280x720
        self.area_min = max(20, int(round(70 * f)))
        self.k_morf = np.ones((5, 5) if ancho >= 1100 else (3, 3), np.uint8)
        self.k_excl = np.ones((13, 13) if ancho >= 1100 else (9, 9), np.uint8)
        self.roi_px = roi_px if roi_px is not None else int(round(110 * ancho / 848))
        self.cada_aruco = max(1, int(cada_aruco))
        self.usar_offset_id5 = usar_offset_id5
        self.H = None
        self.plane = None
        self.plane_rms = None
        self.z_offset = None
        self.last_ref = {}
        self._xy, self._pl, self._id5 = [], [], []
        self.excl_base = None          # máscara de exclusión de ArUcos fijos (0-3 y 5)
        self.aruco4 = None             # esquinas
        self.pose4 = None              # {'x','y','yaw'} en m / grados
        self.t_pose4 = 0.0
        self.n = 0
        self.ult_uv = None
        self.ult_area = None

    # ----------------------------------------------------- utilidades geométricas (de la v2)
    def xy_from_pixel(self, uv):
        if self.H is None:
            return None
        return cv2.perspectiveTransform(np.asarray(uv, np.float32).reshape(1, 1, 2), self.H)[0, 0]

    def point3d(self, uv, depth_cm):
        return np.array(rs.rs2_deproject_pixel_to_point(self.intr, [float(uv[0]), float(uv[1])], float(depth_cm) / 100),
                        float) * 100

    def depth_patch(self, depth, uv, radius=3):
        x, y = np.rint(uv).astype(int)
        h, w = depth.shape
        patch = depth[max(0, y-radius):min(h, y+radius+1), max(0, x-radius):min(w, x+radius+1)]
        valid = patch[patch > 0]
        if valid.size < MIN_VALID:
            return None
        return float(np.median(valid)) * self.scale * 100

    def marker_depth_points(self, depth, corners, grid=(0.30, 0.50, 0.70)):
        pts = []
        for i in (0, 1, 2, 3):
            if i not in corners:
                continue
            c = corners[i]
            for s in grid:
                for t in grid:
                    uv = (1-s)*(1-t)*c[0] + s*(1-t)*c[1] + s*t*c[2] + (1-s)*t*c[3]
                    d = self.depth_patch(depth, uv, 2)
                    if d is not None:
                        pts.append(self.point3d(uv, d))
        return np.asarray(pts, float).reshape(-1, 3)

    def z_from_point(self, p):
        return float(np.dot(p - self.plane['origin'], self.plane['normal']))

    def _rayo(self, uv):
        r = np.asarray(rs.rs2_deproject_pixel_to_point(self.intr, [float(uv[0]), float(uv[1])], 1.0), float)
        return r / np.linalg.norm(r)

    def _pixel(self, p_cm):
        return np.asarray(rs.rs2_project_point_to_pixel(self.intr, [float(v) / 100.0 for v in p_cm]), np.float32)

    def xy_elevado_cm(self, uv, h_cm):
        r = self._rayo(uv)
        n, o = self.plane['normal'], self.plane['origin']
        den = float(np.dot(r, n))
        if abs(den) < 1e-9:
            return None
        t = (h_cm + float(np.dot(o, n))) / den
        if t <= 0:
            return None
        return self.xy_from_pixel(self._pixel(t * r - h_cm * n))

    def robust_marker_height(self, depth, corners, radius=2):
        pts = []
        c = np.asarray(corners, np.float32).reshape(4, 2)
        for a in (0.30, 0.50, 0.70):
            for b in (0.30, 0.50, 0.70):
                uv = (1-a)*(1-b)*c[0] + a*(1-b)*c[1] + a*b*c[2] + (1-a)*b*c[3]
                d = self.depth_patch(depth, uv, radius)
                if d is not None:
                    pts.append((uv, d))
        if len(pts) < 5:
            return None
        hs = np.array([self.z_from_point(self.point3d(uv, d)) for uv, d in pts])
        med = np.median(hs)
        mad = np.median(np.abs(hs - med))
        ok = np.abs(hs - med) <= max(0.8, 3 * 1.4826 * mad)
        return float(np.median(hs[ok])) if ok.sum() >= 5 else None

    def pose_aruco(self, corners, h_cm):
        q = [self.xy_elevado_cm(p, h_cm) for p in corners]
        if any(p is None for p in q):
            return None
        q = np.asarray(q, float) / 100.0
        centro = q.mean(axis=0)
        eje = q[1] - q[0]
        if np.linalg.norm(eje) < 1e-5:
            return None
        yaw = (math.degrees(math.atan2(eje[1], eje[0])) + 180) % 360 - 180
        return {'x': float(centro[0]), 'y': float(centro[1]), 'yaw': float(yaw)}

    # ----------------------------------------------------- calibración (cuadro completo)
    def _visibles(self, gray, offset=(0, 0)):
        corners, ids, _ = self.detect(gray)
        vis = {}
        if ids is not None:
            for c, i in zip(corners, ids.ravel()):
                if int(i) in range(6):
                    vis[int(i)] = np.asarray(c, np.float32).reshape(4, 2) + np.asarray(offset, np.float32)
        return vis

    def calibrar_cuadro(self, color, depth):
        """Un cuadro de calibración. -> texto de estado. Lista cuando self.lista() es True."""
        gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
        vis = self._visibles(gray)
        for i in vis:
            self.last_ref[i] = vis[i].copy()
        todos = all(i in vis for i in range(4))
        if self.H is None and todos:
            self._xy.append(np.array([marker_center(vis[i]) for i in range(4)]))
            if len(self._xy) >= N_XY:
                cand = cv2.getPerspectiveTransform(np.median(np.stack(self._xy), axis=0).astype(np.float32), REF_CM)
                if np.isfinite(cand).all():
                    self.H = cand
                self._xy.clear()
        if self.plane is None and todos:
            pts = self.marker_depth_points(depth, vis)
            if len(pts) >= 24:
                self._pl.append(pts)
            if len(self._pl) >= N_PLANE:
                cand, rms = fit_plane(np.vstack(self._pl))
                if cand is not None:
                    self.plane, self.plane_rms = cand, rms
                self._pl.clear()
        if self.plane is not None and self.z_offset is None and self.usar_offset_id5 and 5 in vis:
            raw = self.robust_marker_height(depth, vis[5])
            if raw is not None:
                self._id5.append(raw)
            if len(self._id5) >= Z_REF_SAMPLES:
                a = np.asarray(self._id5[-Z_REF_SAMPLES:])
                cand = ID5_HEIGHT_CM - float(np.median(a))
                if np.std(a) <= Z_REF_MAX_STD_CM and abs(cand) <= Z_REF_MAX_CORRECTION_CM:
                    self.z_offset = cand
        if 4 in vis and self.H is not None and self.plane is not None:
            self.aruco4 = vis[4]
            self.pose4 = self.pose_aruco(vis[4], ALTURA_ARANA_CM)
            self.t_pose4 = time.time()
        return (f'XY {"OK" if self.H is not None else f"{len(self._xy)}/{N_XY}"} | '
                f'plano {"OK rms %.2f" % self.plane_rms if self.plane is not None else f"{len(self._pl)}/{N_PLANE}"} | '
                f'offset ID5 {"%+.2f" % self.z_offset if self.z_offset is not None else ("no se usa" if not self.usar_offset_id5 else f"{len(self._id5)}/{Z_REF_SAMPLES}")} | '
                f'ArUcos {sorted(vis)}')

    def lista(self, exigir_offset=False):
        ok = self.H is not None and self.plane is not None and self.pose4 is not None
        return ok and (self.z_offset is not None or not exigir_offset)

    def congelar(self):
        """Fin de la calibración: máscara de exclusión de los ArUcos fijos (0-3 y 5)."""
        excl = np.full((self.alto, self.ancho), 255, np.uint8)
        for i, c in self.last_ref.items():
            if i != 4:
                cv2.fillConvexPoly(excl, np.rint(c).astype(np.int32), 0)
        self.excl_base = excl
        if self.z_offset is None:
            self.z_offset = 0.0 if not self.usar_offset_id5 else None

    # ----------------------------------------------------- proceso por cuadro
    def _actualizar_aruco4(self, gray):
        pad = int(round(60 * self.ancho / 848))
        vis = {}
        if self.aruco4 is not None:
            x0, y0 = np.maximum(self.aruco4.min(0).astype(int) - pad, 0)
            x1, y1 = np.minimum(self.aruco4.max(0).astype(int) + pad, [self.ancho, self.alto])
            vis = self._visibles(gray[y0:y1, x0:x1], (x0, y0))
        if 4 not in vis:
            vis = self._visibles(gray)
        if 4 in vis:
            pose = self.pose_aruco(vis[4], ALTURA_ARANA_CM)
            if pose is not None:
                self.aruco4, self.pose4, self.t_pose4 = vis[4], pose, time.time()

    def _blob(self, bgr, excl, ox, oy):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in HSV_AMARILLO:
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = cv2.bitwise_and(mask, excl)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.k_morf)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.k_morf)
        cont, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cont = [c for c in cont if cv2.contourArea(c) >= self.area_min]
        if not cont:
            return None
        c = max(cont, key=cv2.contourArea)
        m = cv2.moments(c)
        if not m['m00']:
            return None
        c = c + np.array([[[ox, oy]]], dtype=c.dtype)
        return np.array([m['m10'] / m['m00'] + ox, m['m01'] / m['m00'] + oy]), c, float(cv2.contourArea(c))

    def _prof_blob(self, depth, contour, uv):
        """center_blob_depth de la v2, devolviendo también n y MAD."""
        x, y, w, h = cv2.boundingRect(contour)
        mask = np.zeros((h, w), np.uint8)
        cv2.drawContours(mask, [contour - np.array([[[x, y]]], dtype=contour.dtype)], -1, 255, -1)
        yy, xx = np.ogrid[y:y+h, x:x+w]
        radius = max(3, min(w, h) * 0.22)
        central = (xx - uv[0])**2 + (yy - uv[1])**2 <= radius**2
        vals = depth[y:y+h, x:x+w][(mask > 0) & central]
        vals = vals[vals > 0]
        if vals.size < MIN_VALID:
            return None, int(vals.size), None
        med = float(np.median(vals))
        mad = float(np.median(np.abs(vals.astype(float) - med)))
        vals = vals[np.abs(vals.astype(float) - med) <= max(3.0, 3.5 * 1.4826 * mad)]
        if vals.size < MIN_VALID:
            return None, int(vals.size), mad * self.scale * 1000
        return float(np.median(vals)) * self.scale * 100, int(vals.size), mad * self.scale * 1000

    def procesar(self, color, depth):
        """-> dict con las columnas de medición (sin t_pc ni cuadro). Requiere congelar()."""
        self.n += 1
        r = {'detectado': 0}
        if self.n % self.cada_aruco == 0 or self.pose4 is None:
            self._actualizar_aruco4(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY))
        excl = self.excl_base.copy()
        if self.aruco4 is not None:
            cv2.fillConvexPoly(excl, np.rint(self.aruco4).astype(np.int32), 0)
        res, en_roi = None, 0
        if self.ult_uv is not None:
            u, v = np.rint(self.ult_uv).astype(int)
            x0, y0 = max(0, u - self.roi_px), max(0, v - self.roi_px)
            x1, y1 = min(self.ancho, u + self.roi_px), min(self.alto, v + self.roi_px)
            e = cv2.erode(excl[y0:y1, x0:x1], self.k_excl)
            res = self._blob(color[y0:y1, x0:x1], e, x0, y0)
            # si en la ROI solo hay un pedazo (la punta salió de la ventana), buscar en todo el cuadro
            if res is not None and self.ult_area and res[2] < 0.5 * self.ult_area:
                res = None
            en_roi = int(res is not None)
        if res is None:
            res = self._blob(color, cv2.erode(excl, self.k_excl), 0, 0)
        if self.pose4 is not None:
            r.update({'arana_x_cm': self.pose4['x'] * 100, 'arana_y_cm': self.pose4['y'] * 100,
                      'arana_yaw_deg': self.pose4['yaw'], 'edad_aruco_ms': (time.time() - self.t_pose4) * 1000})
        if res is None:
            self.ult_uv, self.ult_area = None, None
            return r, None
        uv, contour, area = res
        self.ult_uv, self.ult_area = uv, area
        r.update({'u_px': float(uv[0]), 'v_px': float(uv[1]), 'area_px': area, 'en_roi': en_roi})
        d, n, mad = self._prof_blob(depth, contour, uv)
        r['n_prof'] = n
        if mad is not None:
            r['mad_prof_mm'] = mad
        if d is None:
            return r, contour
        surface = self.point3d(uv, d)
        center = surface + HEMISPHERE_RADIUS_CM * surface / max(np.linalg.norm(surface), 1e-9)
        raw = self.z_from_point(center)
        z = raw + (self.z_offset or 0.0)
        xy = self.xy_from_pixel(uv)
        xy_c = self.xy_from_pixel(self._pixel(center - raw * self.plane['normal']))
        if xy is None or xy_c is None or not np.isfinite([xy_c[0], xy_c[1], z]).all():
            return r, contour
        r.update({'detectado': 1, 'x_cm': float(xy_c[0]), 'y_cm': float(xy_c[1]), 'z_cm': z,
                  'x_proy_cm': float(xy[0]), 'y_proy_cm': float(xy[1]), 'z_bruta_cm': raw,
                  'z_rel_cm': z - ALTURA_ARANA_CM})
        if self.pose4 is not None:
            ax, ay, yaw = self.pose4['x'] * 100, self.pose4['y'] * 100, math.radians(self.pose4['yaw'])
            dx, dy = xy_c[0] - ax, xy_c[1] - ay
            r['frente_rel_cm'] = float(dx * math.cos(yaw) + dy * math.sin(yaw))
            r['izq_rel_cm'] = float(-dx * math.sin(yaw) + dy * math.cos(yaw))
        return r, contour

    def dibujar(self, color, contour, r, texto=''):
        img = color.copy()
        if self.aruco4 is not None:
            cv2.polylines(img, [np.rint(self.aruco4).astype(np.int32)], True, (255, 128, 0), 2)
        if contour is not None:
            cv2.drawContours(img, [contour], -1, (0, 165, 255), 2)
        if self.ult_uv is not None:
            u, v = np.rint(self.ult_uv).astype(int)
            cv2.rectangle(img, (u - self.roi_px, v - self.roi_px), (u + self.roi_px, v + self.roi_px), (90, 90, 90), 1)
        if r.get('detectado'):
            t = 'punta frente %.1f izq %.1f z %.1f cm' % (r.get('frente_rel_cm', float('nan')),
                                                         r.get('izq_rel_cm', float('nan')), r['z_cm'])
        else:
            t = 'punta: no detectada'
        for j, linea in enumerate([t] + ([texto] if texto else [])):
            cv2.putText(img, linea, (10, 22 + 22 * j), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, linea, (10, 22 + 22 * j), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        return img


# ======================================================================= hilos
class Flujo:
    """Hilo de espera de cuadros + hilo de proceso. Llama a salida(fila_dict) por cada cuadro procesado.

    Estadísticas en self.est: recibidos, procesados, descartados (cola llena), errores, t_proc_ms (últimos 300).
    """

    def __init__(self, camara, vision, salida, filtro_espacial=False, jpeg_hz=8.0, cola=4):
        self.cam, self.vis, self.salida = camara, vision, salida
        self.filtro_espacial = filtro_espacial
        self.jpeg_dt = 1.0 / jpeg_hz if jpeg_hz > 0 else None
        self.cola = deque()
        self.max_cola = cola
        self.lock = threading.Lock()
        self.hay = threading.Event()
        self.corriendo = threading.Event()
        self.modo = 'calibrar'
        self.texto = ''
        self.jpeg = None
        self.ult_fila = None
        self.ult_t = 0.0
        self.est = {'recibidos': 0, 'procesados': 0, 'descartados': 0, 'errores': 0, 'reinicios': 0,
                    't_proc_ms': deque(maxlen=300), 'ultimo_error': None}

    def iniciar(self):
        self.corriendo.set()
        threading.Thread(target=self._esperar, daemon=True).start()
        threading.Thread(target=self._procesar, daemon=True).start()

    def detener(self):
        self.corriendo.clear()
        self.hay.set()

    def _esperar(self):
        fallos = 0
        while self.corriendo.is_set():
            try:
                fs = self.cam.pipe.wait_for_frames(2000)
                t = time.time()
                fs.keep()
                fallos = 0
            except RuntimeError as exc:
                fallos += 1
                self.est['errores'] += 1
                self.est['ultimo_error'] = repr(exc)
                if fallos >= 3:                       # 6 s sin cuadros: reiniciar el flujo
                    try:
                        self.cam.pipe.stop()
                    except RuntimeError:
                        pass
                    try:
                        time.sleep(1.0)
                        self.cam.profile = self.cam.pipe.start(self._config())
                        self.est['reinicios'] += 1
                        fallos = 0
                    except RuntimeError as exc2:
                        self.est['ultimo_error'] = 'reinicio: ' + repr(exc2)
                        time.sleep(2.0)
                continue
            with self.lock:
                self.est['recibidos'] += 1
                if len(self.cola) >= self.max_cola:
                    self.cola.popleft()
                    self.est['descartados'] += 1
                self.cola.append((t, fs))
            self.hay.set()

    def _config(self):
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, self.cam.ancho, self.cam.alto, rs.format.bgr8, self.cam.fps)
        cfg.enable_stream(rs.stream.depth, self.cam.ancho, self.cam.alto, rs.format.z16, self.cam.fps)
        return cfg

    def _procesar(self):
        ult_jpeg = 0.0
        while self.corriendo.is_set():
            self.hay.wait(0.5)
            with self.lock:
                if not self.cola:
                    self.hay.clear()
                    continue
                t_pc, fs = self.cola.popleft()
            try:
                al = self.cam.align.process(fs)
                cf, df = al.get_color_frame(), al.get_depth_frame()
                if not cf or not df:
                    continue
                if self.filtro_espacial:
                    df = self.cam.spatial.process(df).as_depth_frame()
                color = np.asanyarray(cf.get_data())
                depth = np.asanyarray(df.get_data())
                contour = None
                if self.modo == 'calibrar':
                    self.texto = self.vis.calibrar_cuadro(color, depth)
                    r = None
                else:
                    r, contour = self.vis.procesar(color, depth)
                    fila = dict(r)
                    fila.update({'t_pc': t_pc, 't_proc': time.time(), 'cuadro': cf.get_frame_number(),
                                 'cuadro_depth': df.get_frame_number(), 't_cam_ms': cf.get_timestamp(),
                                 'dominio_cam': str(cf.get_frame_timestamp_domain()).split('.')[-1],
                                 't_sensor_us': _meta(cf, rs.frame_metadata_value.sensor_timestamp),
                                 'exposicion_us': _meta(cf, rs.frame_metadata_value.actual_exposure)})
                    self.salida(fila)
                    self.ult_fila, self.ult_t = fila, time.time()
                self.est['procesados'] += 1
                self.est['t_proc_ms'].append((time.time() - t_pc) * 1000)
                if self.jpeg_dt and time.time() - ult_jpeg >= self.jpeg_dt:
                    ult_jpeg = time.time()
                    img = self.vis.dibujar(color, contour, r or {}, self.texto)
                    ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
                    if ok:
                        self.jpeg = jpg.tobytes()
            except Exception as exc:                  # noqa: BLE001 (se cuenta y se sigue)
                self.est['errores'] += 1
                self.est['ultimo_error'] = repr(exc)

    def resumen(self):
        t = list(self.est['t_proc_ms'])
        return {k: v for k, v in self.est.items() if k != 't_proc_ms'} | (
            {'retraso_proc_ms_mediana': round(float(np.median(t)), 1),
             'retraso_proc_ms_p99': round(float(np.quantile(t, .99)), 1)} if t else {})


def servidor_web(flujo, puerto=5000):
    """Vista en vivo en http://localhost:<puerto> (JPEG a jpeg_hz)."""
    from flask import Flask, Response
    app = Flask(__name__)

    def gen():
        while flujo.corriendo.is_set():
            j = flujo.jpeg
            if j is not None:
                yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + j + b'\r\n'
            time.sleep(flujo.jpeg_dt or 0.2)

    @app.route('/')
    def home():
        return '<html><body style="margin:0;background:#222"><img src="/video" style="max-width:100%"></body></html>'

    @app.route('/video')
    def video():
        return Response(gen(), mimetype='multipart/x-mixed-replace; boundary=frame')

    threading.Thread(target=lambda: app.run(host='0.0.0.0', port=puerto, threaded=True, use_reloader=False),
                     daemon=True).start()
