"""corregir_marco_area.py  (2026-12-15/17)

Corrige las coordenadas horizontales de capturas hechas con las constantes VIEJAS del area ArUco
(D01..D02 = 267.2, 169.7, 268.2, 165.3, 319.5) en el area ACTUAL, medida con cinta el 2026-12-15:
D01, D12, D23, D03, D02 = 178.5, 102.0, 179.1, 101.5, 205.0 cm.

Por que es exacto: vision_v4 calcula la homografia pixel->cm con getPerspectiveTransform de los 4 centros
de ArUco (exacta, 4 puntos). Con las constantes viejas y las nuevas, los pixeles de los centros son los
mismos, asi que  xy_nuevo = G(xy_viejo)  con G = homografia REF_viejo -> REF_nuevo. Se corrigen:
x_cm, y_cm, x_proy_cm, y_proy_cm, arana_x_cm, arana_y_cm, arana_yaw_deg (con el jacobiano local de G,
aproximacion), frente_rel_cm, izq_rel_cm. NO cambian: z_cm, z_bruta_cm, z_rel_cm, u_px, v_px, tiempos.

Uso:
  python corregir_marco_area.py CARPETA_SESION [CARPETA_SESION ...]
    -> escribe CARPETA/camara_corregida.csv (camara.csv original NO se toca)
  python corregir_marco_area.py --verificar
    -> imprime las referencias y la prueba con la medida de cinta (reposo 0,0,0 del 15/12: 64.7 -> 43.0 cm)

Solo aplica a capturas en el area actual con vision_v4 anterior al 2026-12-15 17:40 (constantes viejas):
brazo 39.5 cm 07/12 y 15/12 (F1, F2.1, F2.2 de las 17:16), brazo 30 cm 08/12.
Las capturas del 23/11 y 25/11 se hicieron en el area vieja (1.70 x 2.67 m) y NO deben corregirse.
"""
import csv, math, os, sys
import numpy as np

VIEJO = (267.2, 169.7, 268.2, 165.3, 319.5)
NUEVO = (178.5, 102.0, 179.1, 101.5, 205.0)


def ref(D01, D12, D23, D03, D02):
    """Idéntico a vision_v4.REF_CM (centros de ArUco 0..3 en cm)."""
    Y2 = (D02**2 + D01**2 - D12**2) / (2 * D01); X2 = math.sqrt(max(0, D02**2 - Y2**2))
    A = (D03**2 - D23**2 + D02**2) / (2 * D02); B = math.sqrt(max(0, D03**2 - A**2))
    UX, UY = X2 / D02, Y2 / D02
    X3, Y3 = max([(A*UX-B*UY, A*UY+B*UX), (A*UX+B*UY, A*UY-B*UX)], key=lambda p: p[0])
    return np.array([[0, 0], [0, D01], [X2, Y2], [X3, Y3]], float)


def homografia(src, dst):
    M = []
    for (x, y), (u, v) in zip(src, dst):
        M.append([x, y, 1, 0, 0, 0, -u*x, -u*y]); M.append([0, 0, 0, x, y, 1, -v*x, -v*y])
    h = np.linalg.solve(np.array(M, float), np.asarray(dst, float).ravel())
    return np.append(h, 1.0).reshape(3, 3)


G = homografia(ref(*VIEJO), ref(*NUEVO))


def g(xy):
    xy = np.atleast_2d(np.asarray(xy, float))
    p = np.c_[xy, np.ones(len(xy))] @ G.T
    return p[:, :2] / p[:, 2:3]


def corregir_pose(tx, ty, ax, ay, yaw_deg):
    """tip (cm), pose ArUco4 (cm, grados) viejos -> tip, pose y frente/izq corregidos (arrays)."""
    t = g(np.c_[tx, ty]); a = g(np.c_[ax, ay])
    w = np.radians(yaw_deg)
    b = g(np.c_[ax + np.cos(w), ay + np.sin(w)])
    yaw = np.arctan2(b[:, 1] - a[:, 1], b[:, 0] - a[:, 0])
    dx, dy = (t - a).T
    fr = dx * np.cos(yaw) + dy * np.sin(yaw); iz = -dx * np.sin(yaw) + dy * np.cos(yaw)
    return t, a, np.degrees(yaw), fr, iz


def _num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return np.nan


def fmt(v):
    return '' if not np.isfinite(v) else f'{v:.4f}'


def corregir_sesion(carpeta):
    src = os.path.join(carpeta, 'camara.csv'); dst = os.path.join(carpeta, 'camara_corregida.csv')
    with open(src, newline='', encoding='utf-8') as fh:
        rd = csv.DictReader(fh); campos = rd.fieldnames; filas = list(rd)
    col = lambda k: np.array([_num(f.get(k)) for f in filas])
    xy = g(np.c_[col('x_cm'), col('y_cm')]); xyp = g(np.c_[col('x_proy_cm'), col('y_proy_cm')])
    ax, ay, yw = col('arana_x_cm'), col('arana_y_cm'), col('arana_yaw_deg')
    a = g(np.c_[ax, ay]); w = np.radians(yw); b = g(np.c_[ax + np.cos(w), ay + np.sin(w)])
    yaw = np.arctan2(b[:, 1] - a[:, 1], b[:, 0] - a[:, 0])
    dx, dy = (xy - a).T
    fr = dx * np.cos(yaw) + dy * np.sin(yaw); iz = -dx * np.sin(yaw) + dy * np.cos(yaw)
    orig_fr = col('frente_rel_cm')
    fr[~np.isfinite(orig_fr)] = np.nan; iz[~np.isfinite(orig_fr)] = np.nan   # sin pose original -> vacio
    nuevos = {'x_cm': xy[:, 0], 'y_cm': xy[:, 1], 'x_proy_cm': xyp[:, 0], 'y_proy_cm': xyp[:, 1],
              'arana_x_cm': a[:, 0], 'arana_y_cm': a[:, 1], 'arana_yaw_deg': np.degrees(yaw),
              'frente_rel_cm': fr, 'izq_rel_cm': iz}
    with open(dst, 'w', newline='', encoding='utf-8') as fh:
        wr = csv.DictWriter(fh, fieldnames=campos); wr.writeheader()
        for i, f in enumerate(filas):
            f = dict(f)
            for k, v in nuevos.items():
                if k in f and f[k] not in ('', None):
                    f[k] = fmt(v[i])
            wr.writerow(f)
    return dst, len(filas)


if __name__ == '__main__':
    if len(sys.argv) < 2 or sys.argv[1] == '--verificar':
        print('REF viejo\n', ref(*VIEJO).round(2)); print('REF nuevo\n', ref(*NUEVO).round(2))
        # reposo (0,0,0) del 15/12, mediana de un cuadro tipico: frente viejo 64.7 -> cinta 43 cm
        print('G =\n', G.round(6))
        sys.exit(0)
    for c in sys.argv[1:]:
        d, n = corregir_sesion(c)
        print(f'{d}: {n} filas')
