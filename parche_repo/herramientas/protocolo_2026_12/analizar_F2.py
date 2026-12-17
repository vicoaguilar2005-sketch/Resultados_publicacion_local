#!/usr/bin/env python3
"""analizar_F2.py v2 (2026-12-17) Histeresis y jacobiano de la Fase 2.1 a partir de una captura de captura_v5 con guion_F2_395.csv.
Uso: python analizar_F2.py CARPETA_CAPTURA [--camara camara_corregida.csv] [--modelo estaticos.csv ...] [--salida archivo.txt]
  --camara   archivo de vision dentro de la carpeta (default camara.csv). Para capturas del area actual hechas antes del
             2026-12-15 17:40 usar camara_corregida.csv (ver corregir_marco_area.py).
  --modelo   uno o varios estaticos.csv (columnas pos1..3, x, y, z, ok) para ajustar un polinomio de grado 3 y
             comparar su jacobiano con el medido. Deben estar en el MISMO marco (corregido o area vieja, que es correcta).
Ventana de medicion por comando: [t_llegada + 0.3 s, t_fin] (mediana de la punta en el marco de la arana y de pos1..3).
v1 (2026-12-15): leia siempre camara.csv y un solo estaticos.
"""
import argparse, csv, sys, os, json, itertools, re
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument('carpeta'); ap.add_argument('--camara', default='camara.csv')
ap.add_argument('--modelo', nargs='*', default=[]); ap.add_argument('--salida', default=None)
args = ap.parse_args()
C = args.carpeta
cam = list(csv.DictReader(open(os.path.join(C, args.camara))))
srv = list(csv.DictReader(open(os.path.join(C, 'servos.csv'))))
cmd = [r for r in csv.DictReader(open(os.path.join(C, 'comandos.csv'))) if r['tipo'] == 'M' and r['t_llegada']]
tc = np.array([float(r['t_pc']) for r in cam]); det = np.array([r['detectado'] == '1' for r in cam])
Yc = np.array([[float(r[k]) if r[k] else np.nan for k in ('frente_rel_cm', 'izq_rel_cm', 'z_cm')] for r in cam])
ts = np.array([float(r['t_pc']) for r in srv]); Ps = np.array([[float(r[f'pos{i}']) for i in (1, 2, 3)] for r in srv])
med = {}
for r in cmd:
    t0, t1 = float(r['t_llegada']) + 0.3, float(r['t_fin'])
    m = (tc >= t0) & (tc <= t1) & det
    ms = (ts >= t0) & (ts <= t1)
    if m.sum() < 10 or ms.sum() < 3: continue
    y = Yc[m]
    med[r['etiqueta']] = dict(y=np.nanmedian(y, 0), sd=np.nanstd(y, 0), n=int(m.sum()), pos=np.median(Ps[ms], 0),
                              cmd=np.array([float(r[f'p{i}']) for i in (1, 2, 3)]), llego=r['llego'])
meta = json.load(open(os.path.join(C, 'meta.json'), encoding='utf-8'))
out = []
out.append(f"Captura {os.path.basename(C)} | vision {args.camara} | masa {meta['masa_g']} g | completo {meta.get('completo')} | comandos medidos {len(med)}")
print(out[0])
def P(s): print(s); out.append(s)
P('\n=== HISTERESIS: llegada a a* desde 6 inicios (a* +- delta en un motor), 3 repeticiones')
P('obj | n | dispersion total (dist. a la media) mediana / max cm | std por eje (f,i,z) | pos real a* (mediana) | error pos max (pulsos)')
hist = {}
for o in 'ABC':
    ks = sorted(k for k in med if re.fullmatch(fr'H_{o}_I\d_r\d_obj', k))
    if not ks: continue
    Y = np.array([med[k]['y'] for k in ks]); Pp = np.array([med[k]['pos'] for k in ks]); cm = med[ks[0]]['cmd']
    d = np.linalg.norm(Y - Y.mean(0), axis=1)
    P(f"{o} | {len(ks)} | {np.median(d):.2f} / {d.max():.2f} | {np.round(Y.std(0), 2).tolist()} | {np.round(np.median(Pp, 0)).astype(int).tolist()} | {np.abs(Pp - cm).max(0).astype(int).tolist()}")
    por = {}
    for k in ks:
        i = int(re.search(r'_I(\d)_', k).group(1)); por.setdefault(i, []).append(med[k]['y'])
    medias = {i: np.mean(v, 0) for i, v in por.items()}
    rep = np.mean([np.mean(np.linalg.norm(np.array(v) - np.mean(v, 0), axis=1)) for v in por.values()])
    for mot, (a, b) in enumerate(((1, 2), (3, 4), (5, 6)), 1):
        if a in medias and b in medias:
            dd = medias[a] - medias[b]
            P(f"    motor {mot}: llegar desde +delta vs -delta -> diferencia {np.linalg.norm(dd):.2f} cm (f,i,z {np.round(dd, 2).tolist()})")
    P(f"    repetibilidad dentro de cada inicio (dist. media a su media): {rep:.2f} cm")
    hist[o] = dict(Y=Y, medias=medias)
P('\n=== JACOBIANO LOCAL medido: (p(+D) - p(-D)) / (2 D), cm por 1000 pulsos; 3 repeticiones por motor')
D = 150.0
Jm = {}
for o in 'ABC':
    cols, cv = [], []
    for k in (1, 2, 3):
        dif = []
        for r in (1, 2, 3):
            a, b = f'J_{o}_m{k}+_r{r}', f'J_{o}_m{k}-_r{r}'
            if a in med and b in med:
                dp = med[a]['pos'][k - 1] - med[b]['pos'][k - 1]          # perturbacion REAL en pulsos
                if abs(dp) > 50:
                    dif.append((med[a]['y'] - med[b]['y']) / dp * 1000)
        if not dif: cols.append(np.full(3, np.nan)); cv.append(np.nan); continue
        dif = np.array(dif); cols.append(dif.mean(0)); cv.append(np.linalg.norm(dif.std(0)) / max(1e-9, np.linalg.norm(dif.mean(0))))
    J = np.column_stack(cols); Jm[o] = J
    s = np.linalg.svd(J, compute_uv=False) if np.isfinite(J).all() else [np.nan] * 3
    P(f"{o}: columnas (motor 1 | 2 | 3) = {np.round(J.T, 1).tolist()}")
    P(f"   sigma = {np.round(s, 2).tolist()} | s3/s1 = {s[2] / s[0]:.3f} | variacion entre repeticiones (rel.) por motor = {np.round(cv, 2).tolist()}")
for fmod in args.modelo:
    M = list(csv.DictReader(open(fmod)))
    M = [r for r in M if r['ok'] == '1']
    Pm = np.array([[float(r[f'pos{i}']) for i in (1, 2, 3)] for r in M]); Ym = np.array([[float(r[k]) for k in 'xyz'] for r in M])
    E = [e for g in range(4) for e in itertools.product(range(g + 1), repeat=3) if sum(e) == g]
    X = lambda Q: np.column_stack([np.prod((Q / 1000) ** np.array(e), 1) for e in E])
    A = X(Pm); coef = np.linalg.solve(A.T @ A + 1e-3 * np.eye(len(E)), A.T @ Ym)
    P(f'\n=== Prediccion del modelo (polinomio grado 3 con {len(M)} puntos de {os.path.basename(os.path.dirname(fmod))}) vs medido')
    for o in 'ABC':
        if o not in Jm: continue
        a0 = np.median([med[k]['pos'] for k in med if k.startswith(f'J_{o}_c')], 0)
        Jp = np.zeros((3, 3))
        for i in range(3):
            d = np.zeros(3); d[i] = 10
            Jp[:, i] = ((X((a0 + d)[None]) - X((a0 - d)[None])) @ coef)[0] / 20 * 1000
        sp = np.linalg.svd(Jp, compute_uv=False)
        err = [np.linalg.norm(Jm[o][:, i] - Jp[:, i]) / np.linalg.norm(Jm[o][:, i]) for i in range(3)]
        ang = [np.degrees(np.arccos(np.clip(Jm[o][:, i] @ Jp[:, i] / np.linalg.norm(Jm[o][:, i]) / np.linalg.norm(Jp[:, i]), -1, 1))) for i in range(3)]
        y0 = np.median([med[k]['y'] for k in med if k.startswith(f'J_{o}_c')], 0)
        P(f"{o}: punta medida {np.round(y0, 1).tolist()} vs modelo {np.round((X(a0[None]) @ coef)[0], 1).tolist()} | s3/s1 modelo {sp[2] / sp[0]:.3f} | "
          f"error relativo por columna {np.round(err, 2).tolist()} | angulo {np.round(ang, 0).tolist()} grados")
if args.salida:
    open(args.salida, 'w', encoding='utf-8').write('\n'.join(out) + '\n')
