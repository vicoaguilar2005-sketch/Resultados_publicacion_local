#!/usr/bin/env python3
"""generar_guion_F2.py (2026-12-15) Guion de la Fase 2 (histeresis + jacobiano) para captura_v5 / captura_v4.
Objetivos alpha* tomados de poses REALES ya visitadas el 07/12 (0 g y 27 g), con carga < 130 y margen para +-delta.
Propuesta del asistente: pendiente de validar por el equipo investigador.
Uso: python generar_guion_F2.py  -> guion_F2_395.csv y guion_F2_395_info.json
"""
import csv, json, random
SEMILLA = 20261215
OBJ = {'A': (950, 1500, 1500), 'B': (950, 2250, 1500), 'C': (1390, 2621, 781)}   # central / intermedia / periferica segura
DELTA = 250        # histeresis: pulsos, mismo valor para +/- de cada motor
DALFA = 150        # jacobiano: perturbacion local (zona muerta ~50 pulsos)
REF = (0, 0, 0)    # estado de referencia reproducible (tendones flojos)
VEL, ACC = 500, 50
LIM = (1900, 3000, 3000)
filas = []
def m(seg, p, pausa, et):
    assert all(0 <= v <= l for v, l in zip(p, LIM)), (et, p)
    filas.append(dict(indice=len(filas), segmento=seg, clase='estatico', modo='llegada', t_s=0, p1=p[0], p2=p[1], p3=p[2],
                      vel=VEL, acc=ACC, pausa_s=pausa, etiqueta=et))
rnd = random.Random(SEMILLA)
ens = [(o, i, r) for o in OBJ for i in range(6) for r in range(3)]
rnd.shuffle(ens)
for o, i, r in ens:
    a = list(OBJ[o]); k = i // 2; s = 1 if i % 2 == 0 else -1
    ini = a[:]; ini[k] += s * DELTA
    tag = f'H_{o}_I{i+1}_r{r+1}'
    m(0, REF, 0.5, tag + '_ref')
    m(0, ini, 0.5, tag + '_ini')
    m(0, a, 1.5, tag + '_obj')
orden = list(OBJ); rnd.shuffle(orden)
for o in orden:
    a = list(OBJ[o])
    m(1, REF, 0.5, f'J_{o}_ref')
    m(1, a, 1.5, f'J_{o}_c0')
    pert = [(k, s, r) for k in range(3) for s in (1, -1) for r in range(3)]
    rnd.shuffle(pert)
    for k, s, r in pert:
        p = a[:]; p[k] += s * DALFA
        m(1, p, 1.5, f'J_{o}_m{k+1}{"+" if s > 0 else "-"}_r{r+1}')
        m(1, a, 1.5, f'J_{o}_c_m{k+1}{"+" if s > 0 else "-"}_r{r+1}')
with open('guion_F2_395.csv', 'w', newline='', encoding='utf-8') as fh:
    w = csv.DictWriter(fh, fieldnames=list(filas[0])); w.writeheader(); w.writerows(filas)
json.dump({'semilla': SEMILLA, 'objetivos': OBJ, 'delta_histeresis': DELTA, 'delta_jacobiano': DALFA, 'referencia': REF,
           'vel_acc': [VEL, ACC], 'comandos': len(filas), 'visitas_histeresis': len(ens),
           'nota': 'objetivos propuestos por el asistente a partir de poses reales del 07/12; validar con el equipo investigador'},
          open('guion_F2_395_info.json', 'w', encoding='utf-8'), indent=1)
print('comandos', len(filas), '| visitas histeresis', len(ens), '| perturbaciones jacobiano', 3 * 18)
