# ROSpider + continuum — datos de la etapa experimental (diciembre 2026)

Paquete preparado el 17/12/2026 para que el equipo continúe el plan **«Planeación experimental para publicación científica, versión 5»** (copia en `Documentacion/`). Contiene todos los datos originales de esta etapa (07/12 al 15/12), sus versiones corregidas y el estado de cada fase.

> **Programas:** este paquete trae **datos**, no programas para correr. Los programas están en el repositorio `https://github.com/K3N0NM/ciberfisicos-proyecto-final`. Los programas nuevos de esta etapa y la corrección de la visión todavía **no están en el repo**. Están en `parche_repo/` con la misma estructura de carpetas del repo, y deben subirse **antes** de ir al laboratorio (ver `parche_repo/LEEME_PARCHE.md`).

---

## 1. Lo más importante: la escala de la visión estaba mal (ya corregido)

Desde el inicio de esta etapa (07/12) se usó una **área de trabajo nueva** con los ArUco 0–3 más juntos, pero `vision_v4.py` seguía con las distancias del área anterior (D01…D02 = 267.2, 169.7, 268.2, 165.3, 319.5 cm). Por eso todas las medidas horizontales salían **~1.5 veces más grandes** (x, y, `frente_rel_cm`, `izq_rel_cm`, pose de la araña). La altura `z` sale de la profundidad y **no** se vio afectada.

| Distancia entre centros | En el código (área vieja) | Medido con cinta el 15/12 |
|---|---|---|
| D01 (ArUco 0 → 1, lado largo) | 267.2 cm | **178.5 cm** |
| D12 (1 → 2, lado corto) | 169.7 cm | **102.0 cm** |
| D23 (2 → 3, lado largo) | 268.2 cm | **179.1 cm** |
| D03 (0 → 3, lado corto) | 165.3 cm | **101.5 cm** |
| D02 (0 → 2, diagonal) | 319.5 cm | **205.0 cm** (consistente: √(178.5² + 102²) = 205.6) |

- **Validación:** con el brazo de 39.5 cm en reposo (0, 0, 0), la cinta midió **43 cm** del centro del ArUco 4 a la bola amarilla. La visión vieja decía 64.7 cm; la corregida da **43.0 cm**.
- **Desde el 15/12 a las 17:40** la laptop del laboratorio ya usa las distancias nuevas (`vision_v4.py` de los dos kits). Lo capturado después de esa hora ya está bien (F2.2 válida).
- **Lo capturado antes** se corrigió de forma exacta en este paquete (archivos `*_corregida.csv`, ver sección 3). Los originales **no se tocaron**.
- **Las capturas del 23/11 (30 cm) y 25/11 (39.5 cm)** que están en el repo se hicieron en el área anterior, con las distancias correctas para esa área. **No se corrigen.**
- **Se retracta** la conclusión del reporte de la Fase 2.1 del 15/12 de que «el brazo cambió entre el 25/11 y el 07/12 (~22–25 cm más adelante)». Era este error de escala. Con el marco corregido, el modelo del 25/11 predice las puntas de hoy con 1.5–3.5 cm de diferencia.

---

## 2. Estado de cada fase

| Fase | Qué se hizo | Estado |
|---|---|---|
| **1. Identificación con carga** | 39.5 cm: referencia 0 g (07/12) y E02 con **27 g** (07/12). 30 cm: referencia 0 g, E01 14.6 g (3 partes) y E03 27 g (2 partes) (08/12). 0 g y 14.6 g del 39.5 cm y 0 g del 30 cm vienen del 23–25/11 (en el repo). | **Matriz 2 × 3 completa.** Se usó 27 g porque no había masa de 25 g. Faltan videos y medidas físicas (sección 5). |
| **2.1 Histéresis + jacobiano** | 39.5 cm, 0 / 14.6 / 27 g, 15/12: 3 objetivos × 6 inicios × 3 repeticiones = 54 visitas por carga, más perturbaciones ±Δα. | **Completa para 39.5 cm** (prioridad del plan). 30 cm sin hacer (meta ampliada). |
| **2.2 RL por regiones** | 39.5 cm, RL existente `B2RES3_300000`, araña inmóvil, 15/12. | **0 g: 9/9 válidas. 14.6 g: 4/9** (se perdió el puerto serie). **Faltan 5 corridas de 14.6 g.** |
| **3. Poses de aproximación** | — | Sin empezar. Necesita P2/P3 del equipo investigador (sección 6). |
| **4. Misión S1 vs S2** | — | Sin empezar. Necesita la lista LHS del equipo investigador. |
| **5. Robustez** | — | Opcional. |

### Fase 1 — puntos estáticos útiles por condición (marco corregido)

| Brazo | 0 g | 14.6 g | 27 g |
|---|---|---|---|
| 39.5 cm | 493 (25/11, repo) + referencia 07/12: 144 | 445 (25/11, repo) | **455** (E02, 07/12) |
| 30 cm | 452 (23/11, repo) + referencia 08/12: 152 | **415 + 0 + 40 = 455** (E01 en 3 partes) | **415 + 40 = 455** (E03 en 2 partes) |

- **30 cm.** El USB del UNO R4 se cortaba con el tráfico alto, así que E01 y E03 se capturaron por partes con `--desde-indice`. La primera parte de cada una no escribió `meta.json`, porque el programa se cierra de golpe al reconectarse. Para contar sus estáticos se reconstruyó un meta a partir de la parte siguiente (`meta_reconstruida_NO_ORIGINAL.json`); no es un dato original.
- **39.5 cm, 27 g.** El primer intento (`_descartadas/20261207_171356_arana_giro`) se detuvo porque la araña giró ~13° y se desplazó ~7 cm con la carga. Se ancló la araña y se repitió completo.
- Las referencias 0 g del 07/12 y 08/12 son el «subconjunto común con 0 g en la misma sesión» que pide el plan (10 min del mismo guion).

### Fase 2.1 — resultados con el marco corregido (39.5 cm)

Configuraciones α* (pulsos): **A** (950, 1500, 1500), **B** (950, 2250, 1500), **C** (1390, 2621, 781). Inicios ±δ = 250 pulsos por motor, perturbación del jacobiano Δα = ±150 pulsos, semilla 20261215, guion `guion_F2_395.csv` (sha1 `c62b57da3b0c`). Estos parámetros los propuso Claude el 15/12 y **los debe validar el equipo investigador**.

| Carga | Objetivo | Dispersión al llegar (mediana / máx) | Diferencia entre llegar desde +δ y −δ (motor 1 / 2 / 3) | Repetibilidad dentro de cada inicio | σ3/σ1 medido |
|---|---|---|---|---|---|
| 0 g | A | 0.87 / 1.63 cm | 1.39 / 1.06 / 1.66 cm | 0.25 cm | 0.002 |
| 0 g | B | 0.92 / 1.51 cm | 0.91 / 1.20 / 1.22 cm | 0.48 cm | 0.011 |
| 0 g | C | 0.92 / 2.32 cm | 1.54 / 2.27 / 1.19 cm | 0.23 cm | 0.031 |
| 14.6 g | A | 0.26 / 1.77 cm | 0.03 / 1.35 / 1.72 cm | 0.13 cm | 0.001 |
| 14.6 g | B | 0.43 / 2.84 cm | 0.23 / 1.75 / 1.89 cm | 0.37 cm | 0.007 |
| 14.6 g | C | 0.93 / 2.51 cm | 1.58 / 2.83 / 1.44 cm | 0.16 cm | 0.034 |
| 27 g | A | 0.33 / 2.03 cm | 0.19 / 1.56 / 2.04 cm | 0.18 cm | 0.004 |
| 27 g | B | 0.29 / 1.96 cm | 0.15 / 1.81 / 1.60 cm | 0.14 cm | 0.010 |
| 27 g | C | 1.11 / 2.50 cm | 1.29 / 2.76 / 1.80 cm | 0.16 cm | 0.057 |

- El historial pesa entre 4 y 20 veces más que la repetibilidad: llegar al mismo α* desde otro lado cambia la punta entre 0.9 y 2.8 cm, mientras que repetir desde el mismo inicio la cambia entre 0.13 y 0.48 cm.
- En A y B el motor 1 casi no mueve la punta. Su columna del jacobiano no es confiable allí: la variación relativa entre repeticiones va de 0.8 a 3.5.
- Detalle completo, incluida la comparación con los modelos, en `Fase_2_Histeresis_Control/2.1_Histeresis_Jacobiano/analisis_marco_corregido/`.

### Fase 2.2 — RL por regiones (39.5 cm, marco correcto)

Inicio (950, 1500, 1500), tolerancia 1 cm, máximo 60 pasos. Los objetivos son las puntas medidas en la F2.1 con el marco corregido (`objetivos_F22_*_v2.csv`); el orden está aleatorizado dentro de cada carga.

| Carga | Región | Resultado | Distancia final (r1 / r2 / r3) | Pasos (r1 / r2 / r3) |
|---|---|---|---|---|
| 0 g | A | 3/3 ÉXITO | 0.74 / 0.93 / 0.68 cm | 2 / 4 / 3 |
| 0 g | B | 3/3 ÉXITO | 0.69 / 0.71 / 0.90 cm | 11 / 9 / 9 |
| 0 g | C | 3/3 ÉXITO | 0.67 / 0.89 / 0.78 cm | 13 / 9 / 12 |
| 14.6 g | A | 2 TIMEOUT (r1, r3); falta r2 | 1.55 / — / 1.64 cm | 60 / — / 60 |
| 14.6 g | B | 1 TIMEOUT (r1); faltan r2, r3 | 1.22 / — / — cm | 60 / — / — |
| 14.6 g | C | 1 TIMEOUT (r1); faltan r2, r3 | 1.79 / — / — cm | 60 / — / — |

- **Para el reporte.** El objetivo A coincide con la pose de inicio (α*_A = inicio), así que en A el RL parte casi encima del objetivo. Además, α*_C excede el límite de co-contracción que aplica `alcanzar_brazo2.py` (u1 + máx(u2, u3) = 1.60 > 1.45). El RL llega a C con otra combinación de motores.
- **Corridas inválidas.** La corrida de 0 g de las 17:16 (`_invalidas/`) usó objetivos en el marco inflado y partió de (0, 0, 0): 0/9. Se conserva, pero no cuenta.
- **Corte de la tanda de 14.6 g.** Después de la 4.ª corrida, Windows negó el acceso al puerto COM9 (`WriteFile failed … Access is denied`). El programa no pudo mandar la pose final, así que el brazo quedó en su último comando.

---

## 3. Cómo usar los archivos corregidos

En cada sesión afectada (todas las de `Fase_1_Identificacion/` y `2.1_Histeresis_Jacobiano/`):

| Archivo | Qué es |
|---|---|
| `camara.csv`, `servos.csv`, `comandos.csv`, `meta.json`, `eventos_arduino.txt`, `estaticos.csv`, `sincronizado.csv`, `revision.txt` | **Originales**, sin tocar (marco inflado en x, y, frente, izq) |
| `camara_corregida.csv` | Igual a `camara.csv`, con x_cm, y_cm, x_proy_cm, y_proy_cm, arana_x/y/yaw, frente_rel_cm e izq_rel_cm corregidos |
| `estaticos_corregido.csv`, `sincronizado_corregido.csv`, `revision_corregida.txt`, `sincronizacion_corregida.txt` | Regenerados con los programas del repo (`revisar_captura_v*.py`, `sincronizar_v*.py`) sobre `camara_corregida.csv` |
| `log_recalculo_corregido.txt` | Salida de esos programas |

**Para ajustar modelos o hacer estadística, usa siempre los archivos `*_corregido*`.** La corrección (`parche_repo/herramientas/protocolo_2026_12/corregir_marco_area.py`) es exacta para las posiciones: `vision_v4` calcula la homografía con los 4 centros de ArUco, que son los mismos píxeles con las distancias viejas o las nuevas. El yaw de la araña se corrige con el jacobiano local de esa transformación, que es una aproximación.

Poses del ArUco 4 (araña) en el marco corregido. Origen en el ArUco 0; +x hacia el ArUco 3 (lado corto, 102 cm); +y hacia el ArUco 1 (lado largo, 178.5 cm).

| Sesión | x (cm) | y (cm) | yaw |
|---|---|---|---|
| 39.5 cm, F1, 07/12 | 45.0 | 75.5 | 90.1° |
| 30 cm, F1, 08/12 | 39.6 | 58.6 | 84.8° |
| 39.5 cm, F2.1 y F2.2, 15/12 | 42.2 | 76.3 | 88.4° |

---

## 4. Qué hacer en la próxima jornada de laboratorio (para quien vaya)

**Antes de ir (en la computadora que se va a usar, que puede no ser la de KENON):**

```
git clone https://github.com/K3N0NM/ciberfisicos-proyecto-final
cd ciberfisicos-proyecto-final
REM si el repo todavia no tiene el parche: copiar encima el contenido de parche_repo\ de este zip
python -m pip install -r requirements\pc_camara.txt -r requirements\pc_rl_brazo.txt
```

- Python 3.13 de 64 bits (el RL se entrenó con 3.13). El SDK de la RealSense se instala con `pyrealsense2`. El driver del CH340 (ESP32) normalmente lo pone Windows solo.
- Para probar sin hardware: `rl\brazo_395\fase2_2\F22_SIM.bat`. Usa la cámara pero no mueve el brazo. Si llega a ~2 cm de los objetivos, el RL y las dependencias están bien.
- Las placas ya tienen su firmware (ESP32: `mover_3_motores_v5`; UNO R4: `mover_3_motores_v4`). El Arduino IDE solo hace falta si hay que volver a subirlo.

1. **Revisar el área.** Medir con cinta D01 y D03 entre centros: deben dar 178.5 y 101.5 cm (±1 cm). Si alguien movió un ArUco, **no capturar**: medir las 5 distancias y actualizar `D01, D12, …` en los `vision_v4.py` (`modelos/brazo_395/captura`, `modelos/brazo_300/captura`, `vision/`) y en `vision/vision_v5_mision_final.py`.
2. **Comprobar la visión sin mover nada.** Con la araña en su lugar, correr `modelos/brazo_395/captura/J0_pose_arana.bat`. La primera línea debe decir `area D01..D02 = 178.5, 102.0, 179.1, 101.5, 205.0`.
3. **Comprobar la ESP32 y los servos.** Correr `J0_diag_esp32.bat`: debe aparecer `mover_3_motores_v5` y ~12 V por servo. Si el puerto no es el que encuentra solo, poner el COM en `config.bat` (`set PUERTO=COM9`).
4. **Completar la F2.2 de 14.6 g.** Con la araña inmóvil y la masa de 14.6 g en la punta: correr `rl/brazo_395/fase2_2/F22_14p6g_resto_AUTO.bat` (las 5 corridas que faltan, en el orden aleatorio original). Si la araña cambió de pose desde el 15/12, eso no invalida la prueba (los objetivos están en el marco de la araña), pero hay que anotar la pose nueva con `J0_pose_arana.bat`.
   - Si falla otra vez el puerto: cerrar el Arduino IDE y cualquier monitor serie, desconectar y conectar el USB, y volver a correr.
   - Guardar la carpeta nueva de `rl/brazo_395/alcances/` y el log `fase2_2/F22_14p6g_resto_AUTO_log.txt`.
5. **Grabar video** de cada prueba (pantalla con la visión abierta, o cámara). El plan lo marca obligatorio y en esta etapa no está en los datos (sección 5).
6. **Fase 3** solo si el equipo investigador ya entregó P2/P3 y se resolvió el tamaño del área (sección 6). Si no, usar el tiempo para lo opcional de la sección 5.
7. **Respaldar al final:** copiar las carpetas nuevas a Drive o subirlas al repo bajo `datos/`, y anotar en un `.md` la fecha, el operador, la masa pesada, las incidencias y la pose de la araña.

Seguridad del brazo, como en las jornadas anteriores: alguien junto al interruptor de los servos, avisar antes de cada `AUTO.bat` («el brazo se va a mover»), y no exceder 12 V ni los límites del firmware.

---

## 5. Pendiente de esta etapa (no bloquea, pero el plan lo pide)

- **Videos.** Hubo grabaciones de pantalla en la laptop de KENON; no están en este paquete. Hay que agregarlas a `Fase_*/…/video/` con el nombre de la sesión.
- **Medidas físicas** (página 4 del plan): longitud útil, masas por separado de estructura y efector, radio de polea, distancia radial de los tendones, TPU (marca, Shore, impresión), altura de montaje y pretensión. Ninguna se midió en esta etapa.
- **Cámara.** Los `meta.json` registran una **RealSense D455, serie 234322308430, firmware 5.15.1**. El reporte del repo dice D457; hay que corregirlo en el manuscrito.
- **F2.1 del brazo de 30 cm** (meta ampliada, opcional).
- **El equipo investigador** debe ajustar los modelos de Fase 1 con `estaticos_corregido*.csv` y validar A/B/C, δ y Δα.
- **Masas reales.** Se usaron 14.6 g y 27 g en las notas; conviene volver a pesar con balanza y registrar el valor.

---

## 6. Decisiones abiertas para el equipo investigador (antes de las Fases 3 y 4)

1. **El área actual es chica para el diseño de navegación del plan.** El área mide 102 × 178.5 cm, y la araña ocupó (42, 76) con yaw ~88°, es decir, mirando hacia +y, a lo largo del lado largo.
   - El bloque simétrico (I1–I5 hasta −60 cm longitudinal y ±30 cm lateral) apenas cabe.
   - El LHS (X ∈ [−80, −20] cm, Y ∈ [−50, +50] cm, yaw ±90°) **no cabe**: ±50 cm lateral más el cuerpo de la araña excede 102 cm de ancho.
   - Opciones: reducir los rangos, volver al área grande o reacomodar los ArUco. Si se cambia el área, hay que volver a medir las 5 distancias.
2. **P2 y P3** (Fase 3): seleccionarlos con los modelos corregidos y congelarlos antes de ensayar.
3. **Lista LHS** (Fase 4): semilla, límites, descartes y orden.
4. **Navegación con la visión corregida.** `vision_v5_mision_final.py` manda el área y las poses a la Jetson. Con la escala vieja, las distancias de navegación estaban infladas 1.5 veces. El parche lo corrige, pero la navegación **no se ha probado** con el área nueva: hacer una prueba corta antes de la Fase 3.

---

## 7. Contenido del paquete

```
00_LEEME_PRIMERO.md                    este archivo
Documentacion/                         plan v5 (PDF) y notas de calibración del área
Fase_1_Identificacion/
  L395mm/{M0g, M27g}/<sesión>/         + guion_v5.csv (sha1 56349d781f40)
  L300mm/{M0g, M14p6g, M27g}/<sesión>/ + guion_v4.0_vel1200.csv (sha1 49962a48c0e6)
Fase_2_Histeresis_Control/
  2.1_Histeresis_Jacobiano/            L395mm/{M0g, M14p6g, M27g}, guion_F2_395.csv, analisis_marco_corregido/
  2.2_RL_regiones/                     L395mm/{M0g, M14p6g, _invalidas, _simulaciones}, objetivos, resumen_F2_2.csv
Registros_consola/                     logs de cada .bat (los de alcanzar vienen en UTF-16; hay copia *_utf8.txt)
parche_repo/                           programas para subir al repo (misma estructura de carpetas)
SHA256SUMS.txt                         huellas de todos los archivos del paquete
```

Las carpetas `_intentos`, `_cortadas_USB`, `_descartadas`, `_invalidas` y `_simulaciones` se conservan porque el plan pide no borrar intentos fallidos. No entran en el análisis.
