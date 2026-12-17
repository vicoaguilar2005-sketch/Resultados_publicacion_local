# Parche para el repositorio `K3N0NM/ciberfisicos-proyecto-final`

Estos archivos van al repo **con la misma ruta**. Copia el contenido de `parche_repo/` (sin este LEEME) sobre la raíz del repo, revisa con `git diff` y haz commit:

```bash
git clone https://github.com/K3N0NM/ciberfisicos-proyecto-final
cd ciberfisicos-proyecto-final
# copiar encima el contenido de parche_repo/ (Windows: arrastrar las carpetas y aceptar reemplazar)
git add -A
git commit -m "Protocolo dic-2026: area ArUco actual, alcanzar_brazo2 v10, scripts F1/F2 y correccion de marco"
git push
```

## Qué cambia

| Ruta en el repo | Cambio |
|---|---|
| `modelos/brazo_395/captura/vision_v4.py` | **Distancias del área actual** (178.5, 102.0, 179.1, 101.5, 205.0). Solo cambian esa línea y `VERSION_VISION`. |
| `modelos/brazo_300/captura/vision_v4.py` | Igual. |
| `vision/vision_v4.py` | Igual. |
| `vision/vision_v5_mision_final.py` | Igual (es la visión de la misión, Fases 3 y 4). También se corrigió el comentario: las distancias son entre **centros**. |
| `rl/brazo_395/alcanzar_brazo2.py` | **v10**: opción `--objetivos-csv` (lista fija de objetivos con etiqueta; `resumen.csv` agrega la columna `etiqueta`). Sin la opción hace lo mismo que la v9. |
| `rl/brazo_395/fase2_2/` (nuevo) | Objetivos de la F2.2 (marco corregido) y `.bat`: `F22_0g_AUTO`, `F22_14p6g_AUTO`, **`F22_14p6g_resto_AUTO`** (las 5 corridas que faltan) y `F22_SIM` (sin hardware). Leen `PY`, `PUERTO` e `ID5` de `modelos/brazo_395/captura/config.bat`. |
| `modelos/brazo_395/captura/` (nuevos) | `generar_guion_F2.py`, `guion_F2_395.csv` (sha1 c62b57da3b0c), `guion_F2_395_info.json`, `F2_395mm_{0g,14p6g,27g}_AUTO.bat` (Fase 2.1), `J1_395mm_referencia_0g_AUTO.bat`, `J1_395mm_captura_completa_AUTO.bat <masa>` (Fase 1), `J0_diag_esp32.*` (puertos, firmware y voltaje; no mueve) y `J0_pose_arana.*` (pose de la araña; no mueve). |
| `modelos/brazo_300/captura/` (nuevos) | `guion_v4.0_vel1200.csv` (sha1 49962a48c0e6, el guion usado el 08/12), `J1_300mm_captura_AUTO.bat <masa> [desde_indice] [segundos]`, `J0_cero_y_voltaje.*` (**lleva los motores a 0**), `J0_subir_firmware_v4.bat` (sube `firmware/brazo_300/mover_3_motores_v4` al UNO R4) y `J0_pose_arana.*`. |
| `requirements/pc_rl_brazo.txt` (nuevo) | `stable-baselines3==2.9.2`. Lo necesita `alcanzar_brazo2.py` para cargar el RL; **no** estaba en `pc_camara.txt`. En la laptop de KENON estaba en `C:\rl\venv`. |
| `herramientas/protocolo_2026_12/` (nuevo) | `corregir_marco_area.py` (corrige capturas hechas con las distancias viejas en el área nueva) y `analizar_F2.py` v2 (histéresis y jacobiano de la F2.1, con `--camara camara_corregida.csv`). |

## Notas

- Los `.bat` del brazo de 39.5 cm toman `PY`, `PUERTO`, `ID5` y `VOLT_MIN` de `config.bat`. Si la computadora no es la de KENON, solo hay que revisar ese archivo (por ejemplo `set PY=py -3.11` o `set PUERTO=COM9`).
- Los `.bat` del brazo de 30 cm usan `python` y buscan el puerto solos (VID 2341).
- Los logs de `alcanzar_brazo2.py` (Tee-Object de PowerShell 5) quedan en UTF-16. Se abren bien con el Bloc de notas.
- **No** se cambiaron `variantes/navegacion_obstaculos/vision_nuevo_espacio_udp_v44_deposito.py` ni `rl/brazo_300_ppo/data_rl_objeto.py`. Son variantes antiguas que también tienen las distancias del área grande; no se usan en el plan.
- **Verificación de los guiones.** Los `.bat` comprueban el sha1 del guion antes de mover nada. La huella se calcula con fin de línea CRLF, así que da lo mismo si el repo se clonó con `git` (Windows convierte a CRLF) o se bajó como ZIP de GitHub (LF). Huellas: `guion_v5.csv` 56349d781f40, `guion_F2_395.csv` c62b57da3b0c y `guion_v4.0_vel1200.csv` 49962a48c0e6. Ojo: el `guion_sha1` que escribe `captura_v*.py` en `meta.json` se calcula sobre los bytes del archivo, así que con LF dará otro valor (`guion_v5.csv` con LF: 020f4398192c). Es el mismo guion.
