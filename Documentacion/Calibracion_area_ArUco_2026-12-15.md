# Calibración del área ArUco — 15/12/2026

## Medidas con cinta (entre CENTROS de los marcadores; KENON y compañero, 17:33–17:40)

| Par | Distancia |
|---|---|
| ArUco 0 → 1 (D01, lado largo, abajo en la imagen) | 178.5 cm |
| ArUco 1 → 2 (D12, lado corto izquierdo) | 102.0 cm |
| ArUco 2 → 3 (D23, lado largo, arriba) | 179.1 cm |
| ArUco 0 → 3 (D03, lado corto derecho) | 101.5 cm |
| ArUco 0 → 2 (D02, diagonal) | 205.0 cm. La primera medida (256 cm) se descartó por inconsistente y se volvió a medir. |

En la imagen de la cámara (848 × 480): ArUco 0 abajo a la derecha, 1 abajo a la izquierda, 2 arriba a la izquierda y 3 arriba a la derecha.
Marco del área: origen en el ArUco 0, +x hacia el ArUco 3, +y hacia el ArUco 1. Así quedan los centros (cm): 0 (0, 0), 1 (0, 178.5), 2 (102.0, 177.8), 3 (101.5, −1.3).

## Validación

- Brazo de 39.5 cm en (0, 0, 0), araña en (42.2, 76.3) cm con yaw de 88.4° (marco corregido).
- Distancia horizontal medida con cinta del centro del ArUco 4 al centro de la bola amarilla: **43 cm**.
- Visión con las constantes viejas: frente = 64.7 cm. Con las nuevas: **43.0 cm**.
- La altura z (13.0 cm en reposo) no depende de estas constantes.

## Constantes anteriores (área grande, usada hasta el 01/12)

D01, D12, D23, D03, D02 = 267.2, 169.7, 268.2, 165.3, 319.5 cm (área de 1.70 × 2.67 m del README del repo).
Siguen siendo correctas para las capturas del 23/11 y 25/11.

## Archivos con las constantes

`vision_v4.py` en `modelos/brazo_395/captura/`, `modelos/brazo_300/captura/` y `vision/`, y `vision/vision_v5_mision_final.py`.
Si el área se vuelve a mover, hay que actualizar los cuatro y repetir la validación con cinta.

## Cámara (según los meta.json)

Intel RealSense **D455**, serie 234322308430, firmware 5.15.1, 848 × 480 a 60 cuadros/s, en USB 3.2. En USB 2.1 falla con «Couldn't resolve requests».
