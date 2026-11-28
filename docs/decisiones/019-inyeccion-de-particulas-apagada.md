# 019. Inyección de partículas al azar apagada

Estado: adoptada el 2026-11-28. Cambia la fila "Inyección de partículas al azar" de la [004](004-localizacion-en-mapa-conocido.md).

## Problema

La localización inyectaba partículas al azar sobre las celdas libres cuando el scan empezaba a encajar peor en el mapa (MCL aumentado), para recuperarse de un click malo. Estaba encendida en `nav/config/real.yaml` y `nav/config/cafe.yaml`. La 004 ya había anotado que no mostraba beneficio.

## Datos

Corridas sin ROS de `informe/scripts/experimentos_b.py`, con y sin inyección, sobre la grabación del café con pose real y sobre `bag_mapa2` con el mapa final. Resumen en `informe/datos/resumen_b.json` y `clicks_b.json`.

| Caso | Con inyección | Sin inyección |
|---|---|---|
| Seguimiento en el laboratorio, distancia al SLAM (5 semillas) | 4,0 cm | 4,0 cm |
| Seguimiento en el café, error contra la pose real (5 semillas) | 8,2 cm | 8,3 cm |
| Clicks con 2 o 3 m de error en el laboratorio, 180 casos | 32 bien, 145 rechazados, 3 en pose falsa | lo mismo |
| Clicks con 2 o 3 m de error en el café, 180 casos | 22 bien, 123 rechazados, 35 en pose falsa | lo mismo |
| Recorrido del laboratorio con las mesas del centro borradas del mapa (5 semillas) | se pierde en las 5, 5,5 m RMS | 5,3 cm |

## Decisión

Apagarla (`localization.injection_enabled: false`, también el valor por defecto de `LocalizationConfig`). El código queda.

No ayuda en ningún caso medido y hace daño cuando en la sala hay objetos que el mapa no tiene: el scan encaja peor, el filtro llena el mapa de partículas al azar y alguna cae en un falso encaje que le gana a la pose correcta. En un laboratorio con sillas que se mueven ese caso es el normal. La recuperación de un click malo ya la cubre el rechazo del click (004).

## Límites

Medido con replays, no con los nodos ROS ni en el robot. Las dos corridas del robot del 25/11 se hicieron con la inyección encendida y el mapa completo, donde no cambia nada.

## Otro cambio del mismo día

`MonteCarloLocalization.process` revisaba que el scan tuviera retornos válidos con 180 rayos y pesaba con 60. Si los únicos retornos dentro del alcance útil quedaban fuera de esos 60, fallaba con un `TypeError`. Apareció al recortar el alcance del lidar a 4 m en el café. Ahora las dos partes usan el mismo submuestreo y ese scan se descarta como inválido. Test: `test_scan_without_valid_subsampled_beams_is_skipped`.
