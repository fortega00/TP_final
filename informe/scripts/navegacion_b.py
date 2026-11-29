#!/usr/bin/env python3
"""Mide el planificador sobre el mapa del laboratorio y resume las corridas reales del navegador.

1. Planificador: A* entre pares al azar de celdas transitables, con el costo de
   cercanía a obstáculos (la configuración real) y sin él. Tiempo, largo del
   camino y distancia a los obstáculos.
2. Robot real: de los logs de las dos misiones del 25/11 sale cuántos objetivos
   alcanzó el navegador, con qué error según su propia pose, y qué transiciones hubo.

Escribe `informe/datos/navegacion_b.json`. Uso, desde la raíz del repo:

    PYTHONPATH=slam:nav python informe/scripts/navegacion_b.py
"""
import dataclasses
import json
import re
import time
from pathlib import Path

import numpy as np
from scipy import ndimage

from nav.core.config import NavConfig
from nav.core.map import load_map
from nav.core.planner import Costmap, plan

REPO = Path(__file__).resolve().parents[2]
DATA = REPO / 'informe/datos'
MAP = REPO / 'sesiones/20261116/mapa/intento3_corregido/map.yaml'
RUNS = REPO / 'sesiones/20261125'
PAIRS = 200


def path_stats(costmap, path, seconds):
    points = np.array(path)
    cells = [costmap.cell(x, y) for x, y in path]
    clearance = np.array([costmap.clearance[c] for c in cells])
    return dict(ms=1000 * seconds, largo_m=float(np.hypot(*np.diff(points, axis=0).T).sum()),
                distancia_min_m=float(clearance.min()), distancia_media_m=float(clearance.mean()))


def benchmark():
    config = NavConfig.load_yaml(REPO / 'nav/config/real.yaml')
    grid = load_map(MAP, config.sensor)
    costmaps = {'con_costo': Costmap(grid, config.planner),
                'sin_costo': Costmap(grid, dataclasses.replace(config.planner, clearance_weight=0.0))}
    began = time.perf_counter()
    Costmap(grid, config.planner)
    build_ms = 1000 * (time.perf_counter() - began)
    # pares dentro de la zona transitable más grande, a más de 3 m en línea recta
    labels, _ = ndimage.label(costmaps['con_costo'].traversable, structure=np.ones((3, 3)))
    largest = np.argmax(np.bincount(labels.ravel())[1:]) + 1
    rows, cols = np.nonzero(labels == largest)
    rng = np.random.default_rng(0)
    results, pairs = {name: [] for name in costmaps}, []
    while len(pairs) < PAIRS:
        a, b = rng.integers(len(rows), size=2)
        start = costmaps['con_costo'].point(rows[a], cols[a])
        goal = costmaps['con_costo'].point(rows[b], cols[b])
        if np.hypot(start[0] - goal[0], start[1] - goal[1]) < 3.0:
            continue
        pairs.append((start, goal))
        for name, costmap in costmaps.items():
            began = time.perf_counter()
            path = plan(costmap, start, goal)
            results[name].append(path_stats(costmap, path, time.perf_counter() - began))
    example = max(range(PAIRS), key=lambda k: results['sin_costo'][k]['distancia_media_m'] * 0
                  + results['con_costo'][k]['largo_m'])
    paths = {name: plan(costmap, *pairs[example]) for name, costmap in costmaps.items()}
    summary = {}
    for name, rows_ in results.items():
        summary[name] = {key: dict(mediana=float(np.median([r[key] for r in rows_])),
                                   p95=float(np.percentile([r[key] for r in rows_], 95)),
                                   minimo=float(min(r[key] for r in rows_)),
                                   maximo=float(max(r[key] for r in rows_))) for key in rows_[0]}
    return dict(pares=PAIRS, mapa_de_costos_ms=build_ms, resumen=summary,
                ejemplo={name: np.round(path, 3).tolist() for name, path in paths.items()})


def real_runs():
    out = {}
    for run in ('corrida_corta', 'corrida_larga'):
        text = (RUNS / run / 'mision.log').read_text()
        reached = re.findall(r'goal reached, (\d+) cm and (-?[\d.]+) deg', text)
        out[run] = dict(
            objetivos_alcanzados=len(reached),
            llegada_cm=[int(cm) for cm, _ in reached],
            llegada_grados=[abs(float(deg)) for _, deg in reached],
            planes=len(re.findall(r'Planning result ready', text)),
            replanificaciones_por_obstaculo=text.count('path blocked by an unmapped obstacle'),
            objetivos_abandonados=text.count('goal dropped'),
            veces_perdido=len(re.findall(r'-> LOST', text)),
            cortes_de_lidar=text.count('Lidar unavailable'),
            clicks_rechazados=[int(p) for p in re.findall(r'Click rejected: (\d+) %', text)],
            rafagas=[dict(iteraciones=int(i), ms=int(ms)) for i, ms in
                     re.findall(r'Initial burst: converged in (\d+) iterations, (\d+) ms', text)],
            transiciones=sorted(set(re.findall(r'navigator\]: (\w+ -> \w+)', text))))
    return out


def main():
    result = dict(planificador=benchmark(), robot_real=real_runs())
    (DATA / 'navegacion_b.json').write_text(json.dumps(result, indent=1) + '\n')
    for name, stats in result['planificador']['resumen'].items():
        print(name, {k: (round(v['mediana'], 2), round(v['p95'], 2), round(v['minimo'], 2)) for k, v in stats.items()})
    print('mapa de costos [ms]:', round(result['planificador']['mapa_de_costos_ms'], 1))
    for run, stats in result['robot_real'].items():
        print(run, {k: v for k, v in stats.items() if k != 'transiciones'})


if __name__ == '__main__':
    main()
