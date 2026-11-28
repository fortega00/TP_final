#!/usr/bin/env python3
"""Resume las corridas de `experimentos_b.py` contra la referencia de cada conjunto de datos.

- `cafe`: error contra la pose del simulador.
- `lab`: distancia a la trayectoria del SLAM del mismo recorrido (acuerdo, no exactitud).
- `lab2`: igual, después de alinear la trayectoria de su SLAM con un ajuste rígido.

Escribe `informe/datos/resumen_b.json` (una fila por corrida), `clicks_b.json`
(resultado de cada click inicial) y `series_b.npz` (error a lo largo del recorrido
de las corridas que se dibujan). Uso, desde la raíz del repo:

    python informe/scripts/analisis_b.py
"""
import json
import math
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
DATA = REPO / 'informe/datos'
RUNS = DATA / 'experimentos_b'
RUNS_A = DATA / 'experimentos_a'
RECORDINGS = {'cafe': 'cafe_sim', 'lab': 'bag_mapa2', 'lab2': 'bag_mapa'}
SLAM = {'lab': RUNS_A / 'base/seed_7/trajectory.npy', 'lab2': RUNS_A / 'recorrido_1/seed_1/trajectory.npy'}
# Un click queda bien ubicado si la ráfaga termina a menos de esto de la referencia.
GOOD_XY, GOOD_YAW = 0.30, math.radians(15)
LOST_FRACTION = 0.25

_cache = {}


def recording(dataset):
    if dataset not in _cache:
        _cache[dataset] = np.load(DATA / f'{RECORDINGS[dataset]}.npz')
    return _cache[dataset]


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def rigid_fit(points, reference):
    """Rotación y traslación que mejor llevan `points` sobre `reference` (Kabsch)."""
    pc, rc = points.mean(0), reference.mean(0)
    u, _, vt = np.linalg.svd((points - pc).T @ (reference - rc))
    rotation = vt.T @ np.diag([1.0, np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T
    return (points - pc) @ rotation.T + rc


def errors(dataset, samples):
    """Error de posición y de yaw de cada muestra, y la máscara de las que tienen referencia."""
    stamp, index = samples[:, 0], samples[:, 1].astype(int)
    if dataset == 'cafe':
        truth = recording('cafe')['truth'][index]
        return (np.hypot(samples[:, 2] - truth[:, 0], samples[:, 3] - truth[:, 1]),
                np.abs(wrap(samples[:, 4] - truth[:, 2])), np.ones(len(samples), bool))
    slam = np.load(SLAM[dataset])
    inside = (stamp >= slam[0, 0]) & (stamp <= slam[-1, 0])
    reference = np.c_[np.interp(stamp, slam[:, 0], slam[:, 1]), np.interp(stamp, slam[:, 0], slam[:, 2])]
    yaw = np.interp(stamp, slam[:, 0], np.unwrap(slam[:, 3]))
    if dataset == 'lab2':  # otra terna: el yaw no se compara
        reference[inside] = rigid_fit(reference[inside], samples[inside, 2:4])
        return np.hypot(*(samples[:, 2:4] - reference).T), np.full(len(samples), np.nan), inside
    return np.hypot(*(samples[:, 2:4] - reference).T), np.abs(wrap(samples[:, 4] - yaw)), inside


def rmse(values):
    return float(np.sqrt(np.mean(np.square(values))))


def dead_reckoning(dataset):
    """Error de integrar solo la odometría desde la pose inicial correcta."""
    data = recording(dataset)
    odom, stamp = data['odometry'], data['metadata'][:, 0]
    if dataset == 'cafe':
        start, reference, inside = data['truth'][0], data['truth'][:, :2], np.ones(len(odom), bool)
    else:
        slam = np.load(SLAM[dataset])
        inside = (stamp >= slam[0, 0]) & (stamp <= slam[-1, 0])
        reference = np.c_[np.interp(stamp, slam[:, 0], slam[:, 1]), np.interp(stamp, slam[:, 0], slam[:, 2])]
        first = np.argmax(inside)
        start = np.array([*reference[first], np.interp(stamp[first], slam[:, 0], np.unwrap(slam[:, 3]))])
        odom, reference, inside = odom[first:], reference[first:], inside[first:]
    # la odometría se lleva a la terna del mapa haciendo coincidir su primera pose con la inicial
    turn = start[2] - odom[0, 2]
    c, s = math.cos(turn), math.sin(turn)
    dx, dy = odom[:, 0] - odom[0, 0], odom[:, 1] - odom[0, 1]
    path = np.c_[start[0] + c * dx - s * dy, start[1] + s * dx + c * dy]
    error = np.hypot(*(path - reference).T)[inside]
    travelled = float(np.hypot(*np.diff(odom[:, :2], axis=0).T).sum())
    return dict(rmse_cm=100 * rmse(error), final_cm=100 * float(error[-1]), max_cm=100 * float(error.max()),
                metros=travelled)


def summarize(result):
    job = result['job']
    samples = np.array(result['samples'])
    error, yaw_error, inside = errors(job['dataset'], samples)
    e, y = error[inside], yaw_error[inside]
    row = dict(grupo=job['group'], datos=job['dataset'], variante=job['variant'], semilla=job['seed'],
               rmse_cm=100 * rmse(e), p95_cm=100 * float(np.percentile(e, 95)), max_cm=100 * float(e.max()),
               final_cm=100 * float(e[-1]), yaw_rmse_grados=float(np.degrees(rmse(y))),
               fallo=result['failure'], actualizaciones=result['updates'], ms=result['update_ms'],
               rafaga_iteraciones=result['burst_iterations'], rafaga_ms=1000 * result['burst_seconds'],
               residuo_cm=100 * float(samples[:, 6].mean()),
               sin_explicar_max=float(samples[:, 7].max()), remuestreos=result['resamples'])
    return row, samples, error, yaw_error, inside


def click_outcome(result, samples, error, yaw_error):
    """Clasifica un click: bien ubicado, rechazado, o aceptado en una pose falsa."""
    job = result['job']
    good = error[0] < GOOD_XY and yaw_error[0] < GOOD_YAW
    lost_later = bool((samples[1:, 7] > LOST_FRACTION).any())
    if result['click_rejected']:
        outcome = 'rechazado' if not good else 'rechazado_estando_bien'
    elif good:
        outcome = 'bien'
    elif lost_later or result['failure']:
        outcome = 'falso_detectado_en_marcha'
    elif error[-1] < GOOD_XY:
        outcome = 'falso_se_corrige_solo'
    else:
        outcome = 'falso_sin_detectar'
    place = int(job['variant'].split('_')[0][1:])
    return dict(grupo=job['group'], datos=job['dataset'], lugar=place, distancia=job['click'][0],
                yaw=job['click'][1], semilla=job['seed'], resultado=outcome,
                despues_rafaga_cm=100 * float(error[0]), final_cm=100 * float(error[-1]),
                sin_explicar=float(samples[0, 7]), iteraciones=result['burst_iterations'],
                rafaga_ms=1000 * result['burst_seconds'])


def turn_rate_bins(dataset, samples, error):
    """Error medio según la velocidad de giro del robot en cada actualización."""
    data = recording(dataset)
    stamp, yaw = data['metadata'][:, 0], np.unwrap(data['odometry'][:, 2])
    rate = np.abs(np.gradient(yaw, stamp))
    speed = np.hypot(np.gradient(data['odometry'][:, 0], stamp), np.gradient(data['odometry'][:, 1], stamp))
    index = samples[:, 1].astype(int)
    return np.c_[rate[index], speed[index], error]


def main():
    rows, clicks, series, motion = [], [], {}, {}
    files = sorted(RUNS.glob('*/*.json'))
    for path in files:
        result = json.loads(path.read_text())
        job = result['job']
        if not result['samples']:  # el filtro no pudo arrancar: el primer scan no tenía retornos válidos
            rows.append(dict(grupo=job['group'], datos=job['dataset'], variante=job['variant'],
                             semilla=job['seed'], fallo=result['failure'], sin_arrancar=True))
            continue
        row, samples, error, yaw_error, inside = summarize(result)
        if job['group'].startswith('click'):
            clicks.append(click_outcome(result, samples, error, yaw_error))
            continue
        rows.append(row)
        # trayectorias que se dibujan: una semilla de cada variante que cambia el mapa o el sensor
        if job['seed'] == 1 and job['group'] in ('sensibilidad', 'zona', 'mapa_error', 'sensor', 'calidad',
                                                 'velocidad') and job['dataset'] != 'lab2':
            if job['group'] != 'sensibilidad' or job['variant'] == 'base':
                key = f"{job['group']}__{job['dataset']}__{job['variant']}"
                series[key] = np.c_[samples[:, :5], error, samples[:, 6:8]][inside].astype(np.float32)
        if job['group'] == 'sensibilidad' and job['variant'] == 'base':
            motion.setdefault(job['dataset'], []).append(turn_rate_bins(job['dataset'], samples, error)[inside])
    for dataset, parts in motion.items():
        series[f'movimiento__{dataset}'] = np.vstack(parts).astype(np.float32)

    summary = dict(corridas=rows, solo_odometria={d: dead_reckoning(d) for d in ('cafe', 'lab')})
    (DATA / 'resumen_b.json').write_text(json.dumps(summary, indent=1) + '\n')
    (DATA / 'clicks_b.json').write_text(json.dumps(clicks, indent=1) + '\n')
    np.savez_compressed(DATA / 'series_b.npz', **series)

    print(f'{len(rows)} corridas, {len(clicks)} clicks')
    print('solo odometría:', json.dumps(summary['solo_odometria']))
    groups = {}
    for r in rows:
        if r.get('sin_arrancar'):
            print('no arrancó:', r['grupo'], r['datos'], r['variante'], r['semilla'], r['fallo'])
            continue
        groups.setdefault((r['grupo'], r['datos'], r['variante']), []).append(r)
    for (group, dataset, variant), sel in sorted(groups.items()):
        failed = sum(r['fallo'] is not None for r in sel)
        print(f"{group:13s} {dataset:5s} {variant:20s} rmse {np.median([r['rmse_cm'] for r in sel]):6.1f}"
              f" [{min(r['rmse_cm'] for r in sel):5.1f} {max(r['rmse_cm'] for r in sel):6.1f}]"
              f" max {max(r['max_cm'] for r in sel):6.0f} yaw {np.median([r['yaw_rmse_grados'] for r in sel]):4.1f}"
              f" ms {np.median([r['ms'] or 0 for r in sel]):5.1f} n {np.median([r['actualizaciones'] for r in sel]):5.0f}"
              f" fallos {failed}/{len(sel)}")
    outcomes = {}
    for c in clicks:
        key = (c['grupo'], c['datos'], c['distancia'], c['yaw'])
        outcomes.setdefault(key, {}).setdefault(c['resultado'], 0)
        outcomes[key][c['resultado']] += 1
    for key, count in sorted(outcomes.items()):
        print(*key, count)


if __name__ == '__main__':
    main()
