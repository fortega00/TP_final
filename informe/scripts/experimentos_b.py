#!/usr/bin/env python3
"""Corre la localización de la parte B, sin ROS, sobre grabaciones con distintas condiciones.

Dos conjuntos de datos, cada uno con su referencia:

- `cafe`: café en Gazebo con odometría con deriva, sobre el mapa que hizo nuestro
  SLAM con esa misma grabación. La referencia es la pose del simulador.
- `lab`: el recorrido del laboratorio que construyó el mapa final. No hay pose
  verdadera: la referencia es la trayectoria del SLAM, así que mide acuerdo.
- `lab2`: el otro recorrido del laboratorio, sobre el mismo mapa. Su SLAM vive en
  otra terna y se alinea con un ajuste rígido en `analisis_b.py`.

Cada experimento cambia una sola cosa: un parámetro, el click inicial, los scans
o el mapa. Uso, desde la raíz del repo, después de `experimentos_a.py`:

    PYTHONPATH=slam:nav python informe/scripts/experimentos_b.py [--workers 8] [--only grupo ...]

Deja un JSON por corrida en `informe/datos/experimentos_b/<grupo>/`. Una corrida
que ya existe no se repite.
"""
import argparse
import json
import math
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

REPO = Path(__file__).resolve().parents[2]
DATA = REPO / 'informe/datos'
RUNS_A = DATA / 'experimentos_a'
OUTPUT = DATA / 'experimentos_b'
MAPS = OUTPUT / 'mapas'
TP3_MAPS = REPO.parents[1] / 'tp3/assignment/custom_map/maps'
SEEDS = (1, 2, 3, 4, 5)

# nombre: grabación, mapa, configuración, referencia (None: la pose real de la grabación)
DATASETS = {
    'cafe': ('cafe_sim', RUNS_A / 'etapa_cafe/seed_1/map.yaml', 'nav/config/cafe.yaml', None),
    'lab': ('bag_mapa2', RUNS_A / 'base/seed_7/map.yaml', 'nav/config/real.yaml',
            RUNS_A / 'base/seed_7/trajectory.npy'),
    'lab2': ('bag_mapa', RUNS_A / 'base/seed_7/map.yaml', 'nav/config/real.yaml', None),
}
# pose inicial de lab2 en el mapa final (el robot arranca en la misma marca, girado 180°)
LAB2_START = (0.02, 0.08, math.pi)

# Zonas del mapa del laboratorio (x0, x1, y0, y1) en metros.
DESKS = [(-8.8, -1.9, 3.5, 6.5), (-8.8, -1.9, 0.2, 2.5)]  # las dos filas de mesas del centro
LEFT_ZONE = (-12.0, -6.0, -4.0, 12.0)                      # el tercio izquierdo, paredes incluidas
TOP_WALL = (-9.5, -1.5, 7.0, 8.6)                          # un tramo de la pared de arriba


# ---------- mapas modificados ----------

def read_map(yaml_path):
    meta = yaml.safe_load(Path(yaml_path).read_text())
    return np.array(Image.open(Path(yaml_path).parent / meta['image'])), meta


def write_map(name, image, meta):
    MAPS.mkdir(parents=True, exist_ok=True)
    Image.fromarray(image.astype(np.uint8)).save(MAPS / f'{name}.pgm')
    meta = dict(meta, image=f'{name}.pgm')
    (MAPS / f'{name}.yaml').write_text(yaml.safe_dump(meta))
    return MAPS / f'{name}.yaml'


def zone_mask(image, meta, zone):
    """Máscara de las celdas de la imagen que caen en la zona (x0, x1, y0, y1)."""
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    height, width = image.shape
    x = ox + (np.arange(width) + 0.5) * res
    y = oy + (height - np.arange(height) - 0.5) * res
    return np.outer((y >= zone[2]) & (y <= zone[3]), (x >= zone[0]) & (x <= zone[1]))


def build_maps():
    """Genera las variantes del mapa del laboratorio. Devuelve nombre -> ruta del YAML."""
    image, meta = read_map(DATASETS['lab'][1])
    occupied, free = image == 0, image == 254
    maps = {}

    # Zona mal representada: el mapa dice libre donde hay muebles o paredes.
    erased = image.copy()
    for zone in DESKS:
        erased[zone_mask(image, meta, zone) & occupied] = 254
    maps['sin_mesas'] = write_map('sin_mesas', erased, meta)
    erased = image.copy()
    erased[zone_mask(image, meta, LEFT_ZONE) & occupied] = 254
    maps['sin_zona_izquierda'] = write_map('sin_zona_izquierda', erased, meta)

    # Objetos que están en el mapa y ya no en la sala: cajas de 40 cm en celdas libres.
    rng = np.random.default_rng(0)
    for count in (10, 40):
        extra = image.copy()
        rows, cols = np.nonzero(ndimage.binary_erosion(free, iterations=6))
        for k in rng.choice(len(rows), count, replace=False):
            extra[rows[k] - 4:rows[k] + 4, cols[k] - 4:cols[k] + 4] = 0
        maps[f'cajas_{count}'] = write_map(f'cajas_{count}', extra, meta)

    # Errores del mapa. Escala: el mapa entero estirado alrededor de la partida (0, 0).
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    height = image.shape[0]
    center = np.array([height - 1 + oy / res, -ox / res])  # fila y columna del punto (0, 0)
    for label, scale in (('escala_102', 1.02), ('escala_105', 1.05)):
        scaled = ndimage.affine_transform(image, np.eye(2) / scale, offset=center - center / scale,
                                          order=0, cval=205)
        maps[label] = write_map(label, scaled, meta)
    # Una pared corrida: el tramo de arriba se mueve hacia afuera.
    for label, cells in (('pared_10', 2), ('pared_20', 4), ('pared_40', 8)):
        moved = image.copy()
        mask = zone_mask(image, meta, TOP_WALL)
        strip = np.where(mask, image, 254)
        moved[mask & occupied] = 254
        shifted = np.roll(strip, -cells, axis=0) == 0
        moved[shifted] = 0
        maps[label] = write_map(label, moved, meta)
    # El mapa entero trasladado 10 cm en x: control, la pose tiene que correrse igual.
    maps['traslado_10'] = write_map('traslado_10', image, dict(meta, origin=[ox + 0.10, oy, 0.0]))

    # Calidad del mapa: paredes engrosadas y celdas ocupadas borradas al azar.
    for label, cells in (('grueso_1', 1), ('grueso_2', 2), ('grueso_4', 4)):
        thick = image.copy()
        thick[ndimage.binary_dilation(occupied, iterations=cells)] = 0
        maps[label] = write_map(label, thick, meta)
    for label, keep in (('ralo_50', 0.5), ('ralo_10', 0.1)):
        sparse = image.copy()
        sparse[occupied & (rng.random(image.shape) > keep)] = 254
        maps[label] = write_map(label, sparse, meta)
    return maps


# ---------- una corrida ----------

def reference_pose(dataset, data, index):
    """Pose de referencia (x, y, yaw) del scan `index`, en la terna del mapa."""
    _, _, _, trajectory = DATASETS[dataset]
    if 'truth' in data:
        return data['truth'][index]
    if trajectory is None:
        if index != 0:
            raise ValueError(f'{dataset} only has a reference for its first scan')
        return np.array(LAB2_START)
    slam = np.load(trajectory)
    stamp = data['metadata'][index, 0]
    if not slam[0, 0] <= stamp <= slam[-1, 0]:
        raise ValueError('The scan is outside the reference trajectory')
    return np.array([np.interp(stamp, slam[:, 0], slam[:, 1]), np.interp(stamp, slam[:, 0], slam[:, 2]),
                     np.interp(stamp, slam[:, 0], np.unwrap(slam[:, 3]))])


def run(job):
    """Corre el filtro y devuelve el diagnóstico y la trayectoria estimada."""
    from slam.core.geometry import Pose2D
    from slam.core.types import Scan
    from nav.core.config import NavConfig
    from nav.core.localization import MonteCarloLocalization
    from nav.core.map import load_map

    out = OUTPUT / job['group'] / f"{job['name']}.json"
    if out.exists():
        return job['name']
    recording, default_map, config_path, _ = DATASETS[job['dataset']]
    raw = yaml.safe_load((REPO / config_path).read_text())
    for key, value in job.get('set', {}).items():
        group, name = key.split('.')
        raw[group][name] = value
    raw['localization']['seed'] = job['seed']
    config = NavConfig.from_dict(raw)
    grid = load_map(job.get('map', default_map), config.sensor)
    # Se leen los arreglos una sola vez: indexar el .npz descomprime el arreglo entero cada vez.
    data = np.load(DATA / f'{recording}.npz')
    files = data.files
    data = {name: data[name] for name in files}
    mount = Pose2D(*data['laser'])
    sector = job.get('sector')  # ancho del campo de visión que se conserva, en grados

    def scan_at(i):
        m = data['metadata'][i]
        ranges = data['ranges'][i]
        if sector is not None:
            angles = m[1] + np.arange(len(ranges)) * m[2]
            outside = np.abs(np.arctan2(np.sin(angles), np.cos(angles))) > math.radians(sector) / 2
            ranges = np.where(outside, np.inf, ranges)  # rayos sin retorno: el filtro los ignora
        return Scan(ranges, m[1], m[2], m[3], m[4], m[0], mount)

    first = job.get('first', 0)
    last = job.get('last') or len(data['ranges'])
    start = reference_pose(job['dataset'], data, first)
    # Error del click: `distance` metros en una dirección al azar y `yaw` grados con signo al azar.
    click_rng = np.random.default_rng(1000 + job['seed'])
    direction = click_rng.uniform(0, 2 * math.pi)
    sign = click_rng.choice((-1, 1))
    distance, yaw_error = job.get('click', (0.0, 0.0))
    click = Pose2D(start[0] + distance * math.cos(direction), start[1] + distance * math.sin(direction),
                   start[2] + sign * math.radians(yaw_error))

    mcl = MonteCarloLocalization(grid, config)
    began = time.perf_counter()
    mcl.initialize(click, 0.5, math.pi / 12)  # desvíos del 2D Pose Estimate de RViz
    rows, update_seconds, failure = [], [], None
    try:
        burst_converged = mcl.converge(scan_at(first))
    except ValueError as error:  # el primer scan no tiene retornos válidos
        result = dict(job=job, failure=str(error), samples=[])
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result) + '\n')
        return job['name']
    burst_seconds = time.perf_counter() - began
    rejected = bool(mcl.lost(scan_at(first), after_click=True))

    def record(i):
        pose, _ = mcl.estimate()
        scan = scan_at(i)
        rows.append([float(data['metadata'][i, 0]), i, pose.x, pose.y, pose.yaw, mcl.std_xy,
                     mcl.scan_residual(scan), mcl.unexplained_fraction(scan)])

    record(first)
    for i in range(first, last, job.get('stride', 1)):
        try:
            updated = mcl.process(scan_at(i), Pose2D(*data['odometry'][i]))
        except ValueError as error:  # todas las partículas salieron del mapa, o el scan quedó vacío
            failure = str(error)
            break
        except TypeError:
            # El filtro revisa que el scan tenga retornos válidos con todos los rayos, pero pesa
            # con una submuestra. Si ninguno de la submuestra es válido, `process` falla.
            failure = 'No valid return among the subsampled beams'
            break
        if updated:
            update_seconds.append(mcl.diagnostics['update_seconds'])
            record(i)
    result = dict(job=job, burst_converged=bool(burst_converged),
                  burst_iterations=mcl.diagnostics['burst_iterations'], burst_seconds=burst_seconds,
                  click_rejected=rejected, failure=failure, updates=len(update_seconds),
                  update_ms=1000 * float(np.median(update_seconds)) if update_seconds else None,
                  resamples=mcl.diagnostics['resamples'],
                  injected=mcl.diagnostics['injected_particles'],
                  columns=['stamp', 'index', 'x', 'y', 'yaw', 'std_xy', 'residual', 'unexplained'],
                  samples=np.round(rows, 4).tolist())
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, default=str) + '\n')
    return job['name']


# ---------- lista de experimentos ----------

def variants(group, datasets, changes, seeds=SEEDS):
    """Una corrida por conjunto de datos, variante y semilla. `changes`: nombre -> campos del job."""
    return [dict(group=group, name=f'{dataset}_{label}_s{seed}', dataset=dataset, variant=label,
                 seed=seed, **fields)
            for dataset in datasets for label, fields in changes.items() for seed in seeds]


def alphas(factor, config):
    raw = yaml.safe_load((REPO / config).read_text())['motion']
    return {f'motion.{k}': v * factor for k, v in raw.items()}


def build_jobs(maps):
    jobs = []
    both, all_three = ('cafe', 'lab'), ('cafe', 'lab', 'lab2')

    # Base y sensibilidad a hiperparámetros (preguntas 1 y 2).
    sensitivity = {'base': {}}
    for n in (30, 100, 300, 3000):
        sensitivity[f'particulas_{n}'] = {'set': {'localization.particles': n}}
    for s in (0.03, 0.05, 0.30, 0.60):
        sensitivity[f'sigma_hit_{int(100 * s):03d}'] = {'set': {'sensor.sigma_hit': s}}
    for b in (8, 15, 30, 120):
        sensitivity[f'rayos_{b}'] = {'set': {'sensor.likelihood_beams': b}}
    for z in (0.01, 0.30):
        sensitivity[f'z_rand_{int(100 * z):03d}'] = {'set': {'sensor.z_rand': z, 'sensor.z_hit': 1 - z}}
    for e in (0.2, 0.9):
        sensitivity[f'ess_{int(10 * e):02d}'] = {'set': {'localization.resample_ess_ratio': e}}
    sensitivity['sin_inyeccion'] = {'set': {'localization.injection_enabled': False}}
    sensitivity['scan_matching'] = {'set': {'scan_match.enabled': True}}
    jobs += variants('sensibilidad', all_three, sensitivity)
    for dataset in all_three:
        config = DATASETS[dataset][2]
        noise = {f'ruido_x{f}': {'set': alphas(f, config)} for f in (0.1, 0.25, 4, 16)}
        jobs += variants('sensibilidad', (dataset,), noise)

    # Click inicial con error (pregunta 3): seis lugares de arranque por conjunto.
    for dataset in both:
        data = np.load(DATA / f'{DATASETS[dataset][0]}.npz')
        count = len(data['ranges'])
        starts = np.linspace(0.08 * count, 0.85 * count, 6).astype(int)
        scans_ahead = 150 if dataset == 'cafe' else 220  # unos 30 s de marcha después del click
        clicks = {}
        for k, first in enumerate(starts):
            for distance in (0.0, 0.5, 1.0, 1.5, 2.0, 3.0):
                for yaw in (0, 20, 45, 90, 180):
                    clicks[f'p{k}_d{int(10 * distance):02d}_y{yaw:03d}'] = dict(
                        first=int(first), last=int(min(first + scans_ahead, count)),
                        click=(distance, yaw))
        jobs += variants('click', (dataset,), clicks, seeds=(1, 2, 3))
        jobs += variants('click_sin_inyeccion', (dataset,), {
            name: dict(fields, set={'localization.injection_enabled': False})
            for name, fields in clicks.items() if '_d20_' in name or '_d30_' in name}, seeds=(1, 2, 3))
        # con menos partículas la nube inicial cubre peor el error del click
        for particles in (100, 300):
            jobs += variants(f'click_particulas_{particles}', (dataset,), {
                name: dict(fields, set={'localization.particles': particles})
                for name, fields in clicks.items()
                if any(f'_d{d}_' in name for d in ('00', '05', '10')) and name[-3:] in ('000', '020', '045')},
                seeds=(1, 2, 3))

    # Zona mal representada en el mapa (pregunta 4).
    jobs += variants('zona', ('lab',), {name: {'map': str(maps[name])} for name in
                                        ('sin_mesas', 'sin_zona_izquierda', 'cajas_10', 'cajas_40')})
    # los mismos mapas sin la inyección de partículas al azar
    jobs += variants('zona', ('lab',), {
        f'{name}_sin_inyeccion': {'map': str(maps[name]), 'set': {'localization.injection_enabled': False}}
        for name in ('sin_mesas', 'sin_zona_izquierda')})

    # Odometría contra sensor (pregunta 5): campo de visión y alcance del lidar reducidos.
    sensor = {f'sector_{w:03d}': {'sector': w} for w in (180, 90, 45, 20)}
    for r in (4.0, 2.0, 1.0):
        sensor[f'alcance_{int(10 * r):02d}'] = {'set': {'sensor.max_range': r}}
    jobs += variants('sensor', both, sensor)

    # Velocidad (pregunta 6): usar un scan de cada k equivale a ir k veces más rápido.
    jobs += variants('velocidad', both, {f'k{k:02d}': {'stride': k} for k in (2, 4, 8, 16, 32, 64)})

    # Errores del mapa (pregunta 7).
    jobs += variants('mapa_error', ('lab',), {name: {'map': str(maps[name])} for name in
                                              ('escala_102', 'escala_105', 'pared_10', 'pared_20',
                                               'pared_40', 'traslado_10')})

    # Frecuencia de actualización (pregunta 9): distancia mínima entre actualizaciones.
    gate = {f'paso_{int(100 * d):03d}': {'set': {'localization.min_translation': d,
                                                  'localization.min_rotation': 0.75 * d}}
            for d in (0.02, 0.16, 0.32, 0.64, 1.28)}
    jobs += variants('frecuencia', both, gate)

    # Mapas de otro origen (pregunta 10) y calidad del mapa (pregunta 12).
    jobs += variants('otro_mapa', ('cafe',), {'catedra': {'map': str(TP3_MAPS / 'my_map.yaml'),
                                                         'last': 360}})
    jobs += variants('otro_mapa', ('cafe',), {'propio_tramo': {'last': 360}})
    quality = {f'slam_s{s}': {'map': str(RUNS_A / f'etapa_cafe/seed_{s}/map.yaml')} for s in range(2, 7)}
    jobs += variants('calidad', ('cafe',), quality)
    lab_quality = {name: {'map': str(maps[name])} for name in
                   ('grueso_1', 'grueso_2', 'grueso_4', 'ralo_50', 'ralo_10')}
    for label, folder in (('celda_025', 'celda_025/seed_1'), ('celda_100', 'celda_100/seed_1'),
                          ('otra_semilla', 'base/seed_1'), ('sin_scan_matching', 'odometria_8/seed_1'),
                          ('otro_recorrido', 'recorrido_1/seed_1')):
        if label != 'otro_recorrido':  # ese mapa está en otra terna
            lab_quality[label] = {'map': str(RUNS_A / folder / 'map.yaml')}
    jobs += variants('calidad', ('lab',), lab_quality)
    return jobs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workers', type=int, default=8)
    parser.add_argument('--only', nargs='*', help='grupos a correr')
    args = parser.parse_args()
    jobs = build_jobs(build_maps())
    if args.only:
        jobs = [j for j in jobs if j['group'] in args.only]
    names = [(j['group'], j['name']) for j in jobs]
    if len(set(names)) != len(names):
        raise RuntimeError('Duplicate job names')
    print(f'{len(jobs)} corridas')
    began = time.perf_counter()
    with ProcessPoolExecutor(args.workers) as pool:
        for done, _ in enumerate(pool.map(run, jobs, chunksize=4), 1):
            if done % 100 == 0:
                print(f'{done}/{len(jobs)} en {time.perf_counter() - began:.0f} s', flush=True)
    print(f'listo en {time.perf_counter() - began:.0f} s')


if __name__ == '__main__':
    main()
