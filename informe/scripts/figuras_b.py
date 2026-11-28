#!/usr/bin/env python3
"""Genera las figuras de la parte B a partir de los resúmenes de `analisis_b.py`.

Uso, desde la raíz del repo, después de `experimentos_b.py` y `analisis_b.py`:

    python informe/scripts/figuras_b.py
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.ticker
import numpy as np
import yaml
from matplotlib.colors import LinearSegmentedColormap
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
DATA = REPO / 'informe/datos'
FIGURES = REPO / 'informe/figuras'
MAPS = DATA / 'experimentos_b/mapas'
FINAL_MAP = DATA / 'experimentos_a/base/seed_7/map.yaml'

# paleta Okabe-Ito
BLUE, ORANGE, GREEN, VERMILION, PURPLE, GREY = (
    '#0072B2', '#E69F00', '#009E73', '#D55E00', '#CC79A7', '#999999')
plt.rcParams.update({'font.size': 13, 'axes.titlesize': 14, 'axes.labelsize': 13,
                     'legend.fontsize': 12, 'savefig.dpi': 200, 'savefig.bbox': 'tight'})

ROWS = json.loads((DATA / 'resumen_b.json').read_text())['corridas']
SCAN_PERIOD_MS = {'cafe': 200, 'lab': 135}
SPEED = {'cafe': 0.30, 'lab': 0.37}  # velocidad mediana de cada grabación, m/s


def comma(value, digits=1):
    return f'{value:.{digits}f}'.replace('.', ',')


def runs(group, dataset, variant):
    return [r for r in ROWS if r['grupo'] == group and r['datos'] == dataset and r['variante'] == variant
            and not r.get('sin_arrancar')]


def rmse(group, dataset, variant):
    return np.array([r['rmse_cm'] for r in runs(group, dataset, variant)])


SENSITIVITY = [
    ('base', 'configuración usada'), None,
    ('particulas_30', '30 partículas'), ('particulas_100', '100 partículas'),
    ('particulas_300', '300 partículas'), ('particulas_3000', '3000 partículas (usada: 1000)'), None,
    ('rayos_8', '8 rayos por scan'), ('rayos_15', '15 rayos'), ('rayos_30', '30 rayos'),
    ('rayos_120', '120 rayos (usada: 60)'), None,
    ('sigma_hit_003', 'sigma del sensor 3 cm'), ('sigma_hit_005', 'sigma 5 cm'),
    ('sigma_hit_030', 'sigma 30 cm'), ('sigma_hit_060', 'sigma 60 cm (usada: 10 y 15)'), None,
    ('ruido_x0.1', 'ruido de movimiento ÷ 10'), ('ruido_x0.25', 'ruido ÷ 4'),
    ('ruido_x4', 'ruido × 4'), ('ruido_x16', 'ruido × 16'), None,
    ('z_rand_001', 'peso uniforme 1 %'), ('z_rand_030', 'peso uniforme 30 % (usado: 5 %)'),
    ('ess_02', 'remuestreo con ESS < 20 %'), ('ess_09', 'remuestreo con ESS < 90 % (usado: 50 %)'),
    ('sin_inyeccion', 'sin inyección al azar'), ('scan_matching', 'con scan matching'),
]


def figure_sensitivity():
    """Error y costo de la localización al cambiar un parámetro por vez."""
    fig, axes = plt.subplots(1, 3, figsize=(17, 11.5), sharey=True)
    panels = (('cafe', 'Simulación: error contra\nla pose real [cm]', 22),
              ('lab', 'Laboratorio: distancia a la\ntrayectoria del SLAM [cm]', 11))
    y, ticks, labels = 0, [], []
    for row in SENSITIVITY:
        if row is None:
            y -= 0.6
            continue
        name, label = row
        color = VERMILION if name == 'base' else BLUE
        for ax, (dataset, _, limit) in zip(axes, panels):
            values = rmse('sensibilidad', dataset, name)
            median = float(np.median(values))
            ax.barh(y, median, color=color, height=0.62)
            ax.plot([values.min(), values.max()], [y, y], color='black', lw=2.2)
            ax.plot([values.min(), values.max()], [y, y], '|', color='black', ms=11, mew=2.2)
            ax.text(values.max() + 0.02 * limit, y, comma(median), va='center', fontsize=15)
        ms = float(np.median([r['ms'] for r in runs('sensibilidad', 'lab', name)]))
        axes[2].barh(y, ms, color=color, height=0.62)
        axes[2].text(ms + 1, y, comma(ms, 0 if ms >= 10 else 1), va='center', fontsize=15)
        ticks.append(y)
        labels.append(label)
        y -= 1
    for ax, (dataset, title, limit) in zip(axes, panels):
        base = float(np.median(rmse('sensibilidad', dataset, 'base')))
        ax.axvline(base, color=VERMILION, lw=1.6, ls='--', zorder=0, label='valor de la configuración usada')
        ax.set_xlim(0, limit)
        ax.set_title(title, fontsize=18)
        ax.set_xlabel('barra: mediana de 5 semillas\nlínea negra: de la mejor a la peor', fontsize=16)
        ax.xaxis.set_major_formatter(lambda value, _: f'{value:g}'.replace('.', ','))
    axes[0].legend(loc='lower right', fontsize=14, framealpha=1)
    axes[2].set_xlim(0, 150)
    axes[2].axvline(SCAN_PERIOD_MS['lab'], color='black', lw=1.6, ls=':', zorder=0, label='llega un scan nuevo')
    axes[2].legend(loc='lower right', fontsize=14, framealpha=1)
    axes[2].set_title('Tiempo por actualización [ms]\n(laboratorio)', fontsize=18)
    axes[2].set_xlabel('en una laptop, con otras corridas\nen paralelo', fontsize=16)
    for ax in axes:
        ax.grid(axis='x', alpha=0.35)
        ax.set_axisbelow(True)
        ax.tick_params(labelsize=16)
    axes[0].set_yticks(ticks)
    axes[0].set_yticklabels(labels)
    axes[0].set_ylim(y - 1.6, ticks[0] + 0.8)  # lugar para las leyendas debajo de la última fila
    fig.tight_layout()
    fig.savefig(FIGURES / 'b_sensibilidad.png')
    plt.close(fig)


def figure_click():
    """Resultado del click inicial según su error de posición y de ángulo."""
    clicks = [c for c in json.loads((DATA / 'clicks_b.json').read_text()) if c['grupo'] == 'click']
    distances = sorted({c['distancia'] for c in clicks})
    yaws = sorted({c['yaw'] for c in clicks})
    cmap = LinearSegmentedColormap.from_list('ok', ['#f4c7b0', '#ffffff', '#a9d6c5'])
    fig, axes = plt.subplots(1, 2, figsize=(15, 8.2), sharey=True)
    for ax, (dataset, title) in zip(axes, (('cafe', 'Simulación (café)'), ('lab', 'Laboratorio (bag real)'))):
        grid = np.zeros((len(distances), len(yaws)))
        for i, d in enumerate(distances):
            for j, yaw in enumerate(yaws):
                cell = [c['resultado'] for c in clicks
                        if c['datos'] == dataset and c['distancia'] == d and c['yaw'] == yaw]
                good = cell.count('bien')
                rejected = cell.count('rechazado')
                false = len(cell) - good - rejected
                grid[i, j] = good / len(cell)
                ax.text(j, i - 0.26, f'{good} bien', ha='center', va='center', fontsize=14,
                        fontweight='bold' if good == len(cell) else 'normal')
                ax.text(j, i + 0.04, f'{rejected} rechazados', ha='center', va='center', fontsize=11)
                ax.text(j, i + 0.3, f'{false} en pose falsa', ha='center', va='center', fontsize=11,
                        color=VERMILION if false else 'black', fontweight='bold' if false else 'normal')
        ax.imshow(grid, cmap=cmap, vmin=0, vmax=1, aspect='auto')
        ax.set_xticks(range(len(yaws)))
        ax.set_xticklabels([f'{y}°' for y in yaws])
        ax.set_yticks(range(len(distances)))
        ax.set_yticklabels([comma(d) + ' m' for d in distances])
        ax.set_xlabel('error de ángulo del click')
        ax.set_title(f'{title}: 18 clicks por celda', fontsize=15)
        ax.set_xticks(np.arange(-0.5, len(yaws)), minor=True)
        ax.set_yticks(np.arange(-0.5, len(distances)), minor=True)
        ax.grid(which='minor', color='white', lw=2)
        ax.tick_params(which='minor', length=0)
    axes[0].set_ylabel('error de posición del click')
    fig.tight_layout()
    fig.savefig(FIGURES / 'b_click.png')
    plt.close(fig)


def show_map(ax, yaml_path):
    meta = yaml.safe_load(Path(yaml_path).read_text())
    image = np.array(Image.open(Path(yaml_path).parent / meta['image']))
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    ax.imshow(image, cmap='gray', vmin=0, vmax=255, interpolation='nearest',
              extent=[ox, ox + image.shape[1] * res, oy, oy + image.shape[0] * res])
    ax.set_xlim(-12.1, 1.5)
    ax.set_ylim(-4.1, 9.0)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])


def figure_map_errors():
    """Trayectoria estimada sobre mapas con errores, coloreada por la distancia a la referencia."""
    series = np.load(DATA / 'series_b.npz')
    reference = np.load(DATA / 'experimentos_a/base/seed_7/trajectory.npy')
    panels = [('mapa_error__lab__pared_40', 'pared_40', 'Pared de arriba corrida 40 cm'),
              ('mapa_error__lab__escala_105', 'escala_105', 'Mapa estirado 5 %'),
              ('zona__lab__sin_mesas_sin_inyeccion', 'sin_mesas', 'Mesas del centro borradas\n(sin inyección al azar)'),
              ('zona__lab__sin_zona_izquierda_sin_inyeccion', 'sin_zona_izquierda',
               'Tercio izquierdo borrado\n(sin inyección al azar)')]
    fig, axes = plt.subplots(1, 4, figsize=(18, 5.9))
    for ax, (key, map_name, title) in zip(axes, panels):
        show_map(ax, MAPS / f'{map_name}.yaml')
        ax.plot(reference[:, 1], reference[:, 2], color='black', lw=1.0, ls=':', label='referencia (SLAM)')
        data = series[key]
        points = ax.scatter(data[:, 2], data[:, 3], c=100 * data[:, 5], cmap='plasma', vmin=0, vmax=60,
                            s=9, zorder=3)
        ax.set_title(title, fontsize=14)
        ax.set_xlabel(f'RMSE {comma(100 * np.sqrt((data[:, 5] ** 2).mean()), 0)} cm, '
                      f'máximo {comma(100 * data[:, 5].max(), 0)} cm', fontsize=14)
    axes[0].legend(loc='lower left', fontsize=12, framealpha=1)
    bar = fig.colorbar(points, ax=axes, fraction=0.012, pad=0.01, extend='max')
    bar.set_label('distancia a la referencia [cm]', fontsize=14)
    fig.savefig(FIGURES / 'b_mapa.png')
    plt.close(fig)


def curve(ax, group, variants, xs, base_x, label_base=True):
    """Dibuja la mediana y el rango entre semillas de cada conjunto de datos."""
    for dataset, color, name in (('cafe', BLUE, 'simulación'), ('lab', VERMILION, 'laboratorio')):
        points = []
        for variant, x in zip(variants, xs[dataset] if isinstance(xs, dict) else xs):
            values = rmse(group, dataset, variant)
            if len(values):
                points.append((x, np.median(values), values.min(), values.max()))
        base = rmse('sensibilidad', dataset, 'base')
        bx = base_x[dataset] if isinstance(base_x, dict) else base_x
        points.append((bx, np.median(base), base.min(), base.max()))
        points = np.array(sorted(points))
        ax.plot(points[:, 0], points[:, 1], 'o-', color=color, lw=2.2, ms=7, label=name)
        ax.fill_between(points[:, 0], points[:, 2], points[:, 3], color=color, alpha=0.25)
    ax.grid(alpha=0.35)
    ax.set_ylim(0, 26)


def figure_conditions():
    """Error según la velocidad, la distancia entre actualizaciones y lo que ve el lidar."""
    fig, axes = plt.subplots(1, 4, figsize=(18, 4.8), sharey=True)
    ks = (2, 4, 8, 16, 32, 64)
    curve(axes[0], 'velocidad', [f'k{k:02d}' for k in ks],
          {d: [SPEED[d] * k for k in ks] for d in SPEED}, SPEED)
    axes[0].set_xscale('log')
    axes[0].xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    axes[0].set_xticks([0.3, 1, 3, 10, 20])
    axes[0].set_xticklabels(['0,3', '1', '3', '10', '20'])
    axes[0].set_xlabel('velocidad equivalente [m/s]')
    axes[0].set_title('Velocidad\n(un scan de cada k)')
    axes[0].set_ylabel('RMSE [cm]')
    axes[0].legend(loc='upper left')
    steps = (0.02, 0.16, 0.32, 0.64, 1.28)
    curve(axes[1], 'frecuencia', [f'paso_{int(100 * s):03d}' for s in steps], steps, 0.08)
    axes[1].set_xscale('log')
    axes[1].xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    axes[1].set_xticks([0.02, 0.08, 0.32, 1.28])
    axes[1].set_xticklabels(['0,02', '0,08', '0,32', '1,28'])
    axes[1].set_xlabel('avance entre actualizaciones [m]')
    axes[1].set_title('Frecuencia de actualización')
    widths = (180, 90, 45, 20)
    curve(axes[2], 'sensor', [f'sector_{w:03d}' for w in widths], widths, 360)
    axes[2].set_xscale('log')
    axes[2].xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    axes[2].set_xticks([20, 45, 90, 180, 360])
    axes[2].set_xticklabels(['20°', '45°', '90°', '180°', '360°'])
    axes[2].set_xlabel('campo de visión del lidar')
    axes[2].set_title('Lidar con menos campo\n(simulación a 20°: 4 m, fuera de escala)')
    reaches = (4.0, 2.0)
    curve(axes[3], 'sensor', [f'alcance_{int(10 * r):02d}' for r in reaches], reaches, 8.0)
    axes[3].set_xscale('log')
    axes[3].xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    axes[3].set_xticks([2, 4, 8])
    axes[3].set_xticklabels(['2', '4', '8'])
    axes[3].set_xlabel('alcance del lidar [m]')
    axes[3].set_title('Lidar con menos alcance\n(simulación: falla con 4 m o menos)')
    fig.tight_layout()
    fig.savefig(FIGURES / 'b_condiciones.png')
    plt.close(fig)


def main():
    figure_sensitivity()
    figure_click()
    figure_map_errors()
    figure_conditions()


if __name__ == '__main__':
    main()
