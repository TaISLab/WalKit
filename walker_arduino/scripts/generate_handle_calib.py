#!/usr/bin/env python3
"""Genera walker_loads/config/handle_calib.yaml a partir de los CSV de calibración de banco (data_cal/).

Cada CSV es una sesión de calibrate_handle.py (filas mass_kg,reading[,pose]). La maneta se deduce del NOMBRE del archivo:
'left' o 'right' como palabra separada por '_', '-' o '.' (cal_left_10kg.csv, cal_right_29kg_3.csv...). Un archivo sin
ninguna de las dos, o con las dos, se ignora con un aviso.

Para cada archivo y masa se toma la mediana de sus lecturas tras descartar el 20 % inicial (el asentamiento de la carga, igual
que calibrate_handle.summarize). Si hay varias sesiones (repeticiones) de la misma masa y maneta, su valor es la media de esas
medianas (--aggregate median para usar la mediana). La tabla resultante se interpola por tramos lineales en walker_loads.

Las dos manetas comparten weight_points, así que se usan las masas medidas en LAS DOS; una masa medida solo en una maneta se
descarta con un aviso. La lectura tiene que crecer con la masa en las dos manetas, o no se escribe nada.

Uso:
    python3 generate_handle_calib.py                       # data_cal/ -> walker_loads/config/handle_calib.yaml
    python3 generate_handle_calib.py --dry-run             # solo muestra la tabla y el YAML
    python3 generate_handle_calib.py --data-dir OTRA --output salida.yaml
"""
import argparse
import datetime
import os
import re
import statistics
import sys
from collections import defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from calibrate_handle import linearity, read_csv, summarize  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_DATA_DIR = os.path.join(HERE, 'data_cal')
REPO_ROOT = os.path.normpath(os.path.join(HERE, '..', '..'))
DEFAULT_OUTPUT = os.path.join(REPO_ROOT, 'walker_loads', 'config', 'handle_calib.yaml')
SIDES = ('left', 'right')
_SIDE_RE = re.compile(r'(?:^|[_\-.])(left|right)(?=[_\-.]|$)', re.IGNORECASE)


def side_of(filename):
    """'left', 'right' o None (ninguna o las dos) según el nombre del archivo."""
    found = {m.lower() for m in _SIDE_RE.findall(os.path.basename(filename))}
    return found.pop() if len(found) == 1 else None


def collect(paths, pose='rest', warn=print):
    """{side: {mass_kg: [(archivo, mediana, dispersión)]}} con un valor por archivo y masa."""
    out = {s: defaultdict(list) for s in SIDES}
    for path in sorted(paths):
        side = side_of(path)
        if side is None:
            warn('AVISO: %s no dice left ni right (o dice los dos) en el nombre: ignorado' % os.path.basename(path))
            continue
        for (mass, p), readings in read_csv(path).items():
            if p != pose:
                continue
            try:
                value, spread = summarize(readings)
            except ValueError as exc:
                warn('AVISO: %s, %g kg: %s; ignorado' % (os.path.basename(path), mass, exc))
                continue
            out[side][mass].append((os.path.basename(path), value, spread))
    return out


def build_tables(data, aggregate='mean', warn=print):
    """(masas comunes, {side: lecturas}, {side: {masa: rango entre sesiones}}). ValueError si falta una maneta, quedan menos de
    dos masas comunes o la lectura no crece con la masa."""
    agg = statistics.mean if aggregate == 'mean' else statistics.median
    for s in SIDES:
        if not data[s]:
            raise ValueError('No hay CSV de la maneta %s' % s)
    common = sorted(set(data['left']) & set(data['right']))
    for s in SIDES:
        for m in sorted(set(data[s]) - set(common)):
            warn('AVISO: %g kg solo está medido en la maneta %s: descartado (weight_points es común)' % (m, s))
    if len(common) < 2:
        raise ValueError('Hacen falta al menos dos masas medidas en las dos manetas (hay %d)' % len(common))
    values, ranges = {}, {}
    for s in SIDES:
        values[s] = [agg([v for _, v, _ in data[s][m]]) for m in common]
        ranges[s] = {m: max(v for _, v, _ in data[s][m]) - min(v for _, v, _ in data[s][m]) for m in common}
        for (m0, v0), (m1, v1) in zip(zip(common, values[s]), zip(common[1:], values[s][1:])):
            if v1 <= v0:
                raise ValueError('Maneta %s: la lectura no crece de %g kg (%.2f) a %g kg (%.2f)' % (s, m0, v0, m1, v1))
    return common, values, ranges


def _fmt(xs, spec):
    return '[' + ', '.join(spec % x for x in xs) + ']'


def render_yaml(masses, values, data, ranges, sources_dir):
    """El texto de handle_calib.yaml (formato de parámetros ROS 2 que lee partial_loads), con la procedencia en comentarios."""
    lines = [
        '# Calibración de las manetas: lectura cruda (/left_handle, /right_handle) -> kg.',
        '# GENERADO por walker_arduino/scripts/generate_handle_calib.py el %s' % datetime.datetime.now().strftime('%Y-%m-%d %H:%M'),
        '# a partir de los CSV de %s. No editar a mano: regenerar.' % sources_dir,
        '# Interpolación lineal por tramos; un peso negativo se fuerza a 0 con un aviso de re-tarar la maneta.',
        '#',
        '# masa_kg | left: lectura (sesiones, rango entre sesiones) | right: lectura (sesiones, rango entre sesiones)',
    ]
    for i, m in enumerate(masses):
        lines.append('# %7.4g | %9.2f (%d, %6.2f) | %9.2f (%d, %6.2f)' % (
            m, values['left'][i], len(data['left'][m]), ranges['left'][m],
            values['right'][i], len(data['right'][m]), ranges['right'][m]))
    for s in SIDES:
        slope, offset, worst = linearity(masses, values[s])
        lines.append('# %s: %.2f lectura/kg, %.2f a 0 kg, máxima desviación de la recta %.2f kg' % (s, slope, offset, worst))
    lines += [
        '---',
        '',
        'partial_loads:',
        '  ros__parameters:',
        '    weight_points:       %s # measurement points in kg' % _fmt(masses, '%.4f'),
        '    left_handle_points:  %s # handle measurement' % _fmt(values['left'], '%.2f'),
        '    right_handle_points: %s # handle measurement' % _fmt(values['right'], '%.2f'),
        '',
    ]
    return '\n'.join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data-dir', default=DEFAULT_DATA_DIR, help='carpeta con los CSV (por defecto %(default)s)')
    ap.add_argument('--output', default=DEFAULT_OUTPUT, help='YAML a escribir (por defecto %(default)s)')
    ap.add_argument('--pose', default='rest', choices=('rest', 'push'), help='postura de las filas a usar')
    ap.add_argument('--aggregate', default='mean', choices=('mean', 'median'),
                    help='cómo combinar varias sesiones de la misma masa')
    ap.add_argument('--dry-run', action='store_true', help='mostrar el YAML sin escribirlo')
    args = ap.parse_args(argv)

    paths = [os.path.join(args.data_dir, f) for f in os.listdir(args.data_dir) if f.lower().endswith('.csv')]
    if not paths:
        sys.exit('No hay CSV en %s' % args.data_dir)
    warn = lambda msg: print(msg, file=sys.stderr)  # noqa: E731
    data = collect(paths, args.pose, warn)
    try:
        masses, values, ranges = build_tables(data, args.aggregate, warn)
    except ValueError as exc:
        sys.exit('ERROR: %s' % exc)
    text = render_yaml(masses, values, data, ranges, os.path.relpath(os.path.abspath(args.data_dir), REPO_ROOT))
    if args.dry_run:
        print(text)
        return
    with open(args.output, 'w', encoding='utf-8') as f:
        f.write(text)
    print(text)
    print('Escrito %s (%d masas, %d CSV)' % (args.output, len(masses), len(paths)))


if __name__ == '__main__':
    main()
