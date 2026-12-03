#!/usr/bin/env python3
"""Bench calibration of a handle: raw reading at known masses -> the table walker_loads/config/handle_calib.yaml needs.

The table maps the handle's reading (what /left_handle or /right_handle publish) to kilograms; `partial_loads` interpolates it with a
spline and CLAMPS readings beyond its last point to that point's weight, so a table that ends at 20 kg reports 20 kg for any load above
(in the definitive bags the left handle was above the table's end in up to 22 % of the samples of some MF and LA tests). Extend the table
to the loads the users really put on the handles (50 kg).

Interactive (ROS sourced, handle node running):

    python3 calibrate_handle.py --side left --masses 0 1 2 4 6 8 10 15 20 30 40 50

The session goes one mass at a time, and nothing is measured until you say so:

  1. It shows the step: the mass, and the posture: REPOSO (the grip holds the weight, nobody pushes) or EMPUJANDO (the same weight and,
     in addition, a push forward, to check the cross sensitivity).
  2. You put the mass on the handle AT THE GRIP POSITION (not over the sensor) and press Enter.
  3. It measures for --seconds, with a countdown, and shows the reading it took for that mass.
  4. Enter accepts it and goes to the next step; 'r' measures the same step again.
  Also: 's' skips a step, 'q' ends the session and keeps what was accepted.

Every accepted reading is appended to a CSV (mass_kg,reading,pose), so a session is never lost. At the end it prints, per posture, the
table and a linearity report, and the two lines for handle_calib.yaml (from the REPOSO table).

Without ROS, to analyse a CSV already taken (one row per reading; the pose column is optional, REPOSO if missing):

    python3 calibrate_handle.py --side left --csv FILE
"""
import argparse
import csv
import re
import statistics
import sys
import time
from collections import deque, namedtuple

POSES = ('rest', 'push')
POSE_TEXT = {
    'rest': ('REPOSO', 'el peso lo sostiene la maneta, sin empujar: vertical, sobre el punto de agarre'),
    'push': ('EMPUJANDO', 'el mismo peso, y ademas empuje hacia delante con la maneta'),
}
Step = namedtuple('Step', 'mass pose')
DEFAULT_MASSES = [0, 1, 2, 4, 6, 8, 10, 15, 20, 30, 40, 50]


def summarize(readings, skip_fraction=0.2):
    """Robust value of one mass: the median of the readings after dropping the first `skip_fraction` (the load settling), and the
    spread (the median absolute deviation, scaled to a standard deviation)."""
    kept = readings[int(len(readings) * skip_fraction):]
    if len(kept) < 3:
        raise ValueError('Too few readings (%d) to trust' % len(readings))
    median = statistics.median(kept)
    return median, 1.4826 * statistics.median(abs(v - median) for v in kept)


def build_table(readings_by_mass):
    """{mass_kg: [readings]} -> (masses, values, spreads), sorted by mass. Raises ValueError if the table is not increasing: a handle
    whose reading does not grow with the load cannot be calibrated, and the spline would be garbage."""
    masses = sorted(readings_by_mass)
    values, spreads = [], []
    for m in masses:
        v, s = summarize(readings_by_mass[m])
        values.append(v)
        spreads.append(s)
    for (m0, v0), (m1, v1) in zip(zip(masses, values), zip(masses[1:], values[1:])):
        if v1 <= v0:
            raise ValueError('The reading does not grow from %g kg (%.2f) to %g kg (%.2f)' % (m0, v0, m1, v1))
    return masses, values, spreads


def linearity(masses, values):
    """(slope in reading per kg, offset at 0 kg, largest deviation from the straight line in kg)."""
    n = len(masses)
    mean_m, mean_v = sum(masses) / n, sum(values) / n
    slope = sum((m - mean_m) * (v - mean_v) for m, v in zip(masses, values)) / sum((m - mean_m) ** 2 for m in masses)
    offset = mean_v - slope * mean_m
    return slope, offset, max(abs((v - offset) / slope - m) for m, v in zip(masses, values))


def yaml_lines(side, masses, values):
    fmt = lambda xs: '[' + ', '.join('%.4g' % x for x in xs) + ']'  # noqa: E731
    return ['weight_points:       %s # measurement points in kg' % fmt(masses),
            '%s_handle_points: %s # handle measurement' % (side, fmt(values))]


def build_steps(masses, pose):
    """The sequence of (mass, posture) to measure. pose: 'rest', 'push' or 'both' (rest then push for each mass). A push with 0 kg is
    not a load, so it is not asked for."""
    poses = ('rest', 'push') if pose == 'both' else (pose,)
    return [Step(m, p) for m in masses for p in poses if not (m == 0 and p == 'push')]


def read_csv(path):
    """{(mass_kg, pose): [readings]} from rows 'mass_kg,reading[,pose]'. Headers and comments are skipped; no pose means 'rest'."""
    out = {}
    with open(path, newline='', encoding='utf-8') as f:
        for row in csv.reader(f):
            if not row or row[0].lstrip().startswith('#'):
                continue
            try:
                mass, reading = float(row[0]), float(row[1])
            except (ValueError, IndexError):
                continue          # a header
            pose = row[2].strip() if len(row) > 2 and row[2].strip() else 'rest'
            out.setdefault((mass, pose), []).append(reading)
    return out


def run_session(steps, sample, seconds, ask=input, out=print, log=None, prepare=None):
    """Walks the steps, one at a time. sample(seconds, tick) returns the readings of that window (tick(remaining) is called each
    second). ask/out/log are injected so the session can be tested without a robot. Returns {(mass, pose): [readings]} for the
    accepted steps."""
    results = {}
    i = 0
    repeat = False                      # True al repetir una medida: no se vuelve a preparar (tarar) con el peso puesto
    while i < len(steps):
        step = steps[i]
        name, description = POSE_TEXT[step.pose]
        out('\n[%d/%d] %g kg  ·  %s' % (i + 1, len(steps), step.mass, name))
        out('    %s' % description)
        if prepare and not repeat:
            prepare(step, ask, out)
        answer = ask('    Coloque el peso y pulse Enter para medir (s = saltar, q = terminar): ').strip().lower()
        if answer == 'q':
            break
        if answer == 's':
            i += 1
            repeat = False
            continue

        out('    Midiendo %g s. No toque la maneta ni cambie la carga.' % seconds)
        readings = sample(seconds, lambda remaining: out('      %d s' % remaining))
        try:
            value, spread = summarize(readings)
        except ValueError as e:
            out('    No hay lecturas suficientes (%d): %s. Vuelva a medir.' % (len(readings), e))
            continue
        out('    Lectura: %.2f   (%d muestras, dispersion %.2f)' % (value, len(readings), spread))
        answer = ask('    Enter = aceptar y seguir, r = repetir esta medida: ').strip().lower()
        if answer == 'r':
            repeat = True
            continue
        results[(step.mass, step.pose)] = readings
        if log:
            log(step, readings)
        i += 1
        repeat = False
    return results


def report(data, side):
    """Prints the table and the linearity of each posture, and the handle_calib.yaml lines of the REPOSO table."""
    status = 0
    for pose in POSES:
        table = {m: r for (m, p), r in data.items() if p == pose}
        if not table:
            continue
        print('\n== %s ==' % POSE_TEXT[pose][0])
        try:
            masses, values, spreads = build_table(table)
        except ValueError as e:
            print('Cannot build the table: %s' % e, file=sys.stderr)
            status = 1
            continue
        for m, v, s in zip(masses, values, spreads):
            print('%6.1f kg  reading %9.2f  (spread %.2f)' % (m, v, s))
        if len(masses) < 2:
            print('Need at least two masses for a linearity check.')
            continue
        slope, offset, worst = linearity(masses, values)
        print('\nLinear fit: %.2f reading/kg, %.2f at 0 kg; the table is within %.2f kg of the line%s' % (
            slope, offset, worst, '' if worst < 0.5 else '  <- NOT linear: check the load point and the mounting'))
        if pose == 'rest':
            print('\n' + '\n'.join(yaml_lines(side, masses, values)))
    return status


def ros_sampler(topic):
    """sample(seconds, tick) backed by the handle topic. The node is created once; close() shuts it down."""
    import rclpy
    from walker_msgs.msg import ForceStamped
    rclpy.init()
    node = rclpy.create_node('calibrate_handle')
    buffer = []
    node.create_subscription(ForceStamped, topic, lambda m: buffer.append(float(m.force)), 100)

    def sample(seconds, tick):
        del buffer[:]
        t0 = time.monotonic()
        shown = None
        while True:
            elapsed = time.monotonic() - t0
            if elapsed >= seconds:
                break
            remaining = int(seconds - elapsed) + 1
            if remaining != shown:
                tick(remaining)
                shown = remaining
            rclpy.spin_once(node, timeout_sec=0.05)
        return list(buffer)

    def close():
        node.destroy_node()
        rclpy.try_shutdown()

    sample.close = close
    return sample


def serial_sampler(port, baud=115200, prefix=None):
    """sample(seconds, tick) leyendo la maneta directamente por serie, sin ROS. Un hilo lee el puerto sin parar y muestra la
    lectura en vivo junto a la pregunta. tare() envía 'T' y espera '#tared'. El nodo de ROS debe estar parado."""
    import threading
    import serial  # pyserial

    ser = serial.Serial(port, baud, timeout=0.1)
    time.sleep(3.0)                      # el Nano se reinicia al abrir el puerto
    ser.reset_input_buffer()

    lock = threading.Lock()
    buf = deque(maxlen=50000)            # (instante, valor) de todas las lecturas recibidas
    latest = {'v': None, 'prompt': ''}
    tared = threading.Event()
    stop = threading.Event()

    def reader():
        while not stop.is_set():
            raw = ser.readline().decode('ascii', errors='replace').strip()
            if raw.startswith('#tared'):
                tared.set()
                continue
            m = re.match(r'^([A-Za-z]{2}):(-?\d+(?:\.\d+)?)$', raw)
            if m and (not prefix or m.group(1).upper() == prefix.upper()):
                v = float(m.group(2))
                with lock:
                    buf.append((time.monotonic(), v))
                    latest['v'] = v

    def display():
        while not stop.is_set():
            with lock:
                v, p = latest['v'], latest['prompt']
            txt = '     -' if v is None else '%+9.3f' % v
            sys.stdout.write('\r\033[K  [en vivo: %s] %s' % (txt, p))
            sys.stdout.flush()
            stop.wait(0.2)

    threading.Thread(target=reader, daemon=True).start()
    threading.Thread(target=display, daemon=True).start()

    def sample(seconds, tick):
        t0 = time.monotonic()
        shown = None
        while True:
            elapsed = time.monotonic() - t0
            if elapsed >= seconds:
                break
            remaining = int(seconds - elapsed) + 1
            if remaining != shown:
                tick(remaining)
                shown = remaining
            time.sleep(0.05)
        with lock:
            return [v for t, v in buf if t >= t0]

    def tare():
        tared.clear()
        ser.write(b'T')
        ser.flush()
        return tared.wait(5.0)

    def set_prompt(p):
        with lock:
            latest['prompt'] = p

    def close():
        stop.set()
        time.sleep(0.3)
        ser.close()

    sample.tare = tare
    sample.close = close
    sample.set_prompt = set_prompt
    return sample


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--side', choices=('left', 'right'), required=True)
    ap.add_argument('--topic', help='the handle topic (default /<side>_handle)')
    ap.add_argument('--masses', type=float, nargs='+', default=DEFAULT_MASSES, help='masses in kg, in the order to measure them')
    ap.add_argument('--pose', choices=('rest', 'push', 'both'), default='both',
                    help='rest: only REPOSO; push: only EMPUJANDO; both (default): REPOSO and then EMPUJANDO for each mass')
    ap.add_argument('--seconds', type=float, default=6.0, help='how long to average each measurement')
    ap.add_argument('--out', help='CSV where the accepted readings are appended (default calibration_<side>_<time>.csv)')
    ap.add_argument('--csv', help='analyse an existing CSV instead of measuring')
    ap.add_argument('--serial', metavar='PORT', help='leer la maneta por serie en vez de por ROS (el nodo de ROS debe estar parado)')
    ap.add_argument('--tare-each', action='store_true',
                    help='con --serial: tara con la maneta vacía antes de cada peso (el cero se fija en cada paso)')
    a = ap.parse_args(argv)

    if a.csv:
        return report(read_csv(a.csv), a.side)

    steps = build_steps(a.masses, a.pose)
    out_path = a.out or 'calibration_%s_%s.csv' % (a.side, time.strftime('%Y%m%d_%H%M%S'))
    if a.tare_each and not a.serial:
        ap.error('--tare-each requiere --serial')
    if a.serial:
        sample = serial_sampler(a.serial, prefix='LL' if a.side == 'left' else 'RL')
    else:
        sample = ros_sampler(a.topic or '/%s_handle' % a.side)
    try:
        with open(out_path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(['mass_kg', 'reading', 'pose'])

            def log(step, readings):
                for r in readings:
                    writer.writerow(['%g' % step.mass, '%.4f' % r, step.pose])
                f.flush()

            def prepare(step, ask, out):
                # Repite la tara cuantas veces haga falta: tras cada una se mide el cero y se pregunta si se acepta
                while True:
                    ask('    Maneta VACÍA y sin tocar. Enter = tarar el cero: ')
                    ok = sample.tare()
                    out('    Tara %s.' % ('confirmada' if ok else 'NO confirmada: revise el firmware o el puerto'))
                    zero = sample(3.0, lambda remaining: None)
                    try:
                        value, spread = summarize(zero)
                        out('    Cero tras la tara: %.3f   (%d muestras, dispersión %.3f)' % (value, len(zero), spread))
                    except ValueError as e:
                        out('    No hay lecturas suficientes para el cero (%d): %s' % (len(zero), e))
                    answer = ask('    Enter = aceptar este cero, t = tarar otra vez: ').strip().lower()
                    if answer != 't':
                        break

            def ask_live(prompt):
                # La pregunta se muestra junto a la lectura en vivo (solo con --serial)
                if hasattr(sample, 'set_prompt'):
                    sample.set_prompt(prompt)
                try:
                    return input(prompt)
                finally:
                    if hasattr(sample, 'set_prompt'):
                        sample.set_prompt('')

            data = run_session(steps, sample, a.seconds, ask=ask_live, log=log,
                               prepare=prepare if a.tare_each else None)
    finally:
        sample.close()
    print('\nAccepted readings saved to %s' % out_path)
    return report(data, a.side)


if __name__ == '__main__':
    sys.exit(main())
