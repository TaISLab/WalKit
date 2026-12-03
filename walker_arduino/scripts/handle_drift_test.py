#!/usr/bin/env python3
"""Graba durante N minutos las lecturas de una maneta, tal cual llegan del firmware.

Habla directamente con el firmware por el puerto serie (sin ROS). No lances el nodo de ROS sobre el mismo puerto a la vez.

Uso:
    python3 handle_drift_test.py --port /dev/right_handle --minutes 5 --out deriva_right.csv
    python3 handle_drift_test.py --port /dev/right_handle --minutes 5 --brush-at 120 --out deriva_right_roce.csv

Qué hace:
  - Una tara al principio, cuando la lectura lleva --window segundos estable (desviación típica < --stable kg) y han
    pasado --settle segundos desde que se abrió el puerto. Queda marcada como 'tare' en el CSV.
  - Ninguna otra tara, ningún filtrado ni corrección: cada lectura se guarda tal cual.
  - Cada --status-s segundos envía 'S' y guarda offset y conversiones/s.
  - Con --brush-at S, a los S segundos avisa por pantalla de que hay que rozar la maneta, y a los --brush-hold segundos
    avisa de que hay que soltar. Son solo avisos: no alteran los datos. Quedan en el CSV como 'signal'.

CSV (una fila por evento):
    t_s,kind,value,extra
    kind = reading  -> value: lectura tal cual la publica el firmware
    kind = tare     -> value: lectura justo antes de la tara; extra: 'inicial'
    kind = status   -> extra: offset=... conversions_per_s=...
    kind = signal   -> extra: 'ROCE' o 'SUELTA'
"""
import argparse
import csv
import re
import statistics
import sys
import time
from collections import deque

READING_RE = re.compile(r'^([A-Za-z]{2}):(-?\d+(?:\.\d+)?)$')
STATUS_RE = re.compile(r'offset=(-?\d+).*?conversions_per_s=([\d.]+)')


def parse_line(line, prefix=None):
    """Devuelve ('reading', valor) para 'XX:valor', ('status', texto) para '#scale=...', o None si no es válida."""
    line = line.strip()
    if not line:
        return None
    if line.startswith('#'):
        return ('status', line) if line.startswith('#scale=') else None
    m = READING_RE.match(line)
    if not m:
        return None
    if prefix and m.group(1).upper() != prefix.upper():
        return None
    return ('reading', float(m.group(2)))


def is_stable(samples, now, window, stable_kg):
    """True si hay al menos window*0.5 s de muestras dentro de la ventana y su desviación típica es < stable_kg."""
    recent = [v for t, v in samples if now - t <= window]
    if len(recent) < 5 or (now - samples[0][0]) < window * 0.5:
        return False, None
    return statistics.pstdev(recent) < stable_kg, statistics.fmean(recent)


def slope_per_min(points):
    """Pendiente (kg/min) de una lista de (t_s, valor) por mínimos cuadrados. None si hay menos de 2 puntos."""
    if len(points) < 2:
        return None
    ts = [t for t, _ in points]
    vs = [v for _, v in points]
    mt, mv = statistics.fmean(ts), statistics.fmean(vs)
    den = sum((t - mt) ** 2 for t in ts)
    if den == 0:
        return None
    return 60.0 * sum((t - mt) * (v - mv) for t, v in zip(ts, vs)) / den


def run(args):
    import serial  # pyserial

    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    time.sleep(args.boot_wait)           # el Nano se reinicia al abrir el puerto
    ser.reset_input_buffer()

    t0 = time.monotonic()
    end = t0 + args.minutes * 60
    samples = deque()                    # (t, valor) para decidir la estabilidad de la tara inicial
    readings = []                        # (t_s, valor) de todas las lecturas, para el resumen final
    tared = False
    last_status = t0
    brush_t = None
    brush_released = False

    out = open(args.out, 'w', newline='', encoding='utf-8')
    w = csv.writer(out)
    w.writerow(['t_s', 'kind', 'value', 'extra'])

    def send(cmd):
        ser.write(cmd.encode('ascii'))
        ser.flush()

    print('Conectado a %s. Duración %.2f min. Mantén la maneta libre.' % (args.port, args.minutes))
    try:
        while True:
            now = time.monotonic()
            if now >= end:
                break

            raw = ser.readline().decode('ascii', errors='replace')
            parsed = parse_line(raw, args.prefix) if raw else None
            if parsed and parsed[0] == 'status':
                m = STATUS_RE.search(parsed[1])
                if m:
                    w.writerow(['%.2f' % (now - t0), 'status', '',
                                'offset=%s conversions_per_s=%s' % (m.group(1), m.group(2))])
                    out.flush()
            if parsed and parsed[0] == 'reading':
                v = parsed[1]
                t = now - t0
                samples.append((now, v))
                while samples and now - samples[0][0] > args.window * 3:
                    samples.popleft()
                w.writerow(['%.2f' % t, 'reading', '%.4f' % v, ''])
                readings.append((t, v))

            # Única tara: la inicial, con la maneta estable
            if not tared:
                stable, mean = is_stable(samples, now, args.window, args.stable) if samples else (False, None)
                if now - t0 >= args.settle and stable:
                    send('T')
                    tared = True
                    w.writerow(['%.2f' % (now - t0), 'tare', '%.4f' % mean, 'inicial'])
                    out.flush()
                    samples.clear()
                    print('[%6.1f s] TARA inicial (lectura previa %.3f)' % (now - t0, mean))

            # Avisos para rozar y soltar la maneta
            if args.brush_at is not None and brush_t is None and now - t0 >= args.brush_at:
                brush_t = now
                print('\a\n' + '*' * 60 + '\n*** ROCE AHORA: toca la maneta (roce breve) ***\n' + '*' * 60)
                w.writerow(['%.2f' % (now - t0), 'signal', '', 'ROCE'])
                out.flush()
            if brush_t is not None and not brush_released and now - brush_t >= args.brush_hold:
                brush_released = True
                print('\a*** SUELTA la maneta ***')
                w.writerow(['%.2f' % (now - t0), 'signal', '', 'SUELTA'])
                out.flush()

            # Estado del firmware (offset y conversiones por segundo)
            if now - last_status >= args.status_s:
                send('S')
                last_status = now

            # Respuestas de 'S' que lleguen por el puerto
            while ser.in_waiting:
                line = ser.readline().decode('ascii', errors='replace').strip()
                if line.startswith('#scale='):
                    m = STATUS_RE.search(line)
                    if m:
                        w.writerow(['%.2f' % (time.monotonic() - t0), 'status', '',
                                    'offset=%s conversions_per_s=%s' % (m.group(1), m.group(2))])
                        out.flush()
    except KeyboardInterrupt:
        print('\nInterrumpido por el usuario.')
    finally:
        out.close()
        ser.close()

    print('\nFin. Lecturas: %d. CSV: %s' % (len(readings), args.out))
    s = slope_per_min(readings)
    if s is not None:
        print('Pendiente de todas las lecturas: %+.4f kg/min (sin filtrar; el análisis se hace después)' % s)
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/right_handle', help='puerto serie de la maneta')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--prefix', default=None, help='prefijo esperado de las líneas (LL o RL); si se omite, acepta cualquiera')
    ap.add_argument('--minutes', type=float, default=5.0, help='duración de la grabación')
    ap.add_argument('--out', default='drift_%s.csv' % time.strftime('%Y%m%d_%H%M%S'), help='CSV de salida')
    ap.add_argument('--settle', type=float, default=20.0, help='segundos mínimos antes de la tara inicial')
    ap.add_argument('--window', type=float, default=5.0, help='ventana (s) para decidir estabilidad de la tara inicial')
    ap.add_argument('--stable', type=float, default=0.03, help='desviación típica máxima (kg) para considerar estable')
    ap.add_argument('--status-s', type=float, default=30.0, help='cada cuántos segundos pedir el estado con S')
    ap.add_argument('--boot-wait', type=float, default=3.0, help='espera tras abrir el puerto (reinicio del Nano)')
    ap.add_argument('--brush-at', type=float, default=None, help='segundo en que se pide rozar la maneta (sin valor: no hay aviso)')
    ap.add_argument('--brush-hold', type=float, default=2.0, help='segundos entre el aviso de rozar y el de soltar')
    a = ap.parse_args(argv)
    return run(a)


if __name__ == '__main__':
    sys.exit(main())
