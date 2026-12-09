"""Lectura cruda de maneta -> kg con la tabla de config/handle_calib.yaml. ÚNICA implementación en Python: la usan los nodos de
walker_loads, walker_rviz, walker_mocap_eval y mocap_analysis, y hace lo mismo que la versión C++ de partial_loads
(include/walker_loads/handle_calibration.h):

  * Interpolación lineal por tramos entre los puntos de la tabla.
  * Fuera de la tabla, se prolonga la recta del tramo extremo (no se satura al extremo), con un aviso.
  * Un peso negativo se fuerza a 0. Si es más negativo que `negative_warn_kg` (el ruido de la maneta descargada no basta para
    eso) se avisa de que la maneta necesita un re-tarado: con la maneta descargada la lectura ha quedado por debajo del 0 de la
    tabla.

Los avisos se limitan (los 20 primeros, luego uno de cada 100) para no inundar la consola. Python puro (PyYAML).
"""
import bisect
import sys

import yaml

SIDES = ('left', 'right')
DEFAULT_NEGATIVE_WARN_KG = 0.1


def load_table(path):
    """{'weight_points', 'left_handle_points', 'right_handle_points'} del YAML: en formato de parámetros ROS 2
    (partial_loads: ros__parameters: ...) o con las claves en el primer nivel."""
    with open(path, encoding='utf-8') as f:
        doc = yaml.safe_load(f) or {}
    if 'weight_points' not in doc:
        for node in doc.values():
            if isinstance(node, dict) and isinstance(node.get('ros__parameters'), dict) \
                    and 'weight_points' in node['ros__parameters']:
                doc = node['ros__parameters']
                break
    try:
        return {k: [float(v) for v in doc[k]] for k in ('weight_points', 'left_handle_points', 'right_handle_points')}
    except KeyError as exc:
        raise ValueError('%s no tiene la clave %s de la calibración de manetas' % (path, exc)) from None


def _stderr(msg):
    print(msg, file=sys.stderr)


class HandleCalibration:
    """kg(side, lectura) para side 'left' o 'right'. warn(msg) recibe los avisos (por defecto, stderr; un nodo ROS puede pasar
    self.get_logger().warn)."""

    def __init__(self, weight_points, left_points, right_points, negative_warn_kg=DEFAULT_NEGATIVE_WARN_KG, warn=None):
        self._weights = [float(w) for w in weight_points]
        self._raw = {'left': [float(v) for v in left_points], 'right': [float(v) for v in right_points]}
        for side, raw in self._raw.items():
            if len(raw) != len(self._weights) or len(raw) < 2 or any(b <= a for a, b in zip(raw, raw[1:])):
                raise ValueError('The %s handle calibration needs as many increasing raw points as weights (at least 2)' % side)
        self.negative_warn_kg = abs(float(negative_warn_kg))
        self._warn = warn or _stderr
        self._counts = {}

    @classmethod
    def from_yaml(cls, path, **kwargs):
        t = load_table(path)
        return cls(t['weight_points'], t['left_handle_points'], t['right_handle_points'], **kwargs)

    def _throttled(self, key, msg):
        n = self._counts[key] = self._counts.get(key, 0) + 1
        if n <= 20 or n % 100 == 0:
            self._warn('%s (aviso %d)' % (msg, n))

    def raw_kg(self, side, raw_value):
        """La interpolación lineal por tramos, sin forzar a 0 ni avisar (prolonga los tramos extremos fuera de la tabla)."""
        raw = self._raw[side]
        w = self._weights
        i = min(max(bisect.bisect_right(raw, raw_value) - 1, 0), len(raw) - 2)
        t = (raw_value - raw[i]) / (raw[i + 1] - raw[i])
        return w[i] + t * (w[i + 1] - w[i])

    def kg(self, side, raw_value):
        raw_value = float(raw_value)
        kg = self.raw_kg(side, raw_value)
        raw = self._raw[side]
        if kg < 0.0:
            if kg < -self.negative_warn_kg:
                self._throttled((side, 'neg'), '[handle %s] lectura %.3f -> %.3f kg negativo: forzado a 0. '
                                'Hay que re-tarar la maneta %s' % (side, raw_value, kg, side))
            return 0.0
        if raw_value > raw[-1] or raw_value < raw[0]:
            self._throttled((side, 'out'), '[handle %s] lectura %.3f fuera de la tabla [%.3f, %.3f]: extrapolación lineal' % (
                side, raw_value, raw[0], raw[-1]))
        return kg

    def fn(self, side):
        """callable(lectura) -> kg de una maneta."""
        if side not in SIDES:
            raise ValueError('side must be left or right, not %r' % side)
        return lambda raw_value: self.kg(side, raw_value)
