"""Raw handle reading -> kg, from the calibration table walker_loads uses (config/handle_calib.yaml). For the arrows of a handle
that has no `walker_loads` chain behind it (a bag viewed on its own). The implementation is walker_loads' own
(walker_loads/handle_calibration.py: piecewise linear, the end segments go on beyond the table, a negative weight is forced to 0
with a re-tare warning), so the picture and the chain give the same kg.
"""
from walker_loads.handle_calibration import HandleCalibration, load_table  # noqa: F401
