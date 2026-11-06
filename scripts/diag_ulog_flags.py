"""Print battery trends and every failsafe flag that changed during a PX4 flight log.
Usage: python3 scripts/diag_ulog_flags.py PX4-Autopilot/build/px4_sitl_default/rootfs/log/<date>/<file>.ulg
(Run WITHOUT python -I: pyulog is installed in ~/.local.)
"""
import sys
import numpy as np
from pyulog import ULog
u = ULog(sys.argv[1])
b = u.get_dataset('battery_status')
t = b.data['timestamp'] / 1e6
idx = np.linspace(0, len(t) - 1, 14).astype(int)
print("t(s)      ", [round(float(t[i] - t[0]), 1) for i in idx])
for key in ('remaining', 'voltage_v', 'current_a', 'warning'):
    if key in b.data:
        print(key.ljust(10), [round(float(b.data[key][i]), 3) for i in idx])
f = u.get_dataset('failsafe_flags')
tt = f.data['timestamp'] / 1e6
for k, v in f.data.items():
    if k == 'timestamp':
        continue
    ch = [i for i in range(1, len(v)) if v[i] != v[i - 1]]
    if ch:
        print("flag change:", k, [(round(float(tt[i] - t[0]), 1), int(v[i])) for i in ch[:3]])
