"""Headless jumping demo for SFERS (ICRA 2022).

Shortened version of examples/jumping_delay_scan.ipynb + plot_jumping_delay_scan.ipynb:
a 5-actuator piezoelectric sheet (m=3 pseudo-rigid links per actuator) lies on the
ground; actuators 2-4 are driven (520 V, -1500 V, 520 V) for `delay` seconds and then
switched off.  For each delay the jump height (max over time of the lowest node height)
is reported, as in the paper's delay scan.

Environment variables:
  SFERS_DELAYS    comma-separated delays in s   (default 0.012,0.024,...,0.072)
  SFERS_SIM_TIME  simulated time per run in s   (default 0.15; notebook: 0.833)
  SFERS_M         links per actuator            (default 3, as in the notebook)
  SFERS_WORKERS   parallel processes            (default 3)
  SFERS_OUT       output directory              (default: a new temporary directory)
"""
import csv
import os
import tempfile
import time
from multiprocessing import Pool

import numpy as np

from sfers.robot_simulation.inchworm_envs import EfficientJumperDelayScan


class DelayJumper(EfficientJumperDelayScan):
    """Voltage schedule of examples/jumping_delay_scan.ipynb."""

    def apply_voltages(self, time, period):
        delay = period
        if time < delay:
            return (0.0, self.onVoltages[1], self.onVoltages[2], self.onVoltages[3], 0.0)
        return (0.0, 0.0, 0.0, 0.0, 0.0)


TIME_STEP = 2e-5 / 240  # s, as in the notebook


def make_env(delays, sim_time, m):
    env = DelayJumper(parameter='trimorph parameter 2', delays=np.array(delays))
    env.m = m
    env.timeStep = TIME_STEP
    env.simCycles = int(round(sim_time / TIME_STEP))
    env.recordStepInterval = int(1.25e4)  # ~1 ms, as in the notebook
    env.onVoltages = (520.0, 520.0, -1500.0, 520.0, 520.0)
    env.frictionLow = 1.0
    env.frictionHigh = 1.0
    env.dampingEta = 0.045
    return env


def run_one(job):
    delay, sim_time, m = job
    env = make_env([delay], sim_time, m)
    t0 = time.time()
    env.robot_drive([delay], saving=False, closing=True)
    wall = time.time() - t0
    positions = np.array(env.dataPositions)  # (records, nodes, 3) in cm
    times = np.array(env.dataTime)
    z_min = positions[:, :, 2].min(axis=1)
    i = int(np.argmax(z_min))
    return {'delay': delay, 'jump_mm': 10.0 * float(z_min[i]), 't_peak': float(times[i]),
            'steps': env.simCycles, 'wall_s': wall, 'finite': bool(np.isfinite(positions).all()),
            'times': times, 'positions': positions}


def main():
    delays = [float(d) for d in os.environ.get(
        'SFERS_DELAYS', '0.012,0.024,0.036,0.048,0.060,0.072').split(',')]
    sim_time = float(os.environ.get('SFERS_SIM_TIME', '0.15'))
    m = int(os.environ.get('SFERS_M', '3'))
    workers = int(os.environ.get('SFERS_WORKERS', '3'))
    out_dir = os.environ.get('SFERS_OUT') or tempfile.mkdtemp(prefix='sfers_demo_')
    os.makedirs(out_dir, exist_ok=True)

    print('[demo] SFERS jumping delay scan: N=5 actuators, m=%d, dt=%.3g s, %.3f s simulated '
          '(%d steps) per delay, %d delays, %d workers'
          % (m, TIME_STEP, sim_time, int(round(sim_time / TIME_STEP)), len(delays), workers), flush=True)
    t0 = time.time()
    with Pool(min(workers, len(delays))) as pool:
        results = pool.map(run_one, [(d, sim_time, m) for d in delays])
    print('[demo] total wall time %.1f s' % (time.time() - t0))

    print('[demo] delay_s  jump_height_mm  t_peak_s  wall_s')
    for r in results:
        print('[demo] %7.3f  %14.3f  %8.4f  %6.1f' % (r['delay'], r['jump_mm'], r['t_peak'], r['wall_s']))

    with open(os.path.join(out_dir, 'jump_delay_scan.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['delay_s', 'jump_height_mm', 't_peak_s'])
        for r in results:
            w.writerow([r['delay'], r['jump_mm'], r['t_peak']])
    for r in results:
        np.savez_compressed(os.path.join(out_dir, 'jump_delay_%.3f.npz' % r['delay']),
                            dataTime=r['times'], dataPositions=r['positions'])

    best = max(results, key=lambda r: r['jump_mm'])
    ok = all(r['finite'] for r in results) and best['jump_mm'] > 1.0
    print('[demo] best delay %.3f s -> jump %.2f mm (equivalent drive frequency 1/(2*delay) = %.1f Hz)'
          % (best['delay'], best['jump_mm'], 1.0 / (2.0 * best['delay'])))
    print('[demo] outputs in %s' % out_dir)
    print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
