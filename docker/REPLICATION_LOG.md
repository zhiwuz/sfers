---
venue: ICRA
year: 2022
repo: zhiwuz__sfers
url: https://github.com/zhiwuz/sfers
commit: 26bf7c9
paper: Scalable Simulation and Demonstration of Jumping Piezoelectric 2-D Soft Robots
languages: Python, Jupyter Notebook
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/jump_demo.py
base_image: python:3.8-slim-bookworm
gpu_required: "no"
data: none (pure simulation)
demo: shortened jumping delay scan from examples/jumping_delay_scan.ipynb (5-actuator sheet, m=3, paper time step; actuators 2-4 on for 12-72 ms), prints jump height per delay; plus the upstream pytest suite
run_command: docker build --progress=plain -t osrr/zhiwuz__sfers:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/zhiwuz__sfers:demo
result: partial
result_detail: "jumping delay scan (6 delays, 0.15 s each, 1.8 M PyBullet steps per run): jump heights 2.6/9.6/8.6/7.0/4.9/2.9 mm for delays 12-72 ms, peak 9.6 mm at 24 ms and 8.6 mm at 36 ms (the paper's 14 Hz drive; paper reports ~8 mm in simulation and >=7.5 mm measured); pytest 75 passed in 95 s"
fixes: python_requires<=3.9.1 and pybullet==2.5.5 with no Py3.8 wheel, so Python 3.8 image with build-essential to compile pybullet; bullseye-security apt 404s, so moved to bookworm base; opencv needs libgl1/libglib2.0-0; upper bounds on numpy/scipy/matplotlib/opencv for Py3.8; jupyter not installed; new headless demo script replaces the notebook (scan Pool capped to 3 workers instead of os.cpu_count())
image_size: 1.4 GB
build_minutes: 4
work_minutes: 50
date: "2026-12-14"
---

## Summary

SFERS is a PyBullet pseudo-rigid-body simulator for planar piezoelectric soft robots, made of 5 actuators with m links each. It
builds in a Python 3.8 container (CPU only; there is no GPU code). The upstream pytest suite passes (75 tests). A headless,
shortened version of the paper's jumping delay scan (`examples/jumping_delay_scan.ipynb`) reproduces the jumping result.
Actuators 2-4 are switched on (520/-1500/520 V) for a delay and then switched off, and the sheet jumps off the ground. The
largest jump is 9.6 mm at a 24 ms delay and 8.6 mm at 36 ms (= 1/(2·14 Hz), the paper's jumping drive frequency). The
paper reports about 8 mm in simulation and at least 7.5 mm in experiment (arXiv 2202.13521, Sec. III-C).

## Repository

- `src/sfers/robot_simulation/inchworm_envs.py`: the simulators (cantilever, inchworm gaits, period/delay scans,
  `EfficientJumper*`, `EfficientMover*`). `create_actuator.py` builds the multi-body and does the voltage-to-torque control.
  `model_parameters.py` holds the trimorph material parameters.
- `tests/test_simulators.py`: the pytest suite (10-step runs of every simulator and scanner, recorder, save/load state).
- `examples/*.ipynb`: the jumping and efficient-mover delay scans and their plots, which need `data/` folders that are not in the repo.
- There was no Dockerfile.

## Steps

1. Read the README, setup.py and requirements. `python_requires='>=2.7.*, <=3.9.1'` and `pybullet==2.5.5`, so I chose Python 3.8.
2. `python:3.8-slim-bullseye`: apt failed with `404 Not Found` on bullseye-security packages (perl-base, libc6, ...).
   I switched to `python:3.8-slim-bookworm`.
3. pybullet 2.5.5 is installed from sdist and compiled with build-essential (`MAKEFLAGS=-j3`). The whole build took 3.5 min.
   opencv-python and opencv-contrib-python need `libgl1 libglib2.0-0`. numpy, scipy, matplotlib and opencv are capped to
   their last Python 3.8 releases. jupyter is not installed. The package is installed with `pip install --no-deps -e .`,
   and the image runs as the non-root user `sfers`.
4. `pytest tests/`: 75 passed in 95 s (`--cpus=3`).
5. The notebook's scan (30 delays × 1e7 steps at dt = 2e-5/240 s, i.e. 0.83 s simulated) runs at about 7k steps/s per
   process, about 24 min per delay. That is hours on 3 CPUs. The upstream `InchwormPeriodScan.multi_thread_setup` also
   opens `os.cpu_count()` (16) processes. So I wrote `docker/jump_demo.py`. It uses the notebook's exact schedule and
   parameters (m=3, same dt, voltages, friction 1.0, damping 0.045, 1.25e4-step record interval), and its own Pool of
   `SFERS_WORKERS=3`. It shortens the horizon to 0.15 s, which is after the jump peak (peaks occur at 67-102 ms), and
   scans 6 delays. The jump height is computed as in `plot_jumping_delay_scan.ipynb` (max over time of the lowest node height, × 10 for mm).
6. Trial run with delays 0.02/0.04/0.06 s over 0.2 s: 7.9/8.1/4.9 mm. Then the default run below.

All containers ran with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`, and the build used at most 3 parallel jobs (`MAKEFLAGS=-j3`).

## Result

```
[demo] SFERS jumping delay scan: N=5 actuators, m=3, dt=8.33e-08 s, 0.150 s simulated (1800000 steps) per delay, 6 delays, 3 workers
[demo] total wall time 448.0 s
[demo] delay_s  jump_height_mm  t_peak_s  wall_s
[demo]   0.012           2.647    0.0667   259.2
[demo]   0.024           9.624    0.0781   199.8
[demo]   0.036           8.632    0.0792   202.1
[demo]   0.048           7.017    0.0875   196.0
[demo]   0.060           4.884    0.0948   191.6
[demo]   0.072           2.864    0.1021   188.7
[demo] best delay 0.024 s -> jump 9.62 mm (equivalent drive frequency 1/(2*delay) = 20.8 Hz)
[demo] RESULT: PASS
```

pytest: `75 passed in 94.92s`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/zhiwuz__sfers.git
cd zhiwuz__sfers
docker build --progress=plain -t osrr/zhiwuz__sfers:demo .
docker run --rm --cpus=3 osrr/zhiwuz__sfers:demo                                   # jumping demo, ~8 min
docker run --rm osrr/zhiwuz__sfers:demo python -m pytest -q -p no:cacheprovider tests/
# custom scan, outputs (CSV + npz trajectories) kept on the host:
mkdir -p out && chmod 777 out
docker run --rm -e SFERS_DELAYS=0.02,0.03,0.04 -e SFERS_SIM_TIME=0.2 -e SFERS_OUT=/out -v "$PWD/out:/out" osrr/zhiwuz__sfers:demo
```

## Limitations / notes

- The demo is shortened compared with the notebook: 6 delays instead of 30, and 0.15 s instead of 0.83 s simulated. The
  dynamics, time step and m are unchanged. The full notebook scan would take about 4 h on 3 CPUs.
- In the paper, simulation and experiment agree in a jump-height vs frequency plot (Fig. 12). The plotted values are not
  given in the text, so the comparison is only against "~8 mm" (simulation) and ">= 7.5 mm" (experiment). The peak in
  this coarse scan is at 24 ms (20.8 Hz) rather than 14 Hz. At 14 Hz (36 ms) the simulation gives 8.6 mm.
- The other notebooks (efficient mover scan, plots, video from data) need data folders that are not published. Those
  code paths (scanners, recorder from data) are covered only by the unit tests.
- No GPU is used. PyBullet runs in DIRECT mode on CPU.

## Reviewer note (main session, 2026-12-14)
Downgraded success → partial. The authors' simulator runs and its test suite passes, and the jump height at the paper's 14 Hz drive (8.6 mm) is close to the paper's ~8 mm simulated. But the delay scan was cut from 30 delays × 0.83 s to 6 delays × 0.15 s, and in that coarse scan the highest jump falls at a 24 ms delay (~21 Hz), not at the paper's 14 Hz, so the paper's frequency response (Fig. 12) is not reproduced. The other notebooks need data folders that were not published.
