# SFERS (Simulation Framework for Electroactive Robotic Sheet), ICRA 2022
# "Scalable Simulation and Demonstration of Jumping Piezoelectric 2-D Soft Robots"
#
# CPU only (PyBullet in DIRECT mode, no GUI, no GPU).
#
# Build:   docker build -t osrr/zhiwuz__sfers:demo .
#
# Run the default demo (shortened version of examples/jumping_delay_scan.ipynb:
# 5-actuator / m=3 pseudo-rigid-body sheet, actuators 2-4 switched on first,
# actuators 1 and 5 after a delay; prints the jump height per delay and a
# RESULT line):
#          docker run --rm osrr/zhiwuz__sfers:demo
#
# Tune the demo with environment variables:
#          docker run --rm -e SFERS_DELAYS=0.004,0.02,0.04 -e SFERS_SIM_TIME=0.25 \
#              -e SFERS_WORKERS=3 -e SFERS_OUT=/out -v "$PWD/out:/out" osrr/zhiwuz__sfers:demo
#
# Run the upstream unit tests:
#          docker run --rm osrr/zhiwuz__sfers:demo python -m pytest -q tests/

FROM python:3.8-slim-bookworm

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    MPLBACKEND=Agg \
    MAKEFLAGS=-j3

# build-essential: pybullet==2.5.5 ships only an sdist for Python 3.8
# libgl1/libglib2.0-0: runtime libraries of opencv-python / opencv-contrib-python
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential libgl1 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

# Versions from requirements.txt, with upper bounds that still support Python 3.8.
# jupyter is left out: the notebooks are not executed by the demo.
RUN pip install \
        "numpy>=1.16.5,<1.25" "scipy>=1.5.0,<1.11" "matplotlib>=2.2.2,<3.8" \
        "pybullet==2.5.5" \
        "pytest==6.2.2" "pytest-timeout==1.4.0" "pytest-forked==1.3.0" "pytest-xdist==2.2.1" \
        "dill>=0.3.3" "lark==0.11.1" \
        "opencv-contrib-python>=4.5.1.48,<4.9" "opencv-python>=4.1.1.26,<4.9"

RUN useradd --create-home --uid 1000 sfers
COPY --chown=sfers:sfers . /sfers
WORKDIR /sfers
RUN pip install --no-deps -e .

USER sfers
CMD ["python", "docker/jump_demo.py"]
