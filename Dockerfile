# RDA planner (Han et al., RA-L 2023): the paper's numerical simulations in ir-sim, headless, CPU only.
#
#   docker build -t rda_planner:demo .
#   docker run --rm --cpus=2 rda_planner:demo                 # short demo, 5 to 10 min
#   docker run --rm --cpus=2 -v "$PWD/out:/out" -e RDA_OUT=/out rda_planner:demo bash docker/run_full.sh
#
# Three environments, because the code and the simulator changed after the paper:
#   /opt/v1     tag v1.0 (Feb 2023, the paper's version) with ir_sim 1.1.7, as its setup.py asks
#   /opt/lobca  branch dev_lobca (linearised OBCA, the paper's baseline) with ir-sim 2.2.6
#   /opt/head   this checkout with ir-sim 2.4.0, the version it was last adapted to
# Solver: ECOS (free). No GPU.
FROM python:3.9-slim-bookworm

RUN apt-get update && apt-get install -y --no-install-recommends git libgl1 libglib2.0-0 libtk8.6 \
    && rm -rf /var/lib/apt/lists/*

ENV PIP_NO_CACHE_DIR=1 PIP_DISABLE_PIP_VERSION_CHECK=1
ARG RDA_V1=bc1d5ae
ARG RDA_LOBCA=468155f
ARG GCT=e833a05

RUN git clone -q https://github.com/hanruihua/RDA_planner /opt/src/v1 \
    && git -C /opt/src/v1 checkout -q ${RDA_V1} \
    && git clone -q -b dev_lobca https://github.com/hanruihua/RDA_planner /opt/src/lobca \
    && git -C /opt/src/lobca checkout -q ${RDA_LOBCA} \
    && git clone -q https://github.com/hanruihua/GenerateCurveTool /opt/src/gct \
    && git -C /opt/src/gct checkout -q ${GCT}

# Paper era (Jan-Feb 2023). pynput (keyboard control) is installed without its
# dependencies: evdev needs kernel headers, and the dummy backend below does not use it
RUN python -m venv /opt/v1 && /opt/v1/bin/pip install \
      numpy==1.24.1 scipy==1.10.0 cvxpy==1.3.0 ecos==2.0.12 osqp==0.6.2.post8 scs==3.2.2 \
      matplotlib==3.6.3 pathos==0.3.0 six==1.16.0 imageio==2.25.0 pyyaml==6.0.1 \
      shapely==2.0.1 setuptools==64.0.2 \
    && /opt/v1/bin/pip install --no-deps ir_sim==1.1.7 pynput==1.7.6

# Later branches (cvxpy pinned by their setup.py)
RUN for e in lobca head; do python -m venv /opt/$e && /opt/$e/bin/pip install \
      numpy==1.26.4 cvxpy==1.5.2 ecos==2.0.14 pathos==0.3.2 matplotlib==3.9.2 gctl==1.2 \
      opencv-python-headless==4.10.0.84 imageio==2.36.0 scikit-learn==1.5.2 scikit-image==0.24.0 \
      shapely==2.0.6 six==1.16.0 pyyaml==6.0.2 loguru==0.7.2 tabulate==0.9.0 \
      && /opt/$e/bin/pip install --no-deps pynput==1.7.7 || exit 1; done \
    && /opt/lobca/bin/pip install --no-deps ir-sim==2.2.6 \
    && /opt/head/bin/pip install --no-deps ir-sim==2.4.0

# These ir-sim versions force the Tk window backend; keep them headless
RUN grep -rl 'TkAgg' /opt/lobca/lib/python3.9/site-packages/irsim /opt/head/lib/python3.9/site-packages/irsim \
      --include='*.py' | xargs sed -i 's/TkAgg/Agg/'

RUN useradd -m demo
COPY . /opt/src/head
WORKDIR /opt/src/head
ENV MPLBACKEND=Agg PYNPUT_BACKEND=dummy PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 \
    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
USER demo
CMD ["bash", "docker/run_demo.sh"]
