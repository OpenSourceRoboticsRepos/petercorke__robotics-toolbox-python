# CLAUDE.md

## What this is

Robotics Toolbox for Python (RTB), the code for Corke & Haviland, "Not your
grandmother's toolbox -- the Robotics Toolbox reinvented for Python", ICRA 2021.
A pure-Python library (with optional nanobind C++ accelerators) for serial-link
manipulator kinematics/dynamics (DH, ETS, URDF models), differential kinematics
(Jacobian, Hessian, manipulability), numerical/analytic IK, trajectories,
collision checking (coal), mobile-robot planning/localisation, and visualisation
backends (Matplotlib, Swift web visualiser). See also `AGENTS.md` (upstream
agent notes; read it before changing upstream code).

## Build

- Python >= 3.11. Build backend: scikit-build-core + nanobind (`CMakeLists.txt`)
  compiles `_fknm_c` (ETS FK/Jacobian/Hessian/IK, `src/roboticstoolbox/ets/`)
  and `_frne_c` (recursive Newton-Euler, `src/roboticstoolbox/robot/cpp-extensions/`).
  Both have pure-Python fallbacks (`RTB_PURE_WHEEL=1` builds without them).
- `pip install ./rtb-data` (meshes, URDFs, maps), then `pip install ".[collision,qp]"`.
  Extras: `swift`, `qp`, `collision`, `ik` (SymPy), `tool`, `blocks` (bdsim), `dev`.

## Run

- Paper examples: `examples/icra2021.py` (Sections III-V; last block launches Swift,
  which needs a browser).
- Benchmarks: `examples/benchmark_ik.py`, `benchmark_rne.py`, `benchmark_mobile.py`.
- Tests: `pytest tests --ignore=tests/test_blocks.py` (Makefile `make test`);
  `tests/conftest.py` forces the Agg backend.

## Architecture

- `src/roboticstoolbox/ets/`: elementary transform sequences `ET`, `ETS`, `ETS2`
  and the `fknm.py` facade over the C extension.
- `src/roboticstoolbox/robot/`: `Robot`/`BaseRobot` (ETS-based), `DHRobot`, `PoERobot`,
  `Link`, `IK.py` (ikine_LM/GN/NR/QP Python solvers; C `ik_XX` on ETS), `Dynamics.py`, `frne.py`.
- `src/roboticstoolbox/models/`: `DH`, `ETS`, `URDF` robot models (Puma560, Panda, ...).
- `src/roboticstoolbox/tools/`: trajectories (`jtraj`, `ctraj`, ...), URDF parser, plotting.
- `src/roboticstoolbox/mobile/`: vehicle models, planners (Bug2, DT, D*, PRM, RRT, lattice), EKF/PF.
- `src/roboticstoolbox/backends/`: PyPlot, PyPlot2, Swift.
- `rtb-data/`: separate data package (`rtbdata`).

## Docker (replication)

Files added for the replication (untracked): `Dockerfile`, `docker/run_demo.sh`,
`docker/icra2021_demo.py`, this `CLAUDE.md`.

```
docker build --progress=plain -t osrr/petercorke__robotics-toolbox-python:demo .
docker run --rm --name osrr_rtb -e NVIDIA_VISIBLE_DEVICES=void osrr/petercorke__robotics-toolbox-python:demo
```

The demo (CPU only, ~1-2 min) runs `examples/icra2021.py` headless (stopping before
Swift), checks the paper's numerical results (IK round trips, analytic IK, Jacobian
rank, Hessian vs. finite differences, rne/accel consistency, collision checking),
times C-accelerated fkine/jacob0/hessian0 and ik_LM/GN/NR on the Panda, runs a pytest
subset, and prints `[demo] RESULT: PASS|FAIL`. Swift (browser) is not exercised.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/petercorke__robotics-toolbox-python:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/petercorke__robotics-toolbox-python:demo osrr/petercorke__robotics-toolbox-python:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
