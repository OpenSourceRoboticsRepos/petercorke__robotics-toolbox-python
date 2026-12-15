# CLAUDE.md

## What this is

Robotics Toolbox for Python (RTB). In this checkout it is replicated for
Haviland, Suenderhauf and Corke, "A Holistic Approach to Reactive Mobile
Manipulation", RA-L 2022 (DOI 10.1109/LRA.2022.3146554, project page
jhavl.github.io/holistic). The paper's holistic motion controller (a QP that
extends NEO to mobile manipulators: base + arm velocities, slack, joint-limit
velocity dampers, arm-manipulability maximisation, base-orientation cost
`-k_eps * theta_eps`) is shipped as `examples/holistic_mm_non_holonomic.py`
(Frankie: Omron base + Panda) and `examples/holistic_mm_omni.py` (Omni-Frankie:
Ridgeback base + Panda). The rest of the repository is the general toolbox
(kinematics, dynamics, IK, trajectories, mobile robotics, visualisation). See
also `AGENTS.md` (upstream agent notes) before changing upstream code.

## Build

- Python >= 3.11. scikit-build-core + nanobind (`CMakeLists.txt`) compile
  `_fknm_c` (ETS FK/Jacobian/Hessian/IK) and `_frne_c` (RNE dynamics).
- `pip install ./rtb-data` (meshes, xacros incl. `qut_frankie_description`),
  then `pip install ".[qp]"` (qpsolvers + quadprog, needed by the controller).
  Other extras: `swift` (browser visualiser), `collision`, `ik`, `blocks`, `dev`.

## Run

- Paper examples: `examples/holistic_mm_non_holonomic.py`,
  `examples/holistic_mm_omni.py`, and NEO (`examples/neo.py`); all three
  launch the Swift browser visualiser.
- `examples/holistic_mm_non_holonomic.py` is broken at this commit:
  `rtb.models.Frankie()` is now a plain Panda with no mobile base
  (`examples/README.md` says so). The mobile model can be rebuilt from
  `rtbdata/xacro/qut_frankie_description/robots/frankie_arm_hand.urdf.xacro`
  (2 virtual base joints: Rz then tx), as `docker/holistic_demo.py` does.
- Tests: `pytest tests --ignore=tests/test_blocks.py`.

## Architecture

- `src/roboticstoolbox/robot/Robot.py`: `jacobe`, `jacobm` (manipulability
  Jacobian), `joint_velocity_damper` used by the controller.
- `src/roboticstoolbox/tools/p_servo.py`: `p_servo` (position-based servoing, eq. 17).
- `src/roboticstoolbox/models/URDF/Frankie.py`, `FrankieOmni.py`: robot models.
- `src/roboticstoolbox/ets/`: ETS kinematics and the C facade `fknm.py`.
- `rtb-data/`: separate data package (`rtbdata`).

## Docker (replication)

Files added for the replication (untracked): `Dockerfile`,
`docker/holistic_demo.py`, this `CLAUDE.md`.

```
docker build --progress=plain -t osrr/petercorke__robotics-toolbox-python:demo .
docker run --rm --cpus=3 --name osrr_rtb -e NVIDIA_VISIBLE_DEVICES=void \
    osrr/petercorke__robotics-toolbox-python:demo
# full paper protocol (1000 random tasks per configuration, ~15 min on 3 CPUs):
docker run --rm --cpus=3 --name osrr_rtb -e NVIDIA_VISIBLE_DEVICES=void -e NTASKS=1000 \
    osrr/petercorke__robotics-toolbox-python:demo
```

`docker/holistic_demo.py` runs the examples' controller headless (Euler
integration at dt = 0.025 s instead of Swift): Experiment 1 (goals 4 m in
front / right / behind, moving goal; time to converge vs. the paper's 5.42 /
6.17 / 6.17 / 13.12 s) and Experiment 2 (random reachable goals within 4 m:
failures for Frankie and Omni-Frankie, `k_eps` sweep, manipulability-cost
variants), writes `results.json` to `$DEMO_OUT` (or a temporary directory)
and prints `[demo] RESULT: PASS|FAIL`. Not reproduced: the OMPL/RRTConnect
planning baseline, the real-robot pick-and-place (Experiment 3, needs the
robot and GG-CNN), Swift visualisation. CPU only; runs as a non-root user.
