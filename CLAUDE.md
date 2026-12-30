# CLAUDE.md

## What this is

RDA planner (Han et al., "RDA: An Accelerated Collision Free Motion Planner for Autonomous Navigation in Cluttered
Environments", RA-L 2023, arXiv 2210.00192). An MPC for car-like, differential and omnidirectional robots with
convex-shape collision constraints. The dual (OBCA) form of the constraints is split by ADMM into one small convex
problem for the trajectory and one per obstacle, which can be solved in parallel. Pure Python: CVXPY with ECOS.

## Layout

- `RDA_planner/mpc.py` - class `MPC`: reference path handling, prediction, `control(state, ref_speed, obstacles)`.
- `RDA_planner/rda_solver.py` - class `RDA_solver`: `su_prob_solve` (states, controls, safety distance),
  `LamMuZ_prob_solve` (duals per obstacle, `process_num` workers), `update_xi`, `update_zeta`.
- `example/` - ir-sim scenes: `path_track`, `corridor`, `reverse`, `lidar_nav`, `dynamic_obs`; car, `_diff`, `_omni`.

## Versions

- Tag `v1.0` (4 Feb 2023) is the paper's version; it needs `ir_sim==1.1.7`. Its API differs (obstacles in the constructor).
- Branch `dev_lobca` has the linearised OBCA baseline (`opt_solver_lobca.py`, `MPC(..., lobca=True)`); works with ir-sim 2.2.6.
- `main` was last adapted to ir-sim 2.4.0.
- Branch `dev_acce` holds the penalty as written in the paper (`accelerated=False` here); the default is one-sided (`cp.neg`).

## Docker (replication)

- `Dockerfile`: `python:3.9-slim`, three virtual environments (`/opt/v1`, `/opt/lobca`, `/opt/head`), CPU only.
- `docker/run_demo.sh` (default command): Fig. 3 scene with v1.0, time against OBCA, negative control.
- `docker/run_full.sh`: `examples.sh`, `ablation.sh` (Fig. 3e-h), `sweep.sh` (Fig. 5), `stopping.sh` (Fig. 10), `summary.py`.
- `docker/rda_eval.py` runs one planner in one scene; `docker/checker.py` checks footprint clearance and dynamics
  without ir-sim; `docker/run_example.py` runs a released script unmodified and checks it.
- `docker/heading_fix.py`: diagnostic variant only.
