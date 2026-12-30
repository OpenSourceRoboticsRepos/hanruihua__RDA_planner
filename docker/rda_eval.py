"""Closed-loop runs of RDA and linearised OBCA in the paper's scene, one JSON line per run.

Run with the Python of the wanted stack: /opt/v1 (tag v1.0, ir_sim 1.1.7) or
/opt/lobca (branch dev_lobca, ir-sim 2.2.6). See --help.
"""
import argparse
import contextlib
import copy
import io
import json
import os
import sys
import tempfile
import time
import warnings
from collections import namedtuple
from types import SimpleNamespace

import numpy as np
import yaml

warnings.filterwarnings("ignore")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import checker  # noqa: E402

V1 = "/opt/src/v1"
LOBCA = "/opt/src/lobca"
START = [10, 40, 1.57]
# Fig. 3 of the paper = the first seven circles of path_track.yaml (v1.0) and its rectangle
CIRCLES = [[20, 34, 1.5], [31, 38, 1], [10, 20, 1], [41, 25, 1], [20, 13, 1], [16, 26, 1],
           [10, 24, 1], [18, 20, 1], [16, 26, 1], [19, 26, 1]]
RECT = [[31, 24], [33, 24], [33, 28], [31, 28]]

SOLVER_TIME = [0.0]
PROFILE = {"su": [], "dual": []}


def scene(number):
    obs = [{"type": "polygon", "vertex": RECT}] if number > 0 else []
    return obs + [{"type": "circle", "center": c[:2], "radius": c[2]}
                  for c in CIRCLES[:max(number - 1, 0)]]


def random_scene(number, seed, start, goal, radius=1.0, spacing=1.0, margin=1.0):
    """Uniform circles in the 42 m world of the example; min spacing 1 m between
    centres (default of ir_sim), start and goal footprints kept free by a margin of 1 m."""
    rng = np.random.RandomState(seed)
    out = []
    while len(out) < number:
        c = rng.uniform([5, 5], [47, 47])
        o = {"type": "circle", "center": c.tolist(), "radius": radius}
        if any(np.linalg.norm(c - np.array(p["center"])) < spacing for p in out):
            continue
        if checker.distance(start, o) < margin or checker.distance(goal, o) < margin:
            continue
        out.append(o)
    return out


def world_yaml(stack, obstacles):
    circles = [o for o in obstacles if o["type"] == "circle"]
    polys = [o for o in obstacles if o["type"] == "polygon"]
    world = {"height": 42, "width": 42, "step_time": 0.1, "sample_time": 0.1, "offset": [5, 5]}
    if stack == "v1":
        data = {"world": world, "robots": {
            "type": "robot_acker", "number": 1, "state": START + [0], "shape": [4.6, 1.6, 3, 1.6],
            "goal": [40, 40, 0], "vel_type": "steer", "vel_min": [-8, -1], "vel_max": [8, 1],
            "psi_limit": 1, "arrive_mode": "state"}, "obstacles": []}
        if polys:
            data["obstacles"].append({"type": "obstacle_polygon", "number": len(polys), "distribute": {
                "mode": "manual", "states": [[0, 0, 0]] * len(polys), "shapes": [o["vertex"] for o in polys]}})
        if circles:
            data["obstacles"].append({"type": "obstacle_circle", "number": len(circles), "distribute": {
                "mode": "manual", "states": [o["center"] for o in circles],
                "shapes": [o["radius"] for o in circles]}})
    else:
        world.update(collision_mode="stop", control_mode="auto")
        data = {"world": world, "robot": [{
            "kinematics": {"name": "acker"},
            "shape": {"name": "rectangle", "length": 4.6, "width": 1.6, "wheelbase": 3},
            "state": START, "goal": [40, 40, 0], "vel_min": [-8, -1], "vel_max": [8, 1],
            "goal_threshold": 0.3}], "obstacle": []}
        for o in circles:
            data["obstacle"].append({"number": 1, "distribution": {"name": "manual"}, "state": o["center"],
                                     "shape": {"name": "circle", "radius": o["radius"]}})
        for o in polys:
            data["obstacle"].append({"number": 1, "distribution": {"name": "manual"}, "state": [0, 0, 0],
                                     "shape": {"name": "polygon", "vertices": o["vertex"]}})
    f = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False)
    yaml.safe_dump(data, f)
    f.close()
    return f.name


def count_solver_time():
    import cvxpy as cp
    solve = cp.Problem.solve

    def timed(self, *a, **k):
        r = solve(self, *a, **k)
        SOLVER_TIME[0] += self.solver_stats.solve_time or 0.0
        return r
    cp.Problem.solve = timed


def profile(solver_class):
    """Wall time of each subproblem in one process: what ideal workers would need."""
    for name, key in (("su_prob_solve", "su"), ("solve_direct", "dual")):
        def timed(self, *a, _f=getattr(solver_class, name), _k=key):
            t0 = time.perf_counter()
            r = _f(self, *a)
            PROFILE[_k].append(time.perf_counter() - t0)
            return r
        setattr(solver_class, name, timed)


def fix_heading(a):
    if a.profile:
        from RDA_planner.rda_solver import RDA_solver
        profile(RDA_solver)
    if a.fix_heading:
        import heading_fix
        from RDA_planner.rda_solver import RDA_solver
        if not getattr(RDA_solver, "fixed", False):
            heading_fix.apply(RDA_solver)
            RDA_solver.fixed = True


def build(a, obstacles, planner_sees=True):
    seen = obstacles if planner_sees else []
    path = world_yaml(a.stack, obstacles)
    sd = {"max_sd": a.max_sd, "min_sd": a.min_sd}
    if a.stack == "v1":
        sys.path.insert(0, V1)
        sys.path.insert(0, "/opt/src/gct")
        from ir_sim.env import EnvBase
        from RDA_planner.mpc import MPC
        fix_heading(a)
        env = EnvBase(path, save_ani=False, display=False, full=False, disable_all_plot=True)
        car = namedtuple("car", "G h cone_type wheelbase max_speed max_acce")
        info = env.get_robot_info()
        car = car(info.G, info.h, info.cone_type, info.shape[2], [10, 1], [10, 0.5])
        ref = list(np.load(V1 + "/example/path_track/path_track_ref.npy", allow_pickle=True))
        obs = env.get_obstacle_list() if planner_sees else []
        kw = {"iter_threshold": a.threshold} if a.threshold is not None else {}
        mpc = MPC(car, obs if a.planner == "rda" else [], ref, sample_time=env.step_time, iter_num=a.iters,
                  process_num=a.procs, slack_gain=a.slack, **sd, **kw)
        ck = {}
        if a.planner == "obca":
            sys.path.insert(1, LOBCA + "/RDA_planner")
            from opt_solver_lobca import opt_solver
            solver = opt_solver(10, car, obs, a.iters, env.step_time, 0.02)
            lob = {"slack_gain": a.slack, **sd}

            def iterative_solve(nom_s, nom_u, refs, speed, **_):
                solver.update_obstecles(obs)  # as in dev_lobca: duals restart from ones
                return solver.iterative_solve(nom_s, nom_u, refs, speed, "lobca", **lob)
            mpc.rda = SimpleNamespace(iterative_solve=iterative_solve)
        return env, ref, lambda: mpc.control(env.robot.state, ref_speed=4, **ck), \
            lambda u: env.step(u, stop=False)
    sys.path.insert(0, LOBCA)
    import irsim
    from RDA_planner.mpc import MPC
    fix_heading(a)
    env = irsim.make(path, save_ani=False, display=False)
    car = namedtuple("car", "G h cone_type wheelbase max_speed max_acce dynamics")
    info = env.get_robot_info()
    car = car(info.G, info.h, info.cone_type, info.wheelbase, [10, 1], [10, 0.5], "acker")
    ref = list(np.load(LOBCA + "/example/path_track/path_track_ref.npy", allow_pickle=True))
    kw = {"iter_threshold": a.threshold} if a.threshold is not None else {}
    kw.update(ro1=300 if a.ro1 is None else a.ro1, accelerated=not a.paper_penalty)
    if a.ro2 is not None:
        kw["ro2"] = a.ro2
    mpc = MPC(car, ref, receding=10, sample_time=env.step_time, process_num=a.procs, iter_num=a.iters,
              obstacle_order=True, max_edge_num=4, max_obs_num=max(len(seen), 1),
              slack_gain=a.slack, lobca=a.planner == "obca", **sd, **kw)
    ck = {"slack_gain": a.slack, **sd} if a.planner == "obca" else {}
    return env, ref, lambda: mpc.control(env.robot.state, 4, env.get_obstacle_list() if planner_sees else [], **ck), \
        env.step


def run(a, obstacles, planner_sees=True, **tag):
    log = io.StringIO()
    with contextlib.redirect_stdout(log):
        env, ref, plan, step = build(a, obstacles, planner_sees)
        ref0 = copy.deepcopy(ref)
        states = [np.squeeze(env.robot.state)[:3].tolist()]
        vels, wall, solver, error, arrive, sim_flag = [], [], [], None, False, False
        load0 = os.getloadavg()[0]
        for _ in range(a.max_steps):
            SOLVER_TIME[0] = 0.0
            t0 = time.perf_counter()
            try:
                u, info = plan()
            except Exception as e:  # solver failure: the run ends here and counts as failed
                error = type(e).__name__ + ": " + str(e)[:120]
                break
            wall.append(time.perf_counter() - t0)
            solver.append(SOLVER_TIME[0])
            arrive = bool(info["arrive"])
            if arrive:
                break
            step(np.array(u, float))
            states.append(np.squeeze(env.robot.state)[:3].tolist())
            used = env.robot.vel if a.stack == "v1" else env.robot._velocity
            vels.append(np.squeeze(used)[:2].tolist())
            flag = getattr(env.robot, "collision_flag", False)
            sim_flag = sim_flag or bool(flag)
            if flag and not a.keep_going:
                break
            if len(states) > 100 and np.ptp(np.array(states[-100:])[:, :2], axis=0).max() < 0.5:
                error = "stuck"
                break
    chk = checker.check(states, vels, obstacles) if vels else {"collision": True}
    goal = np.squeeze(ref0[-1])[:2]
    s = np.array(states)
    refxy = np.array([np.squeeze(p)[:2] for p in ref0])
    dev = [float(np.min(np.hypot(*(refxy - p[:2]).T))) for p in s]
    w = np.array(wall[1:]) if len(wall) > 1 else np.array(wall)  # first step compiles the problems
    out = dict(tag, stack=a.stack, planner=a.planner, n_obs=len(obstacles), iters=a.iters, procs=a.procs,
               threshold=a.threshold, slack=a.slack, sd=[a.min_sd, a.max_sd], fix_heading=a.fix_heading,
               paper_penalty=a.paper_penalty, ro=[a.ro1, a.ro2], spacing=a.spacing, margin=a.margin, arrive=arrive,
               success=bool(arrive and not chk["collision"] and np.linalg.norm(s[-1, :2] - goal) < 1.0),
               steps=len(vels), end=[round(float(q), 2) for q in s[-1]],
               goal_error=round(float(np.linalg.norm(s[-1, :2] - goal)), 3), error=error, sim_collision=sim_flag,
               wall_mean=round(float(w.mean()), 4) if len(w) else None,
               wall_median=round(float(np.median(w)), 4) if len(w) else None,
               wall_p95=round(float(np.percentile(w, 95)), 4) if len(w) else None,
               solver_mean=round(float(np.mean(solver[1:])), 5) if len(solver) > 1 else None,
               dev_mean=round(float(np.mean(dev)), 3), dev_max=round(float(np.max(dev)), 3),
               load=[round(load0, 1), round(os.getloadavg()[0], 1)], check=chk)
    if a.profile:
        n = len(PROFILE["su"])
        dual = np.array(PROFILE["dual"]).reshape(n, -1)[a.iters:]
        out["profile"] = {"iterations_per_step": round(n / len(wall), 2),
                          "su_ms": round(1e3 * float(np.mean(PROFILE["su"][a.iters:])), 2),
                          "dual_sum_ms": round(1e3 * float(dual.sum(axis=1).mean()), 2),
                          "dual_max_ms": round(1e3 * float(dual.max(axis=1).mean()), 2)}
    if a.traj:
        os.makedirs(a.traj, exist_ok=True)
        name = "_".join(str(out[k]) for k in ("stack", "planner", "n_obs", "slack", "threshold", "procs"))
        name += "".join("_%s" % v for v in tag.values())
        with open(os.path.join(a.traj, name + ".json"), "w") as f:
            json.dump({"states": states, "vels": vels, "wall": wall, "solver": solver, "obstacles": obstacles}, f)
        if a.keep_log:
            with open(os.path.join(a.traj, name + ".log"), "w") as f:
                f.write(log.getvalue())
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--stack", choices=["v1", "lobca"], required=True)
    p.add_argument("--planner", choices=["rda", "obca"], default="rda")
    p.add_argument("--obstacles", type=int, default=8)
    p.add_argument("--seeds", help="a:b, random circles instead of the paper's scene")
    p.add_argument("--spacing", type=float, default=1.0, help="random circles: least distance between centres")
    p.add_argument("--margin", type=float, default=1.0, help="random circles: free distance around start and goal")
    p.add_argument("--iters", type=int, default=4)
    p.add_argument("--procs", type=int, default=4)
    p.add_argument("--threshold", type=float)
    p.add_argument("--slack", type=float, default=8)
    p.add_argument("--max-sd", type=float, default=1.0)
    p.add_argument("--min-sd", type=float, default=0.1)
    p.add_argument("--max-steps", type=int, default=800)
    p.add_argument("--blind", action="store_true", help="negative control: the planner is not told the obstacles")
    p.add_argument("--keep-going", action="store_true")
    p.add_argument("--fix-heading", action="store_true", help="diagnostic, see heading_fix.py (needs --procs 1)")
    p.add_argument("--paper-penalty", action="store_true", help="two-sided penalty of the paper (lobca stack only)")
    p.add_argument("--ro1", type=float, help="penalty weight; default: the authors' value (200 in v1.0, 300 here)")
    p.add_argument("--ro2", type=float)
    p.add_argument("--profile", action="store_true", help="time of the subproblems (one run, --procs 1)")
    p.add_argument("--traj")
    p.add_argument("--keep-log", action="store_true")
    p.add_argument("--tag", default="")
    p.add_argument("--out")
    a = p.parse_args()
    count_solver_time()
    jobs = [(scene(a.obstacles), {"tag": a.tag})]
    if a.seeds:
        lo, hi = map(int, a.seeds.split(":"))
        ref = np.load(V1 + "/example/path_track/path_track_ref.npy", allow_pickle=True)
        goal = np.squeeze(ref[-1]).astype(float)
        jobs = [(random_scene(a.obstacles, s, START, goal, spacing=a.spacing, margin=a.margin),
                 {"tag": a.tag, "seed": s}) for s in range(lo, hi)]
    for obstacles, tag in jobs:
        line = json.dumps(run(a, obstacles, not a.blind, **tag))
        print(line, flush=True)
        if a.out:
            with open(a.out, "a") as f:
                f.write(line + "\n")
    sys.stdout.flush()
    os._exit(0)  # the module-level process pool of the planner is never closed


if __name__ == "__main__":
    main()
