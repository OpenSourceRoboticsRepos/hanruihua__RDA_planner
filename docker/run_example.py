"""Run one released example script unmodified and check its trajectory independently.

    /opt/v1/bin/python   docker/run_example.py v1   path_track/path_track.py
    /opt/head/bin/python docker/run_example.py head corridor/corridor.py
"""
import contextlib
import io
import json
import os
import runpy
import sys
import time
import warnings

import numpy as np

warnings.filterwarnings("ignore")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import checker  # noqa: E402


def snapshot(env):
    out = []
    get = getattr(env, "get_obstacle_info_list", None) or env.get_obstacle_list  # renamed in ir-sim 2.3.4
    for o in get():
        if hasattr(o, "radius") and o.cone_type == "norm2":
            out.append({"type": "circle", "center": np.squeeze(o.center)[:2].tolist(), "radius": float(o.radius)})
        else:
            v = np.array(o.vertex if hasattr(o, "vertex") else o.vertices, float)[:2].T
            out.append({"type": "polygon", "vertex": v[:-1].tolist() if np.allclose(v[0], v[-1]) else v.tolist()})
    return out


def main():
    stack, script = sys.argv[1:3]
    root = {"v1": "/opt/src/v1", "head": "/opt/src/head", "lobca": "/opt/src/lobca"}[stack]
    sys.path[:0] = [root] + (["/opt/src/gct"] if stack == "v1" else [])
    if stack == "v1":
        from ir_sim.env import EnvBase
    else:
        from irsim.env import EnvBase
    import RDA_planner.mpc as mpc

    fixed = os.environ.get("RDA_FIX_HEADING") == "1"
    if fixed:
        import heading_fix
        heading_fix.apply(mpc.RDA_solver)
        defaults = mpc.MPC.__init__

        def one_process(self, *a, **k):
            defaults(self, *a, **dict(k, process_num=1))
        mpc.MPC.__init__ = one_process

    rec = {"states": [], "vels": [], "obs": [], "wall": [], "arrive": False, "env_collision": False, "env_arrive": False, "path": None}
    step, control = EnvBase.step, mpc.MPC.control

    def my_step(self, *a, **k):
        if not rec["states"]:
            rec["states"].append(np.squeeze(self.robot.state)[:3].tolist())
            rec["obs"].append(snapshot(self))
        r = step(self, *a, **k)
        rec["states"].append(np.squeeze(self.robot.state)[:3].tolist())
        rec["vels"].append(np.squeeze(self.robot.vel if stack == "v1" else self.robot._velocity)[:2].tolist())
        rec["obs"].append(snapshot(self))
        rec["env_arrive"] |= bool(self.robot.arrive_flag)
        rec["env_collision"] |= bool(self.robot.collision_flag)
        return r

    def my_control(self, *a, **k):
        t0 = time.perf_counter()
        r = control(self, *a, **k)
        rec["wall"].append(time.perf_counter() - t0)
        rec["arrive"] = bool(r[1]["arrive"])
        rec["path"] = np.array([np.squeeze(p)[:2] for p in self.ref_path], float)
        return r

    EnvBase.step, mpc.MPC.control = my_step, my_control
    path = os.path.join(root, "example", script)
    sys.argv = [path]
    sys.path.insert(0, os.path.dirname(path))
    log, error = io.StringIO(), None
    with contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
        try:
            runpy.run_path(path, run_name="__main__")
        except Exception as e:
            error = type(e).__name__ + ": " + str(e)[:200]
    out = {"example": script, "stack": stack, "fix_heading": fixed, "arrive": rec["arrive"], "env_arrive": rec["env_arrive"],
           "steps": len(rec["vels"]), "error": error,
           "env_collision": rec["env_collision"], "end": rec["states"][-1] if rec["states"] else None}
    if rec["vels"]:
        chk = checker.check(rec["states"], rec["vels"], [])
        clear = [min(checker.distance(s, o) for o in ob) for s, ob in zip(rec["states"], rec["obs"]) if ob]
        chk["min_clearance"] = round(float(min(clear)), 4) if clear else None
        chk["collision"] = bool(clear and min(clear) <= 0)
        k = int(np.argmin(clear)) if clear else 0
        chk["at"] = [round(q, 2) for q in rec["states"][k][:2]]
        out["check"] = chk
        out["goal_error"] = round(float(np.linalg.norm(np.array(rec["states"][-1][:2]) - rec["path"][-1])), 3)
        out["wall_mean"] = round(float(np.mean(rec["wall"][1:])), 4)
        out["n_obs"] = len(rec["obs"][0])
        out["ok"] = bool((rec["arrive"] or rec["env_arrive"]) and not chk["collision"] and out["goal_error"] < 1.0)
    else:
        out["ok"] = False
        out["log"] = log.getvalue()[-800:]
    line = json.dumps(out)
    print(line, flush=True)
    folder = os.environ.get("RDA_OUT")
    if folder:
        with open(os.path.join(folder, "examples.jsonl"), "a") as f:
            f.write(line + "\n")
        with open(os.path.join(folder, "example_%s%s_%s.json" % (stack, "_fix" if fixed else "", os.path.basename(script)[:-3])), "w") as f:
            json.dump({k: rec[k] for k in ("states", "vels", "obs", "wall")}, f)
    sys.stdout.flush()
    os._exit(0)  # the planner never closes its process pool


if __name__ == "__main__":
    main()
