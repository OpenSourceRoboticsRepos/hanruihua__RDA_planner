"""Tables and verdicts from the JSON lines of run_full.sh. Usage: summary.py <folder>"""
import glob
import json
import os
import sys

import numpy as np

PAPER_OBCA = {2: 0.14, 4: 0.19, 6: 0.27, 8: 0.35, 10: 0.40}
PAPER_RDA = {2: 0.08, 4: 0.11, 6: 0.12, 8: 0.13, 10: 0.14}
PAPER_STOP = {0.02: (0.86, 0.209), 0.2: (0.86, 0.11), 0.5: (0.84, 0.11), 1: (0.84, 0.10), 5: (0.78, 0.10),
              20: (0.77, 0.10)}


def load(folder, pattern):
    return [json.loads(x) for f in sorted(glob.glob(os.path.join(folder, pattern))) for x in open(f)]


def main():
    folder = sys.argv[1]
    verdict = {}

    ex = {d["example"]: d for d in load(folder, "examples.jsonl")
          if d["stack"] == "v1" and not d["fix_heading"]}
    ab = {(d["planner"], d["tag"]): d for d in load(folder, "ablation.jsonl")}
    for k, d in sorted(ex.items()):
        print("example v1.0 %-26s ok %s, clearance %s m" % (k, d["ok"], d["check"]["min_clearance"]))
    for k, d in sorted(ab.items()):
        print("scene M=8 %-16s success %s, %d steps, end %s, clearance %.3f m, %s"
              % ("/".join(k), d["success"], d["steps"], d["end"][:2], d["check"]["min_clearance"], d["error"]))
    if ex and ab:
        verdict["C1"] = all(d["ok"] for d in ex.values()) and ab["rda", "reg"]["success"] and ab["obca", "reg"]["success"]
        verdict["C4"] = (ab["rda", "reg"]["success"] and ab["obca", "reg"]["success"]
                         and not ab["rda", "fixed"]["success"] and not ab["obca", "fixed"]["success"])
        print("negative control flagged: %s" % ab["rda", "blind"]["check"]["collision"])

    sweep = load(folder, "sweep.jsonl")
    if sweep:
        get = {(d["tag"], d["n_obs"], d["planner"], d["procs"]): d for d in sweep}
        reps = sorted({d["tag"] for d in sweep})
        sizes = sorted({d["n_obs"] for d in sweep})
        c2, c3 = [], []
        print("rep  M  RDA wall  OBCA wall  ratio (paper)  RDA 1 proc | ECOS only: RDA  OBCA  ratio | load")
        for r in reps:
            ratio, rda, obca = {}, {}, {}
            for m in sizes:
                a, b, c = get[r, m, "rda", 4], get[r, m, "obca", 1], get[r, m, "rda", 1]
                rda[m], obca[m] = a["wall_mean"], b["wall_mean"]
                ratio[m] = obca[m] / rda[m]
                print("%s %2d  %.4f    %.4f     %4.1f  (%.1f)     %.4f     | %.4f %.4f %.2f | %s"
                      % (r, m, rda[m], obca[m], ratio[m], PAPER_OBCA[m] / PAPER_RDA[m], c["wall_mean"],
                         c["solver_mean"], b["solver_mean"], b["solver_mean"] / c["solver_mean"], b["load"]))
                if m == 8:
                    c2.append(ratio[m] >= 2 and b["solver_mean"] > c["solver_mean"])
            print("%s growth M=2 to 10: OBCA %.2f (paper 2.86), RDA %.2f (paper 1.75)"
                  % (r, obca[10] / obca[2], rda[10] / rda[2]))
            c3.append(obca[10] / obca[2] >= 2 and rda[10] / rda[2] <= 2.2 and ratio[10] > ratio[2]
                      and min(ratio.values()) > 1)
        verdict["C2"], verdict["C3"] = all(c2), all(c3)

    stop = load(folder, "stopping_*.jsonl")
    if stop:
        rate, cost = {}, {}
        for t in sorted({d["threshold"] for d in stop}):
            q = [d for d in stop if d["threshold"] == t]
            rate[t] = np.mean([d["success"] for d in q])
            cost[t] = np.mean([d["wall_mean"] for d in q if d["wall_mean"]])
            print("stop %5g: %d trials, success %.2f (paper %.2f), %.4f s (paper %.3f), collisions %d, other %d"
                  % (t, len(q), rate[t], PAPER_STOP[t][0], cost[t], PAPER_STOP[t][1],
                     sum(d["check"]["collision"] for d in q),
                     sum(not d["success"] and not d["check"]["collision"] for d in q)))
        verdict["C5"] = bool(abs(rate[0.2] - 0.86) <= 0.12 + 1e-9 and rate[20] <= rate[0.2] + 0.04 + 1e-9
                             and cost[0.02] >= 1.4 * cost[0.2])
    for k, v in sorted(verdict.items()):
        print("%s: %s" % (k, "PASS" if v else "FAIL"))
    print("[full] RESULT: %s" % ("PASS" if len(verdict) == 5 and all(verdict.values()) else "FAIL"))


if __name__ == "__main__":
    main()
