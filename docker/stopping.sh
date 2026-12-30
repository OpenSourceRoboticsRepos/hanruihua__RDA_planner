#!/bin/bash
# Fig. 10: 50 trials with 8 random circles for each stopping value; two workers, one process each.
# Both workers take the values in turn, so that the load of the host acts on all of them alike.
OUT=${RDA_OUT:-$(mktemp -d)}
part() {
  for ((s = $1; s < $2; s += 5)); do
    for t in 0.2 20 0.02 1 0.5 5; do
      timeout 1500 /opt/v1/bin/python docker/rda_eval.py --stack v1 --procs 1 --threshold $t --seeds "$s:$((s + 5))" \
        --traj "$OUT/traj" --out "$OUT/stopping_$1.jsonl" 2>&1 | grep '^{' | cut -c1-260
    done
  done
}
part 0 25 &
part 25 50 &
wait
