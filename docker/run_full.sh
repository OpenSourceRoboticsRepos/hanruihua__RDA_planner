#!/bin/bash
# All experiments of the replication log, about 2 h on 2 CPUs. Results in $RDA_OUT (JSON lines).
export RDA_OUT=${RDA_OUT:-$(mktemp -d)}
bash docker/examples.sh
bash docker/ablation.sh
bash docker/sweep.sh 2
bash docker/stopping.sh
/opt/v1/bin/python docker/summary.py "$RDA_OUT"
