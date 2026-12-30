#!/bin/bash
# Released example scripts, unmodified: v1.0 with ir_sim 1.1.7, this checkout with ir-sim 2.4.0.
export RDA_OUT=${RDA_OUT:-$(mktemp -d)}
for s in path_track corridor reverse; do
  timeout 300 /opt/v1/bin/python docker/run_example.py v1 "$s/$s.py" 2>&1 | grep '^{'
done
for s in path_track/path_track corridor/corridor reverse/reverse lidar_nav/lidar_path_track dynamic_obs/dynamic_obs; do
  timeout 400 /opt/head/bin/python docker/run_example.py head "$s.py" 2>&1 | grep '^{'
done
