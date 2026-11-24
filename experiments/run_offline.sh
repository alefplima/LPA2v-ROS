#!/usr/bin/env bash
# E1 (custo), E2 (fusão offline, 30 sementes) e E3 (altitude 1-DOF, 30 sementes): sem ROS, minutos.
set -e
cd "$(dirname "$0")"
python3 e1_benchmark.py && python3 e2_fusion.py && python3 e3_altitude.py
