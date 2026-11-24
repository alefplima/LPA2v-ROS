#!/bin/bash
# Prints próximos (identificação) do robô (E4, Gazebo Jetty) e do drone (E5, PX4 + Gazebo Harmonic), em sequência.
# Rodar só com os lotes parados (as janelas abrem com interface gráfica e esquentam a CPU).
cd "$(dirname "$0")"
source ../scripts/env.sh
F="libprotobuf|DynamicFactory|^$"
for s in S4_dropout S6_duplo; do
  for m in mean pal2v kf_chi2; do
    echo "== E4 $s $m"; /usr/bin/python3 e4_screenshots.py --method $m --scenario $s 2>&1 | grep -vE "$F"; sleep 3
  done
done
source ../scripts/env.sh px4
for s in S4_dropout S6_duplo; do
  for m in mean pal2v kf_chi2; do
    echo "== E5 $s $m"; /usr/bin/python3 e5_screenshots.py --method $m --scenario $s 2>&1 | grep -vE "$F"; sleep 3
  done
done
echo "fim dos prints"
