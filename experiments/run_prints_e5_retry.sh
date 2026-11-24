#!/bin/bash
# Refaz capturas do E5 até 3 vezes enquanto houver artefato do simulador. Uso: ./run_prints_e5_retry.sh S6_duplo mean pal2v
cd "$(dirname "$0")"
source ../scripts/env.sh px4
s=$1; shift
for m in "$@"; do for k in 1 2 3; do
  echo "== E5 $s $m (tentativa $k)"
  out=$(/usr/bin/python3 e5_screenshots.py --method $m --scenario $s 2>&1 | grep -vE "libprotobuf|DynamicFactory|^$"); echo "$out"
  echo "$out" | grep -q "artefato do simulador: não" && break; sleep 20
done; done
