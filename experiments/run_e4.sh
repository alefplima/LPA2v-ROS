#!/usr/bin/env bash
# E4 completo: 6 métodos × 6 cenários × 10 sementes (360 rodadas de 90 s em rtf 2,5: ~1 min cada, ~6 h) + análise.
# Retoma de onde parou (pula rodadas cujo CSV já existe). Argumentos extras vão para e4_gazebo.py.
set -e
cd "$(dirname "$0")"
source ../scripts/env.sh
/usr/bin/python3 e4_gazebo.py "$@"
/usr/bin/python3 e4_analysis.py
