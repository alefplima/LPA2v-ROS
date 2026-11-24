#!/usr/bin/env bash
# E5 completo: 6 métodos × 6 cenários × 5 sementes (180 voos de 60 s: ~80 s cada, ~5 h com os refeitos) + análise e auditoria.
# Um voo por vez. Voo com timeout de sensor simulado no log do PX4 é INVALIDO e refeito (até 3 tentativas).
# Recomendado: máquina resfriada (o throttling térmico aumenta os inválidos; ver REPRODUCIBILIDADE.md).
set -e
cd "$(dirname "$0")"
source ../scripts/env.sh px4
/usr/bin/python3 e5_px4.py "$@"
/usr/bin/python3 e5_analysis.py
/usr/bin/python3 e5_audit_failsafe.py
