"""E5 - auditoria dos avisos de failsafe do PX4 nos voos válidos (results/e5_runs/logs).

O critério de integridade do lote (e5_px4.py, SIM_ARTIFACTS) marca INVALIDO só os timeouts de sensor
simulado (Accel/Gyro/Baro/Mag #0 fail). Depois do lote, apareceu um segundo artefato do simulador,
"Preflight Fail: Battery unhealthy" -> "Failsafe activated". O critério do lote NÃO foi alterado, para que o
código continue sendo o que gerou os dados publicados; este script audita, voo a voo, se o aviso mudou o voo.

Para cada voo válido (diretório sem ".anterior") com o aviso, informa:
  instante do aviso após armar [s], trocas de modo de failsafe, pousos e desarmes.
Saída: results/e5_auditoria_failsafe.md
Uso: python3 e5_audit_failsafe.py      (precisa dos logs do lote, publicados no pacote de dados do Zenodo)
"""
import glob
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.join(HERE, "results", "e5_runs", "logs")
OUT = os.path.join(HERE, "results", "e5_auditoria_failsafe.md")
PAT = re.compile(r"Battery unhealthy|Failsafe activated|Attitude failure")


def stamp(line):
    try:
        return float(line.split()[0])
    except (IndexError, ValueError):
        return None


def audit(run_dir):
    logs = sorted(glob.glob(os.path.join(run_dir, "**", "launch.log"), recursive=True), key=os.path.getmtime)
    if not logs:
        return None
    lines = open(logs[-1], errors="replace").read().splitlines()
    armed = next((stamp(l) for l in lines if "Armed by external" in l), None)
    hits = [l for l in lines if PAT.search(l)]
    if not hits:
        return None
    t0 = stamp(hits[0])
    reason = re.sub(r"^.*(WARN|INFO)\s+\[[^\]]+\]\s*", "", hits[0]).strip()
    modes = sorted({m.strip() for l in lines for m in re.findall(r"Failsafe: ([^\t]+)", l)})
    return {"after_arm": None if armed is None or t0 is None else t0 - armed, "reason": reason,
            "modes": modes, "landings": sum("Landing detected" in l for l in lines),
            "disarms": sum("Disarmed" in l for l in lines)}


def main():
    rows = []
    for d in sorted(os.listdir(LOGS)):
        if ".anterior" in d or not os.path.isdir(os.path.join(LOGS, d)):
            continue
        r = audit(os.path.join(LOGS, d))
        if r:
            rows.append((d, r))
    with open(OUT, "w") as f:
        f.write("# E5 - auditoria de failsafe nos voos válidos\n\n")
        f.write(f"Voos válidos com aviso: {len(rows)}\n\n")
        f.write("| voo | aviso após armar [s] | 1º aviso | modos de failsafe | pousos | desarmes |\n")
        f.write("| --- | --- | --- | --- | --- | --- |\n")
        for d, r in rows:
            t = "?" if r["after_arm"] is None else f"{r['after_arm']:.0f}"
            f.write(f"| {d} | {t} | {r['reason']} | {', '.join(r['modes']) or '—'} | {r['landings']} | "
                    f"{r['disarms']} |\n")
        f.write("\nSem troca de modo, pouso nem desarme = o aviso não alterou o voo. Com efeito, conferir na "
                "série de altura (CSV do voo) se o toque no chão veio antes do aviso.\n")
    print(OUT)
    for d, r in rows:
        print(d, r)


if __name__ == "__main__":
    main()
