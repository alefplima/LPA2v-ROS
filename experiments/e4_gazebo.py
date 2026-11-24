"""E4 - lote de rodadas no Gazebo (TurtleBot3, desvio reativo, fusão de sonar + LiDAR + IR com falha no LiDAR).

Uso (python3 do SISTEMA, com /opt/ros/<distro> e ros2_ws/install carregados, sem micromamba no PATH):
  python3 e4_gazebo.py                 # lote completo (retoma: pula rodadas cujo CSV já existe)
  python3 e4_gazebo.py --seeds 0 1     # subconjunto

Cada rodada: ros2 launch lpa2v_sim e4.launch.py (headless, rtf fixo) -> results/e4_runs/<cenário>/<método>_s<semente>.csv
O launch é encerrado com SIGKILL no grupo de processos assim que o CSV aparece (o parameter_bridge do
ros_gz dá segfault com SIGINT e o Ubuntu abriria um aviso do apport por rodada).
Análise: e4_analysis.py
"""
import argparse
import os
import signal
import subprocess
import sys
import time
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(HERE, "results", "e4_runs")
METHODS = ["pal2v", "mean", "median", "ivw", "paraextrctr", "kf_chi2"]
SCENARIOS = ["S0_nominal", "S1_travado", "S2_picos", "S3_deriva", "S4_dropout", "S6_duplo"]


def _lock(path):
    """Trava atômica por rodada (vários trabalhadores em paralelo). Trava de processo morto é retomada."""
    for _ in range(2):
        try:
            fd = os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
            os.write(fd, str(os.getpid()).encode())
            os.close(fd)
            return True
        except FileExistsError:
            try:
                pid = int(open(path).read().strip() or 0)
                os.kill(pid, 0)
                return False                  # outro trabalhador vivo está com esta rodada
            except (ValueError, ProcessLookupError, FileNotFoundError):
                try:
                    os.remove(path)           # trava órfã
                except FileNotFoundError:
                    pass
    return False


def _robot_moved(path):
    """Alguma amostra com velocidade linear comandada != 0 (senão o avoid_controller nunca publicou)."""
    import csv
    return any(float(r["v"]) != 0.0 for r in csv.DictReader(open(path)))


def run_one(method, scen, seed, a, log):
    out = os.path.join(RUNS, scen, f"{method}_s{seed}.csv")
    if os.path.exists(out):
        return "pulada"
    os.makedirs(os.path.dirname(out), exist_ok=True)
    lock = out + ".lock"
    if not _lock(lock):
        return "com outro trabalhador"
    try:
        if os.path.exists(out):
            return "pulada"
        return _run(method, scen, seed, a, log, out)
    finally:
        os.remove(lock)


def _run(method, scen, seed, a, log, out):
    tmp = out + ".part"
    for old in (tmp, tmp + ".tmp"):
        if os.path.exists(old):
            os.remove(old)                    # resto de rodada interrompida
    env = dict(os.environ, GZ_PARTITION=f"e4batch_{os.getpid()}", ROS_DOMAIN_ID=str(a.domain))
    cmd = ["ros2", "launch", "lpa2v_sim", "e4.launch.py", f"method:={method}", f"scenario:={scen}",
           f"seed:={seed}", f"duration:={a.duration}", f"fault_start:={a.fault[0]}",
           f"fault_end:={a.fault[1]}", f"rtf:={a.rtf}", f"out:={tmp}", "auto_shutdown:=false"]
    t0 = time.time()
    p = subprocess.Popen(cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         start_new_session=True)
    limit = a.duration / a.rtf * 6 + 90       # folga para máquina carregada (rodada lenta > rodada perdida)
    while not os.path.exists(tmp) and time.time() - t0 < limit and p.poll() is None:
        time.sleep(0.5)
    time.sleep(0.5)                       # garante o fim da escrita do CSV
    try:
        os.killpg(p.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    p.wait()
    if not os.path.exists(tmp):
        msg = f"FALHOU (sem CSV em {time.time() - t0:.0f} s)"
    elif not _robot_moved(tmp):
        os.replace(tmp, out + ".invalido_robo_parado")   # controlador não subiu: falha de infraestrutura
        msg = "FALHOU (robô parado: v = 0 a rodada inteira)"
    else:
        n = sum(1 for _ in open(tmp)) - 1
        os.replace(tmp, out)
        msg = f"ok {n} amostras"
    log.write(f"{datetime.now():%H:%M:%S} w{a.domain} {scen:11s} {method:12s} s{seed:<3d} {msg} "
              f"({time.time() - t0:.0f} s)\n")
    log.flush()
    time.sleep(1.0)
    return msg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, nargs="+", default=list(range(10)))
    ap.add_argument("--methods", nargs="+", default=METHODS)
    ap.add_argument("--scenarios", nargs="+", default=SCENARIOS)
    ap.add_argument("--duration", type=float, default=90.0)
    ap.add_argument("--fault", type=float, nargs=2, default=(30.0, 75.0))
    ap.add_argument("--rtf", type=float, default=2.5)
    ap.add_argument("--domain", type=int, default=81)
    a = ap.parse_args()
    os.makedirs(RUNS, exist_ok=True)
    total = len(a.seeds) * len(a.scenarios) * len(a.methods)
    k = 0
    with open(os.path.join(RUNS, "progresso.log"), "a") as log:
        log.write(f"# {datetime.now().isoformat(timespec='seconds')} lote: {vars(a)}\n")
        for seed in a.seeds:                  # semente por fora: resultados parciais ficam balanceados
            for scen in a.scenarios:
                for m in a.methods:
                    k += 1
                    r = run_one(m, scen, seed, a, log)
                    print(f"[{k}/{total}] {scen} {m} s{seed}: {r}", flush=True)
    print("fim do lote", file=sys.stderr)


if __name__ == "__main__":
    main()
