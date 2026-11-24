"""Painel de evidências do E4: capturas do Gazebo (e4_screenshots.py) + série temporal da mesma rodada.

  python3 e4_evidence_panel.py --methods mean pal2v --scenario S4_dropout --times 10 26 40
Saída: results/evidencias/e4_painel_<cenário>.png
"""
import argparse
import csv
import os

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from PIL import Image  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
EV = os.path.join(HERE, "results", "evidencias")
NAMES = {"pal2v": "PAL2vFusion", "mean": "Média", "median": "Mediana", "ivw": "IVW",
         "paraextrctr": "ParaExtrctr"}
COLORS = {"pal2v": "#1b7f5c", "mean": "#c0392b", "median": "#7d3c98", "ivw": "#d68910",
          "paraextrctr": "#2e86c1"}


def viewport(img: Image.Image) -> Image.Image:
    """Recorta a vista 3D: localiza a barra laranja do Gazebo e corta abaixo dela, à esquerda do painel."""
    a = np.asarray(img.convert("RGB")).astype(int)
    orange = (abs(a[..., 0] - 255) < 20) & (abs(a[..., 1] - 87) < 30) & (a[..., 2] < 70)
    rows = np.nonzero(orange.sum(axis=1) > 400)[0]          # barra de título: linha larga e laranja
    if len(rows) == 0:
        return img
    xs = np.nonzero(orange[rows[0]])[0]
    top, left, right = rows.max() + 100, xs.min(), xs.max()  # +100: pula a barra de ferramentas
    width = int((right - left) * 0.64)                         # painel lateral ocupa ~1/3
    return img.crop((left + 60, top, left + width, min(top + 520, a.shape[0] - 60)))


def load(path):
    r = list(csv.DictReader(open(path)))
    return {k: np.array([float(x[k]) for x in r]) for k in ("t", "gt", "lidar", "fused", "contact", "x", "y")}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--methods", nargs="+", default=["mean", "pal2v"])
    ap.add_argument("--scenario", default="S4_dropout")
    ap.add_argument("--times", type=int, nargs="+", default=[10, 26, 40])
    ap.add_argument("--fault", type=float, nargs=2, default=(15.0, 45.0))
    a = ap.parse_args()
    nm, nt = len(a.methods), len(a.times)
    fig = plt.figure(figsize=(4.2 * nt, 3.2 * nm + 2.8 * nm))
    gs = fig.add_gridspec(2 * nm, nt, height_ratios=[3.2, 2.6] * nm)
    for i, m in enumerate(a.methods):
        d = load(os.path.join(EV, f"e4_gz_{m}_{a.scenario}.csv"))
        for j, t in enumerate(a.times):
            ax = fig.add_subplot(gs[2 * i, j])
            ax.imshow(viewport(Image.open(os.path.join(EV, f"e4_gz_{m}_{a.scenario}_t{t:02d}.png"))))
            k = int(np.argmin(abs(d["t"] - t)))
            hit = d["contact"][max(0, k - 5):k + 5].any()
            ax.set_title(f"{NAMES[m]} · t = {t} s · real {d['gt'][k]:.2f} m / fundida {d['fused'][k]:.2f} m"
                         + (" · COLISÃO" if hit else ""), fontsize=8.5,
                         color="red" if hit else "black")
            ax.axis("off")
        ax = fig.add_subplot(gs[2 * i + 1, :])
        ax.axvspan(*a.fault, color="0.9", label="falha no LiDAR")
        ax.plot(d["t"], d["lidar"], color="0.6", lw=0.8, label="LiDAR")
        ax.plot(d["t"], d["gt"], "k", lw=1.5, label="verdade (Gazebo)")
        ax.plot(d["t"], d["fused"], color=COLORS[m], lw=1.3, label=f"fusão {NAMES[m]}")
        c = d["t"][d["contact"] > 0]
        if len(c):
            ax.plot(c, np.full(len(c), 0.04), "|", color="red", ms=9, label="colisão")
        for t in a.times:
            ax.axvline(t, color="0.3", ls=":", lw=1)
        ax.set_ylim(0, 3.6)
        ax.set_ylabel("distância [m]")
        ax.set_xlabel("tempo de simulação [s]  (linhas pontilhadas = instantes das capturas acima)")
        ax.legend(fontsize=7, ncol=5, loc="upper right")
    fig.suptitle(f"E4 — TurtleBot3 no Gazebo, cenário {a.scenario} (semente 0, mesma arena e mesmo ruído)",
                 fontsize=11)
    fig.tight_layout()
    out = os.path.join(EV, f"e4_painel_{a.scenario}.png")
    fig.savefig(out, dpi=120)
    print(out)


if __name__ == "__main__":
    main()
