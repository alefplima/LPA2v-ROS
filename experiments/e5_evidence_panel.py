"""E5 - painel de evidência: quadros do Gazebo (Média x PAL2v, mesmo cenário) + altura real dos dois voos.

Uso: python3 e5_evidence_panel.py --scenario S4_dropout --times 6 13 25
Entrada: results/evidencias/e5_gz_<metodo>_<cenario>_t<tt>.png e .csv (de e5_screenshots.py)
Saída:   results/evidencias/e5_painel_<cenario>.png
"""
import argparse
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
EV = os.path.join(HERE, "results", "evidencias")
COLORS = {"mean": "#c0392b", "pal2v": "#1b7f5c"}
NAMES = {"mean": "Média", "pal2v": "PAL2vFusion"}
WIN = {"S1_travado": (8, 18), "S3_deriva": (8, 18), "S4_dropout": (8, 18), "S5_salto_gps": (25, 35),
       "S6_duplo": (8, 18)}


def viewport(img):
    """Recorta a área 3D do Gazebo: abaixo da barra de título, à esquerda do painel lateral (fundo claro)."""
    a = np.asarray(img.convert("L"), float)
    h, w = a.shape
    x1 = next((x for x in range(int(w * 0.5), w) if a[int(h * 0.5):, x].mean() > 245
               and a[int(h * 0.3):int(h * 0.6), x].std() < 8), int(w * 0.69))
    return img.crop((int(w * 0.04), int(h * 0.16), int(w * 0.69), int(h * 0.88)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", default="S4_dropout")
    ap.add_argument("--times", type=int, nargs="+", default=[6, 13, 25])
    ap.add_argument("--wide", type=int, default=38)
    a = ap.parse_args()
    meth = ["mean", "pal2v"]
    shots = [(t, f"t{t:02d}") for t in a.times] + [(a.wide, "amplo")]
    fig = plt.figure(figsize=(17, 9.6))
    gs = fig.add_gridspec(3, len(shots), height_ratios=[1, 1, 0.9], hspace=0.3, wspace=0.04)
    data = {}
    for r, m in enumerate(meth):
        p = os.path.join(EV, f"e5_gz_{m}_{a.scenario}.csv")
        rows = list(csv.DictReader(open(p)))
        data[m] = {k: np.array([float(x[k]) for x in rows]) for k in ("t", "gt", "fused", "lidar", "ref")}
        for c, (t, name) in enumerate(shots):
            ax = fig.add_subplot(gs[r, c])
            ax.imshow(viewport(Image.open(os.path.join(EV, f"e5_gz_{m}_{a.scenario}_{name}.png"))))
            ax.set_xticks([]), ax.set_yticks([])
            for s in ax.spines.values():
                s.set_edgecolor(COLORS[m]), s.set_linewidth(2)
            d = data[m]
            k = int(np.argmin(np.abs(d["t"] - t)))
            lab = "vista aberta: trajetória completa" if name == "amplo" else "acompanhando o drone"
            ax.set_title(f"{NAMES[m]} · t = {t} s ({lab})\naltura real {d['gt'][k]:.1f} m · fundida (controle) {d['fused'][k]:.1f} m",
                         fontsize=8.5, color="0.15")
    ax = fig.add_subplot(gs[2, :])
    w0, w1 = WIN[a.scenario]
    ax.axvspan(w0, w1, color="0.92", lw=0)
    ax.text((w0 + w1) / 2, 6.1, "falha no LiDAR", ha="center", fontsize=8, color="0.35")
    for m in meth:
        d = data[m]
        ax.plot(d["t"], d["gt"], color=COLORS[m], lw=2, label=f"{NAMES[m]} — altura real")
        ax.plot(d["t"], d["fused"], color=COLORS[m], lw=1, ls=":", label=f"{NAMES[m]} — altura fundida (usada no controle)")
    ax.plot(data["pal2v"]["t"], data["pal2v"]["ref"], color="0.45", lw=1, ls="--", label="referência")
    for t, _ in shots:
        ax.axvline(t, color="0.6", lw=0.8)
    ax.set_xlim(0, max(d["t"].max() for d in data.values()))
    ax.set_ylim(-0.2, 6.5)
    ax.set_xlabel("tempo de voo [s]   (linhas verticais = instantes das capturas)")
    ax.set_ylabel("altura [m]")
    ax.grid(axis="y", alpha=0.25)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.legend(fontsize=7.5, ncol=3, loc="upper left", frameon=False, bbox_to_anchor=(0, -0.22))
    fig.suptitle(f"E5 — PX4 SITL (x500) no Gazebo, {a.scenario}: altitude realimentada pela fusão Média x PAL2v\n"
                 "no cenário: esferas = trajetória real (amarelas durante a falha); parede = altura x tempo, faixa amarela = janela de falha, "
                 "tracejado = referência",
                 fontsize=11)
    out = os.path.join(EV, f"e5_painel_{a.scenario}.png")
    fig.savefig(out, dpi=120, bbox_inches="tight")
    print(out)


if __name__ == "__main__":
    main()
