"""Núcleo da Lógica Paraconsistente Anotada com anotação de dois valores (LPA2v / PAL2v).

Equações do Nó de Análise Paraconsistente (NAP) conforme o material da disciplina do
Prof. J. I. Da Silva Filho (Algoritmo NAP; Da Silva Filho, Lambert-Torres e Abe, 2009) e JILSA 2012:

    1. mu, lambda                            (lambda = 1 - mu2 para uma segunda fonte)
    2. Gc   = mu - lambda                    (grau de certeza)
    3. Gct  = mu + lambda - 1                (grau de contradição)
    4. d    = sqrt((1 - |Gc|)^2 + Gct^2)
    5. muctr = (mu + lambda)/2               (grau de contradição normalizado)
    6. phiE = 1 - |2 muctr - 1|              (intervalo de evidência resultante)
    7. se phiE <= 0.25 ou d > 1:  S1 = 0.5, S2 = phiE(±)   -> INDEFINIÇÃO
    8. GcR  = 1 - d (Gc > 0) ;  d - 1 (Gc < 0)
    9. muER = (GcR + 1)/2
   10. S1 = muER, S2 = phiE(±)

Nenhuma operação estatística (média, mediana) é usada: só as equações acima.

Sem dependências externas: pode rodar em microcontrolador com MicroPython, em nó ROS 2 ou em notebook.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict

# Rótulos dos 12 estados lógicos do Para-analisador (ordem: 4 extremos + 8 não extremos)
T = "t"            # Verdadeiro
F = "F"            # Falso
TOP = "⊤"          # Inconsistente
BOT = "⊥"          # Paracompleto / indeterminado
QT_TOP = "Qt→⊤"    # Quase-verdadeiro tendendo a inconsistente
QT_BOT = "Qt→⊥"    # Quase-verdadeiro tendendo a paracompleto
QF_TOP = "QF→⊤"    # Quase-falso tendendo a inconsistente
QF_BOT = "QF→⊥"    # Quase-falso tendendo a paracompleto
QTOP_T = "Q⊤→t"    # Quase-inconsistente tendendo a verdadeiro
QTOP_F = "Q⊤→F"    # Quase-inconsistente tendendo a falso
QBOT_T = "Q⊥→t"    # Quase-paracompleto tendendo a verdadeiro
QBOT_F = "Q⊥→F"    # Quase-paracompleto tendendo a falso
UNDEF = "I"        # Indefinido (centro exato do reticulado)

STATES = (T, F, TOP, BOT, QT_TOP, QT_BOT, QF_TOP, QF_BOT, QTOP_T, QTOP_F, QBOT_T, QBOT_F)


def clamp01(x: float) -> float:
    return 0.0 if x < 0.0 else 1.0 if x > 1.0 else float(x)


def normalize(value: float, vmin: float, vmax: float, inverse: bool = False) -> float:
    """Extrator de grau de evidência (JILSA 2012, Alg. 3.2): variação linear, direta ou inversa."""
    if vmax == vmin:
        raise ValueError("vmax deve ser diferente de vmin")
    mu = clamp01((value - vmin) / (vmax - vmin))
    return 1.0 - mu if inverse else mu


def denormalize(mu: float, vmin: float, vmax: float) -> float:
    return vmin + clamp01(mu) * (vmax - vmin)


@dataclass(frozen=True)
class PANResult:
    """Saídas de um Nó de Análise Paraconsistente (PAN)."""
    mu: float
    lam: float
    dc: float
    dct: float
    phi: float
    d: float
    D: float
    dcr: float
    mu_e: float
    mu_ect: float
    mu_er: float
    phi_e: float
    phi_signed: float          # intervalo de certeza sinalizado φ(±): + se Dct>0, - se Dct<0
    label: str                 # estado lógico (12 regiões)
    decision: float            # PANCd: 1.0 (V), 0.0 (F) ou 0.5 (indefinido)
    indefinite: bool = False   # item 7 do algoritmo NAP (phiE <= 0.25 ou d > 1)
    extras: Dict[str, float] = field(default_factory=dict)


def classify(dc: float, dct: float, c_lim: float = 0.5, ct_lim: float = 0.5) -> str:
    """Para-analisador de 12 estados.

    c_lim  = valor-limite de controle de certeza (Vscc = +c_lim, Vicc = -c_lim)
    ct_lim = valor-limite de controle de contradição (Vscct = +ct_lim, Vicct = -ct_lim)
    """
    if dc >= c_lim:
        return T
    if dc <= -c_lim:
        return F
    if dct >= ct_lim:
        return TOP
    if dct <= -ct_lim:
        return BOT
    if dc == 0.0 and dct == 0.0:
        return UNDEF
    adc, adct = abs(dc), abs(dct)
    if dc >= 0 and dct >= 0:
        return QT_TOP if adc >= adct else QTOP_T
    if dc >= 0 and dct < 0:
        return QT_BOT if adc >= adct else QBOT_T
    if dc < 0 and dct >= 0:
        return QF_TOP if adc >= adct else QTOP_F
    return QF_BOT if adc >= adct else QBOT_F


PHI_E_MIN = 0.25   # limite do intervalo de evidência abaixo do qual o NAP declara indefinição


def analyze(mu: float, lam: float, ftc: float = 0.5,
            c_lim: float | None = None, ct_lim: float | None = None,
            phi_e_min: float = PHI_E_MIN) -> PANResult:
    """Nó de Análise Paraconsistente (PAN) completo + Para-analisador + decisão (PANCd).

    mu   : grau de evidência favorável  [0,1]
    lam  : grau de evidência desfavorável [0,1]  (use lam = 1 - mu2 para uma segunda fonte)
    ftc  : fator de tolerância à certeza (Paraconsistent-Lib). Por padrão define
           c_lim = ftc e ct_lim = 1 - ftc, e é o limiar da decisão PANCd sobre muER.
    phi_e_min : limite de indefinição do item 7 do algoritmo NAP (0.25 no material da disciplina).
    """
    mu, lam = clamp01(mu), clamp01(lam)
    if c_lim is None:
        c_lim = ftc
    if ct_lim is None:
        ct_lim = 1.0 - ftc
    dc = mu - lam
    dct = mu + lam - 1.0
    phi = 1.0 - abs(dct)
    d = math.hypot(1.0 - abs(dc), dct)
    D = min(d, 1.0)
    mu_ect = (mu + lam) / 2.0                     # muctr (item 5)
    phi_e = 1.0 - abs(2.0 * mu_ect - 1.0)         # item 6
    indefinite = phi_e <= phi_e_min or d > 1.0    # item 7
    if indefinite or dc == 0:
        dcr = 0.0                                 # S1 = 0.5
    elif dc > 0:
        dcr = 1.0 - d                             # item 8
    else:
        dcr = d - 1.0
    mu_e = (dc + 1.0) / 2.0
    mu_er = (dcr + 1.0) / 2.0                     # item 9
    phi_signed = phi if dct > 0 else (-phi if dct < 0 else 0.0)
    if indefinite:
        decision = 0.5
    elif mu_er > ftc:
        decision = 1.0
    elif mu_er < ftc:
        decision = 0.0
    else:
        decision = 0.5
    return PANResult(mu, lam, dc, dct, phi, d, D, dcr, mu_e, mu_ect, mu_er, phi_e,
                     phi_signed, classify(dc, dct, c_lim, ct_lim), decision, indefinite)


def pan(mu1: float, mu2: float, **kw) -> PANResult:
    """Atalho para duas fontes de evidência favorável: lam = 1 - mu2."""
    return analyze(mu1, 1.0 - clamp01(mu2), **kw)
