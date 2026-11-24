"""Algoritmos LPA2v de nível mais alto, construídos sobre o PAN (core.analyze).

- para_extractor      : ParaExtrctr (Da Silva Filho et al., 2011; Paraconsistent-Lib 2025)
- LearningCell        : célula neural artificial paraconsistente de aprendizagem (lPANCell), usada
                        também como "filtro PAL2v" (Robotics 2023, Eq. 8 e 9)
- PAL2vFusion         : rede NAP + ParaExtrctr para fusão de sensores redundantes (proposta deste trabalho)
- ParaconsistentHybridPI : PI híbrido paraconsistente de Coelho, Da Silva Filho et al. (CEP 2019)
- PAL2vController     : PAL2v-PI com evidência do erro previsto (proposta deste trabalho)
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence

from .core import analyze, clamp01, denormalize, normalize


# --------------------------------------------------------------------------- ParaExtrctr
def para_extractor(values: Sequence[float], vmin: float, vmax: float) -> float:
    """Algoritmo Paraconsistente Extrator de efeitos da Contradição (ParaExtrctr), Da Silva Filho 2009.

    1. normaliza o conjunto em [0,1];  2. mu = max, lam = 1 - min;  3. calcula muER;
    4. remove max e min e insere muER;  5. repete até restar um valor;  6. desnormaliza.
    """
    vals = [float(v) for v in values]
    if not vals:
        raise ValueError("conjunto vazio")
    lo, hi = float(vmin), float(vmax)      # limites do Universo de Discurso (UD)
    g = [normalize(v, lo, hi) for v in vals]
    while len(g) > 1:
        g.sort()
        mu_min, mu_max = g.pop(0), g.pop(-1)
        g.append(analyze(mu_max, 1.0 - mu_min).mu_er)
    return denormalize(g[0], lo, hi)


# --------------------------------------------------------------------------- lPANCell / filtro
@dataclass
class LearningCell:
    """lPANCell: muE(k+1) = ((mu1 - (1 - muE(k))) * lF + 1) / 2.

    Com lF = 1 converge geometricamente (fator 1/2 por iteração) para o padrão mu1;
    lF < 1 deixa a resposta mais lenta (passa-baixa). muctr é o grau de contradição normalizado.
    """
    lf: float = 1.0
    mu_e: float = 0.5
    mu_ctr: float = 0.5

    def step(self, mu1: float) -> float:
        mu1 = clamp01(mu1)
        comp = 1.0 - self.mu_e
        self.mu_ctr = clamp01((mu1 + comp * self.lf) / 2.0)
        self.mu_e = clamp01(((mu1 - comp) * self.lf + 1.0) / 2.0)
        return self.mu_e

    def reset(self, mu_e: float = 0.5) -> None:
        self.mu_e, self.mu_ctr = mu_e, 0.5


class PAL2vFilter:
    """Filtro PAL2v para grandeza física: normaliza, aplica lPANCell, desnormaliza."""

    def __init__(self, vmin: float, vmax: float, lf: float = 1.0, iterations: int = 1):
        self.vmin, self.vmax, self.iterations = vmin, vmax, max(1, int(iterations))
        self.cell = LearningCell(lf=lf)
        self._init = False

    def update(self, x: float) -> float:
        mu = normalize(x, self.vmin, self.vmax)
        if not self._init:
            self.cell.reset(mu)
            self._init = True
        for _ in range(self.iterations):
            self.cell.step(mu)
        return denormalize(self.cell.mu_e, self.vmin, self.vmax)


# --------------------------------------------------------------------------- Fusão
@dataclass
class FusionOutput:
    value: float                 # valor fundido (unidade física)
    mu: List[float]              # grau de evidência de cada sensor no UD
    gct: List[float]             # grau de contradição de cada sensor contra o grupo (NAP final)
    phi_e: List[float]           # intervalo de evidência phiE = 1 - |Gct| de cada sensor
    labels: List[str]            # para-analisador sobre Gct: "t" consistente, "⊤" / "⊥" contradição
    certainty: float             # conectivo E (mínimo) dos phiE dos sensores aceitos; 0 = indefinição
    contradiction: float         # conectivo OU (máximo) de |Gct| entre todos os sensores
    rejected: List[int] = field(default_factory=list)
    indefinite: bool = False     # nenhuma decisão possível: saída mantida (retenção)
    mu_group: float = 0.5        # muE do grupo aceito (saída do ParaExtrctr)


class PAL2vFusion:
    """Fusão de N sensores redundantes usando SOMENTE algoritmos da LPA2v (sem média nem mediana).

    Estrutura (rede de análise paraconsistente):
      1. Extrator de evidência: mu_i = (x_i - vmin)/(vmax - vmin) no Universo de Discurso (UD).
      2. NAP temporal de cada sensor: (mu_i(k), 1 - mu_i(k-1)) -> Gct_i^t = mu_i(k) - mu_i(k-1).
         |Gct_i^t| > rate_lim_i (limite de controle de contradição Vscct/Vicct) -> sensor fora.
      3. ParaExtrctr sobre os sensores restantes -> muE do grupo (efeitos da contradição extraídos).
      4. NAP espacial de cada sensor contra o grupo: (mu_i, 1 - muE) -> Gct_i = mu_i - muE.
         O sensor de maior |Gct_i|/ct_lim_i acima de 1 é retirado e o passo 3 é refeito.
      5. Saída = ParaExtrctr dos sensores aceitos, desnormalizado.
    Com 2 sensores em contradição entre si não há como decidir qual está certo: a rede declara
    INDEFINIÇÃO (como o item 7 do NAP) e mantém a última saída definida.
    """

    def __init__(self, vmin: float, vmax: float, ct_lim: Sequence[float],
                 rate_lim: Sequence[float]):
        if vmax <= vmin:
            raise ValueError("vmax deve ser maior que vmin")
        self.n = len(ct_lim)
        if self.n < 2:
            raise ValueError("a fusão exige ao menos 2 sensores")
        if len(rate_lim) != self.n:
            raise ValueError("ct_lim e rate_lim devem ter o mesmo tamanho")
        self.vmin, self.vmax = float(vmin), float(vmax)
        self.ct_lim = [float(v) for v in ct_lim]
        self.rate_lim = [float(v) for v in rate_lim]
        self._prev: Optional[List[float]] = None
        self._last: Optional[float] = None

    @classmethod
    def from_sigma(cls, sigma: Sequence[float], vmin: float, vmax: float, max_rate: float,
                   dt: float, k: float = 4.0) -> "PAL2vFusion":
        """Limites de controle de contradição a partir do ruído dos sensores (em unidades do UD).

        ct_lim_i   = k * sqrt(sigma_i^2 + max_{j!=i} sigma_j^2) / (vmax - vmin): a comparação é feita
                     contra o grupo, cuja incerteza é limitada pelo pior dos demais sensores.
        rate_lim_i = (max_rate * dt + k * sigma_i * sqrt(2)) / (vmax - vmin): variação física máxima por
                     amostra mais o ruído da diferença entre duas amostras.
        """
        s = [float(v) for v in sigma]
        span = float(vmax) - float(vmin)
        ct, rt = [], []
        for i, si in enumerate(s):
            sc = max(sj for j, sj in enumerate(s) if j != i)
            ct.append(k * math.sqrt(si ** 2 + sc ** 2) / span)
            rt.append((max_rate * dt + k * si * math.sqrt(2.0)) / span)
        return cls(vmin, vmax, ct, rt)

    def reset(self) -> None:
        self._prev, self._last = None, None

    @staticmethod
    def _extract(mus: List[float]) -> float:
        g = list(mus)
        while len(g) > 1:
            g.sort()
            mu_min, mu_max = g.pop(0), g.pop(-1)
            g.append(analyze(mu_max, 1.0 - mu_min).mu_er)
        return g[0]

    def update(self, x: Sequence[float]) -> FusionOutput:
        mu = [normalize(float(v), self.vmin, self.vmax) for v in x]
        if len(mu) != self.n:
            raise ValueError(f"esperados {self.n} sensores, recebidos {len(mu)}")
        prev = self._prev if self._prev is not None else mu
        self._prev = mu
        # 2. NAP temporal
        cand = [i for i in range(self.n)
                if abs(analyze(mu[i], 1.0 - prev[i]).dct) <= self.rate_lim[i]]
        # 3-4. ParaExtrctr + NAP espacial com retirada iterativa do sensor mais contraditório
        indefinite = len(cand) == 0
        mu_g = 0.5
        while cand:
            mu_g = self._extract([mu[i] for i in cand])
            if len(cand) == 1:
                break
            # cada sensor é confrontado com o ParaExtrctr dos DEMAIS (o próprio sensor não "puxa" o grupo)
            ratio = {i: abs(analyze(mu[i], 1.0 - self._extract([mu[j] for j in cand if j != i])).dct)
                     / self.ct_lim[i] for i in cand}
            worst = max(ratio, key=ratio.get)
            if ratio[worst] <= 1.0:
                break
            if len(cand) <= 2:
                indefinite = True     # dois sensores em contradição: não há decisão
                break
            cand.remove(worst)
        gct = [analyze(m, 1.0 - mu_g).dct for m in mu]
        phi_e = [1.0 - abs(g) for g in gct]
        labels = []
        for i, g in enumerate(gct):
            if i in cand and not indefinite:
                labels.append("t")
            else:
                labels.append("⊤" if g >= 0 else "⊥")
        if indefinite:
            rejected = list(range(self.n)) if not cand else [i for i in range(self.n)
                                                             if i not in cand]
            value = self._last if self._last is not None else denormalize(mu_g, self.vmin, self.vmax)
            cert = 0.0
        else:
            rejected = [i for i in range(self.n) if i not in cand]
            value = denormalize(mu_g, self.vmin, self.vmax)
            self._last = value
            cert = min(phi_e[i] for i in cand)
        return FusionOutput(value, mu, gct, phi_e, labels, cert, max(abs(g) for g in gct),
                            rejected, indefinite, mu_g)


# --------------------------------------------------------------------------- Controlador
class PAL2vController:
    """Controlador PI híbrido paraconsistente (PAL2v-PI).

    Proposição: P = "a ação de controle deve aumentar".
      mu  = 0.5 + e / (2 E)               evidência do erro atual
      mu2 = 0.5 + (e + Td * de/dt) / (2 E) evidência do erro previsto Td segundos à frente
      lam = 1 - mu2
    Se as duas fontes concordam, DcR -> ±1 (ação forte). Se discordam (o erro ainda é positivo mas
    a saída se aproxima depressa), Dct cresce, DcR -> 0 e a ação é atenuada, o que amortece o
    sobressinal sem um termo derivativo explícito.
      u = u_ff + Kc * DcR + Ki * ∫ e dt     (anti-windup por integração condicional)
    """

    def __init__(self, e_max: float, td: float, kc: float, ki: float,
                 u_min: float, u_max: float, u_ff: float = 0.0, d_alpha: float = 0.2):
        self.e_max, self.td, self.kc, self.ki = e_max, td, kc, ki
        self.u_min, self.u_max, self.u_ff = u_min, u_max, u_ff
        self.d_alpha = d_alpha
        self.integ = 0.0
        self._y_prev: Optional[float] = None
        self._dy = 0.0
        self.last = None

    def reset(self) -> None:
        self.integ, self._y_prev, self._dy, self.last = 0.0, None, 0.0, None

    def update(self, r: float, y: float, dt: float) -> float:
        e = r - y
        if self._y_prev is None:
            self._y_prev = y
        dy_raw = (y - self._y_prev) / dt
        self._y_prev = y
        self._dy += self.d_alpha * (dy_raw - self._dy)       # derivada filtrada (1ª ordem)
        de = -self._dy                                       # derivada na medição (sem "kick")
        mu = clamp01(0.5 + e / (2.0 * self.e_max))
        mu2 = clamp01(0.5 + (e + self.td * de) / (2.0 * self.e_max))
        res = analyze(mu, 1.0 - mu2)
        self.last = res
        u_unsat = self.u_ff + self.kc * res.dcr + self.ki * self.integ
        u = min(max(u_unsat, self.u_min), self.u_max)
        if u == u_unsat or (u_unsat > self.u_max and e < 0) or (u_unsat < self.u_min and e > 0):
            self.integ += e * dt
        return u


class ParaconsistentHybridPI:
    """Controlador PI Híbrido Paraconsistente de Coelho, Da Silva Filho et al. (Control Eng. Practice, 2019).

    Rede de 2 NAPs (PANnet). O NAP 1 (completo) trata as medições redundantes e dá o PV como muER. Aqui ele
    é substituído pela PAL2vFusion, que generaliza o NAP 1 para N sensores. O NAP 2 (parcial) recebe:
      mu  = PV normalizado no UD ; lam = 1 - SP normalizado
      Gct   = mu + lam - 1        (0 quando PV = SP; > 0 quando PV > SP)  -> entrada da ação INTEGRAL
      muctr = (mu + lam) / 2      (0,5 quando PV = SP)                     -> entrada da ação PROPORCIONAL
    Ação reversa (aumentar a saída quando PV < SP):
      MV = u_ff + (u_max - u_min) * [ Kp * (0,5 - muctr) + Ki * ∫ (-Gct) dt ]
    Anti-windup por integração condicional (igual ao PID de referência).
    """

    def __init__(self, vmin: float, vmax: float, kp: float, ki: float,
                 u_min: float, u_max: float, u_ff: float = 0.0):
        self.vmin, self.vmax, self.kp, self.ki = vmin, vmax, kp, ki
        self.u_min, self.u_max, self.u_ff = u_min, u_max, u_ff
        self.integ = 0.0
        self.last = None

    def reset(self) -> None:
        self.integ, self.last = 0.0, None

    def update(self, r: float, y: float, dt: float) -> float:
        res = analyze(normalize(y, self.vmin, self.vmax), 1.0 - normalize(r, self.vmin, self.vmax))
        self.last = res
        span = self.u_max - self.u_min
        e_i = -res.dct
        u_unsat = self.u_ff + span * (self.kp * (0.5 - res.mu_ect) + self.ki * self.integ)
        u = min(max(u_unsat, self.u_min), self.u_max)
        if u == u_unsat or (u_unsat > self.u_max and e_i < 0) or (u_unsat < self.u_min and e_i > 0):
            self.integ += e_i * dt
        return u


class PID:
    """PID clássico de referência (derivada na medição filtrada, anti-windup condicional)."""

    def __init__(self, kp: float, ki: float, kd: float, u_min: float, u_max: float,
                 u_ff: float = 0.0, d_alpha: float = 0.2):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.u_min, self.u_max, self.u_ff, self.d_alpha = u_min, u_max, u_ff, d_alpha
        self.reset()

    def reset(self) -> None:
        self.integ, self._y_prev, self._dy = 0.0, None, 0.0

    def update(self, r: float, y: float, dt: float) -> float:
        e = r - y
        if self._y_prev is None:
            self._y_prev = y
        self._dy += self.d_alpha * ((y - self._y_prev) / dt - self._dy)
        self._y_prev = y
        u_unsat = self.u_ff + self.kp * e + self.ki * self.integ - self.kd * self._dy
        u = min(max(u_unsat, self.u_min), self.u_max)
        if u == u_unsat or (u_unsat > self.u_max and e < 0) or (u_unsat < self.u_min and e > 0):
            self.integ += e * dt
        return u
