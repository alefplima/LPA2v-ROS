# Caderno de metodologia — biblioteca LPA2v para ROS 2

> Registro cronológico de decisões, equações, configurações e resultados, para a escrita do artigo.
> Cada entrada traz **data**, o **que** foi feito, **por quê** e **onde** está (arquivo/commit).
> Autor: Alessandro Ferreira Paz Lima.

---

## 0. Objetivo e hipóteses

**Objetivo:** disponibilizar a LPA2v (PAL2v) como pacote ROS 2 reutilizável para percepção e controle
em robôs móveis e drones, e mostrar em simulação que ela trata informação **contraditória** (sensores em
falha) melhor que as alternativas usuais, a um custo computacional compatível com tempo real.

| # | Hipótese | Ensaio |
|---|---|---|
| H1 | Os algoritmos LPA2v rodam em tempo real (≪ 1 ms por ciclo) mesmo em Python puro | E1 |
| H2 | Com sensores redundantes em falha, a fusão PAL2v (NAP + ParaExtrctr, sem média) tem erro menor que média, mediana, IVW e ParaExtrctr puro; no nominal, a perda em relação à IVW é medida e reportada | E2 |
| H3 | No controle de altitude de um drone com falhas de sensor, a cadeia PAL2v (fusão + controlador) reduz o IAE e o erro máximo em relação ao PID com fusão convencional | E3 |
| H4 | Os resultados se mantêm no ambiente ROS 2 + Gazebo/PX4 (SITL) | E4/E5 (a fazer, Ubuntu) |

**Lacuna (do levantamento de 23/11/2026):** não há trabalho que integre LPA2v ao ROS nem que a aplique em
VANTs. O trabalho mais próximo é a Paraconsistent-Lib (Python, sem ROS; arXiv 2511.20700). Ver
`../ESTADO_DA_ARTE_LPA2v_ROS/ESTADO_DA_ARTE_LPA2v_ROS.md`.

---

## 1. Arquitetura do software

```
LPA2v_ROS/
├── lpa2v_core/         núcleo em Python puro, sem dependências (pip install -e lpa2v_core)
│   ├── lpa2v/core.py         PAN + Para-analisador (12 estados) + decisão PANCd + normalização
│   ├── lpa2v/algorithms.py   ParaExtrctr, lPANCell/filtro PAL2v, PAL2vFusion, PAL2v-PI, PID
│   └── tests/test_core.py    validação contra exemplos publicados (14 testes)
├── ros2_ws/src/
│   ├── lpa2v_msgs/     Evidence.msg, PANState.msg, FusionState.msg
│   └── lpa2v_ros/      nós: para_analyzer, pal2v_fusion, pal2v_filter, pal2v_controller (+ launch/config)
├── experiments/        E1–E3 reprodutíveis (sementes fixas) → experiments/results/
└── install_ubuntu.sh   instala ROS 2 (Humble/Jazzy) + Gazebo e compila o workspace
```

**Decisão D1 (23/11/2026): núcleo separado do ROS.** Toda a lógica fica em um pacote Python puro, e os
nós ROS são invólucros finos. *Por quê:* (i) testabilidade sem ROS; (ii) o mesmo código serve para
ROS 2, scripts, notebooks e, no futuro, MicroPython/micro-ROS; (iii) a latência medida em E1 vale para
todos os usos. *Para o paper:* é um argumento de projeto de software (seção "Architecture").

**Decisão D2: Python primeiro, C++ depois.** Ganha-se velocidade de desenvolvimento e validação. Uma porta
C++ (header-only) fica como trabalho futuro, se o E1 indicar necessidade (até agora não indicou).

**Decisão D3: licença Apache-2.0** (padrão do ecossistema ROS 2). Nome dos pacotes: `lpa2v`, `lpa2v_msgs`, `lpa2v_ros`.

**Decisão D4: diagnóstico nativo.** O nó de fusão publica em `/diagnostics` (OK / WARN = sensor rejeitado /
ERROR = indefinição, com saída retida), integrando-se ao `rqt_robot_monitor`. O grau de contradição vira um sinal de
**saúde dos sensores**, um uso da LPA2v que não aparece na literatura levantada.

**Decisão D5 (23/11/2026): só fórmulas LPA2v do material do Prof. J. I. Da Silva Filho; nenhuma média ou
mediana dentro dos algoritmos da biblioteca** (ver seção 2 e iteração I4).

---

## 2. Formulação LPA2v implementada

**Regra de projeto (D5, 23/11/2026, orientação do autor):** *a LPA2v nunca faz média.* Todas as fórmulas
da biblioteca saem do material do Prof. J. I. Da Silva Filho (disciplina "Inteligência Artificial Aplicada à
Análise de Sistemas", PPGEMec/Unisanta: Algoritmo NAP; Algoritmo ParaExtrctr, Seleção Documental n.º 15, 2009;
Aula 3, RAP) e dos artigos do grupo (JILSA 2012; Robotics 2023). Média, mediana e média ponderada aparecem
**só** nos métodos de referência (baselines) dos ensaios.

NAP — Nó de Análise Paraconsistente (algoritmo da disciplina, itens 1–11):
1. μ, λ (λ = 1 − μ₂ para uma segunda fonte)
2. Gc = μ − λ ; 3. Gct = μ + λ − 1 ; 4. d = √((1 − |Gc|)² + Gct²)
5. μctr = (μ + λ)/2 ; 6. φE = 1 − |2μctr − 1|
7. **se φE ≤ 0,25 ou d > 1 ⇒ S1 = 0,5 e S2 = φE(±): indefinição** (`PANResult.indefinite`)
8. GcR = 1 − d (Gc > 0) ; d − 1 (Gc < 0) ; 9. μER = (GcR + 1)/2 ; 10. S1 = μER, S2 = φE(±)

- Para-analisador de 12 estados com limites de controle Vscc = −Vicc = c_lim e Vscct = −Vicct = ct_lim.
  Padrão: c_lim = FtC, ct_lim = 1 − FtC, FtC = 0,5.
- Decisão PANCd: 1 se μER > FtC, 0 se μER < FtC, 0,5 se igual **ou indefinido**.
- **ParaExtrctr:** no UD, μ = máx, λ = 1 − mín, aplica o NAP, devolve μER ao grupo e retira máx e mín;
  repete até restar um valor (5 medições → 4 NAPs). Os limites do UD agora são **obrigatórios**
  (antes, por omissão, usava-se o mín/máx do próprio conjunto, o que leva o 1.º NAP sempre a (1, 1)).
- **lPANCell:** μE(k+1) = ((μ₁ − (1 − μE(k)))·lF + 1)/2 ; μctr(k+1) = (μ₁ + (1 − μE(k))·lF)/2.

**Nota N1 (revista em 23/11/2026):** a versão anterior usava D = min(d, 1) e não tinha a regra φE ≤ 0,25.
Passou-se a seguir o item 7 do algoritmo NAP da disciplina. Para d > 1 o resultado é o mesmo (μER = 0,5);
a diferença está em φE ≤ 0,25 (|Gct| ≥ 0,75), que agora também devolve indefinição.

### 2.1 Validação do núcleo (V&V) — 23/11/2026
`python -m unittest discover -s tests` → **23/23 OK** (eram 14; +9 na iteração I4). Casos que reproduzem a literatura:
- Exemplo do JILSA 2012 (μ₁ = 0,87; μ₂ = 0,68): Dc = 0,55; Dct = 0,19; d = 0,488466989;
  DcR = 0,51153301; μER = 0,755766505; φ(+) = 0,81 ✔ (8–9 casas decimais)
- Normalização do JILSA (38 °C em [25, 42] → 0,764706; 413 V inversa em [400, 480] → 0,8375) ✔
- Tabela 2 do Robotics 2023 (lPANCell, lF = 1, padrão μ₁ = 1): 0,50048828; 0,75024414; … ✔
- **Exercício ParaExtrctr da disciplina** (Exercicioa632831.xlsx / Resolucao_Exercicio.txt), 5 medições:
  combustível A, produção 0,75 → 0,015216; B, 0,75 → 0,057568; C, 8,00 → 0,897977 ✔ (6 casas)
- Regra de indefinição: (0,9; 0,9) → φE = 0,2 ⇒ 0,5; (0,6; 0,6) → d > 1 ⇒ 0,5 ✔
- Propriedades: vértices do reticulado; evidência consistente (λ = 1 − μ) ⇒ μER = μ; lF menor ⇒ convergência mais lenta.

---

## 3. Contribuições algorítmicas (propostas deste trabalho)

### 3.1 PAL2vFusion — rede de análise paraconsistente (NAP + ParaExtrctr) para N sensores redundantes
Versão 2 (iteração I4). Usa **só** o extrator de evidência, o NAP, o ParaExtrctr e os limites de controle de
contradição do para-analisador:
1. **Extrator de evidência:** μᵢ = (xᵢ − vmin)/(vmax − vmin) no Universo de Discurso (UD) da grandeza.
2. **NAP temporal** de cada sensor: (μᵢ(k), 1 − μᵢ(k−1)) ⇒ Gctᵢᵗ = μᵢ(k) − μᵢ(k−1). Se |Gctᵢᵗ| > rate_limᵢ
   (limite Vscct/Vicct), o sensor sai nesta amostra (salto implausível).
3. **ParaExtrctr** sobre os sensores restantes ⇒ μE do grupo.
4. **NAP espacial** de cada sensor contra o ParaExtrctr **dos demais** sensores candidatos:
   (μᵢ, 1 − μE₋ᵢ) ⇒ Gctᵢ = μᵢ − μE₋ᵢ. O sensor com maior |Gctᵢ|/ct_limᵢ acima de 1 é retirado e volta-se ao
   passo 3 (retirada iterativa do mais contraditório).
5. **Saída** = μE final, desnormalizado. Rótulo por sensor: "t" (consistente), "⊤" (Gct > 0, acima do grupo)
   ou "⊥" (Gct < 0, abaixo).
6. **Indefinição:** com 2 sensores em contradição entre si não há como saber qual está certo; a rede declara
   indefinição (como o item 7 do NAP) e retém a última saída definida. Sem média nem mediana de reserva.
- Diagnóstico: certeza = mín φEᵢ dos aceitos (conectivo E); contradição = máx |Gctᵢ| (conectivo OU).
- Limites (`from_sigma`, k = 4): ct_limᵢ = k·√(σᵢ² + máx_{j≠i} σⱼ²)/(vmax − vmin) ;
  rate_limᵢ = (taxa máx.·dt + k·σᵢ·√2)/(vmax − vmin). O σ do grupo foi trocado de mediana(σ) para o pior
  dos demais sensores (limite conservador, sem estatística de ordem).

*Ideia central para o paper:* a contradição Gct entre a evidência de um sensor e a do grupo (ou a da sua
própria amostra anterior) é a grandeza que separa sensor bom de sensor com falha, e o ParaExtrctr extrai o
valor do grupo sem que o sistema se trivialize. É a aplicação da RAP da disciplina à percepção robótica.

**Iteração I1 (23/11/2026, superada pela I4):** a 1.ª versão usava a mediana *dos demais* sensores como
consenso; com N = 3 isso vira a média de dois e um sensor travado contamina o consenso. Fora trocada pela
mediana de todos.

**Iteração I4 (23/11/2026) — não conformidade metodológica: uso de média e mediana.** Revisão do autor:
*"LPA2v nunca faz média"*. A versão 1 (μᵢ = 1 − |xᵢ − mediana|/tolᵢ ; λᵢ = salto/rate_tolᵢ ; saída = média
ponderada por μERᵢ/σᵢ² ; reserva = mediana) dava bons números, mas **não era LPA2v**: o consenso e a saída
vinham da estatística clássica, e a LPA2v só decidia quem entrava na média. Refeita como rede NAP +
ParaExtrctr (acima). Resultados da v1 guardados em `experiments/results/v1_mediana/` para registro;
**não** devem ser usados no paper.

**Iteração I5 (23/11/2026) — o sensor puxava a própria referência.** Na 1.ª versão da v2 cada sensor era
comparado com o ParaExtrctr do grupo **incluindo ele mesmo**. No E3 (salto de +3 m no GPS, σ = 0,5 m,
limite 2,33 m) o GPS puxava o grupo e a contradição ficava abaixo do limite: rejeição de só 12 % na janela,
erro RMS da fusão 1,06 m e IAE com falhas pior que o da mediana (8,5 × 7,4). Correção: confronto com o
ParaExtrctr dos **demais** (passo 4). A retirada iterativa do mais contraditório mantém a proteção do caso I1
(sensor travado). Depois: rejeição de 99 % e RMS de 0,19 m na janela. Teste de regressão
`test_sensor_does_not_pull_its_own_reference`; 26/26 testes OK. Tabela da rodada anterior guardada em
`results/e3_tabela_v2a_sem_leave_one_out.md`.

*Apoio na literatura (EAAI 2024, art. 11):* a revisão afirma que o ParaExtrctr não é calculadora de média,
mas extrator de contradições, usado em conjunto com o para-analisador e PANnet (exatamente a estrutura
acima), e que a literatura não tem método para sintonizar uma PANnet (lacuna coberta pelo protocolo do E3).

### 3.2 PAL2v-PI — controlador PI híbrido paraconsistente
Proposição: **P = "a ação de controle deve aumentar"**.
- μ = 0,5 + e/(2E) (erro atual) ; μ₂ = 0,5 + (e + T_d·ė)/(2E) (erro previsto T_d à frente) ; λ = 1 − μ₂
- u = u_ff + K_c·DcR + K_i∫e dt, com derivada na medição filtrada (1ª ordem, α = 0,2) e anti-windup por
  integração condicional.
- *Interpretação:* fontes concordantes ⇒ |DcR| → 1 (ação forte). Fontes contraditórias (erro positivo, mas a
  saída se aproxima depressa) ⇒ Dct ↑ ⇒ DcR → 0 ⇒ ação atenuada. É um amortecimento **não linear** que vem da
  própria geometria do reticulado, sem um termo D explícito.
- A formulação acima é **nossa** e não reproduz o trabalho do grupo; no paper ela deve aparecer como extensão.

### 3.3 PI Híbrido Paraconsistente (Coelho, Da Silva Filho et al., CEP 2019) — controlador de referência do grupo
Lido em 23/11/2026 (`artigos/12_CEP2019_PI_hibrido_paraconsistente.pdf`, enviado pelo Prof. João Inácio).
Rede de 2 NAPs (PANnet), aplicada a controle de nível com 2 transmissores (LT1, LT2):
- **NAP 1 (completo):** μ = LT1, λ = 1 − LT2 ⇒ μER = PV tratado (efeito da contradição entre sensores extraído).
- **NAP 2 (parcial):** μ = μER (PV), λ = 1 − SP ⇒ Gct (0 quando PV = SP; sinal = sinal de PV − SP) e
  μctr = (μ + λ)/2 (0,5 quando PV = SP).
- **μctr entra na ação PROPORCIONAL e Gct na ação INTEGRAL** de um PI convencional ("híbrido": lógica +
  PI). Logo, o termo integral faz parte do controlador publicado pelo próprio grupo.
- Implementado como `ParaconsistentHybridPI` (ação reversa):
  MV = u_ff + (u_max − u_min)·[Kp·(0,5 − μctr) + Ki·∫(−Gct)dt]. A PAL2vFusion faz o papel do NAP 1,
  generalizado para N sensores.
- *Observação analítica para o paper:* com λ = 1 − SP, o NAP 2 dá Gct = PV − SP no UD e 0,5 − μctr = (SP − PV)/2.
  A malha PI fica então linear no erro normalizado, e a não linearidade paraconsistente vem do NAP 1 (tratamento
  dos sensores). Isso reforça que a contribuição da LPA2v nesta arquitetura está na **percepção**, coerente
  com os resultados do E2/E3.
- Entra no E3 como arranjo **E** (mesmo orçamento de sintonia, 200 avaliações, parâmetros Kp e Ki).
- Testes: equilíbrio do NAP 2 (Gct = 0; μctr = 0,5 com PV = SP), sinal de Gct e seguimento em planta de 1.ª
  ordem ⇒ 25/25 testes OK.

---

## 4. Protocolo experimental geral

- **Reprodutibilidade:** sementes fixas. Avaliação em 30 sementes (0–29) e sintonia em sementes
  **separadas** (100–104), para não sintonizar sobre os dados de teste.
- **Estatística:** média ± desvio-padrão (n = 30) e teste de postos sinalizados de Wilcoxon pareado por
  semente (α = 0,05) contra o método proposto.
- **Equidade na sintonia (E3):** grades do mesmo tamanho (100 combinações) para PID e PAL2v-PI, mesmo
  critério (IAE no cenário nominal) e mesma fusão durante a sintonia.
- **Ambiente:** registrado automaticamente em cada `results/*.json` (Python, numpy, scipy, SO, CPU).
- **Execução:** `cd experiments && python e1_benchmark.py && python e2_fusion.py && python e3_altitude.py`

---

## 5. Ensaios e resultados

### E1 — Custo computacional (23/11/2026)
Máquina: Intel i7-8565U (1,8 GHz), Windows 11, Python 3.13.7, um núcleo, Python puro.

| Algoritmo | µs/chamada | chamadas/s |
|---|---|---|
| PAN (analyze, 12 estados) | 3,88 | 257 mil |
| lPANCell (1 passo) | 0,60 | 1,67 milhão |
| PAL2vFusion v2 (3 sensores, NAP + ParaExtrctr) | 65,20 | 15 mil |
| PAL2v-PI (1 atualização) | 4,64 | 215 mil |
| ParaExtrctr (10 amostras) | 38,24 | 26 mil |

**Leitura (refeito com a fusão v2):** um ciclo completo fusão + controle leva ≈ 70 µs, ou seja, 0,7 % de um ciclo de 100 Hz (com a v1 eram 21 µs; a retirada iterativa com o ParaExtrctr dos demais custa 4× mais).
**H1 confirmada.** Arquivo: `results/e1_benchmark.json`.

### E2 — Fusão de 3 sensores de distância sob falhas (23/11/2026)
Configuração: ultrassom σ = 5 cm, LiDAR σ = 2 cm, IR σ = 8 cm, 50 Hz, 20 s. Falha no **LiDAR** (o mais
preciso, escolhido para não favorecer a IVW) entre 8 e 14 s. Monte Carlo com 30 sementes.

RMSE [cm] (média ± desvio), **PAL2vFusion v2** (NAP + ParaExtrctr, com I5; UD [0, 4] m):

| Cenário | Média | Mediana | IVW | ParaExtrctr | **PAL2v** | Rejeição do LiDAR na falha / falso alarme |
|---|---|---|---|---|---|---|
| S0 nominal | 3,2 ± 0,1 | 2,9 ± 0,1 | **1,8 ± 0,0** | 3,0 ± 0,1 | 3,0 ± 0,1 | – / 0,0 % |
| S1 travado | 19,5 ± 0,4 | 4,2 ± 0,1 | 47,2 ± 0,9 | 11,6 ± 0,2 | **3,7 ± 0,1** | 74 % / 0,1 % |
| S2 picos | 7,7 ± 0,5 | **3,2 ± 0,1** | 17,3 ± 1,3 | 5,6 ± 0,4 | **3,2 ± 0,1** | 27 % / 0,0 % |
| S3 deriva | 16,1 ± 0,1 | 4,4 ± 0,1 | 38,8 ± 0,1 | 10,0 ± 0,1 | **4,0 ± 0,1** | 78 % / 0,1 % |
| S4 dropout | 43,1 ± 0,1 | 4,4 ± 0,1 | 105,4 ± 0,0 | 24,1 ± 0,1 | **3,6 ± 0,1** | 100 % / 0,1 % |

Erro máximo [cm] (PAL2v × mediana × IVW): S1 15,6 × 22,0 × 117,7; S2 12,6 × 17,4 × 120,2;
S3 18,5 × 22,7 × 124,0; S4 14,0 × 23,1 × 266,2. Nominal: PAL2v 10,7 × IVW 6,2.
Wilcoxon (RMSE, n = 30) PAL2v × mediana: S0 p = 1,3e−8 (mediana melhor por 0,1 cm); S1, S3 e S4 p = 1,9e−9
(PAL2v melhor nas 30 sementes); S2 p = 0,24 (empate). PAL2v × ParaExtrctr puro: S0 p = 0,59 (iguais: sem
falha a rede só aplica o ParaExtrctr); falhas p = 1,9e−9.

**Leitura para o paper (v2):**
- Com falha, a PAL2v pura tem RMSE **10 a 18 % menor que a mediana** (travado −14 %, deriva −10 %,
  dropout −18 %) e empata em picos. Tem **sempre o menor erro máximo** (−18 % a −39 % vs mediana) e é de 5×
  a 29× melhor que a IVW. Contra o ParaExtrctr puro, a rede reduz o RMSE de 1,8× a 6,7×: a retirada por
  contradição (NAP espacial/temporal) é o que faz o ParaExtrctr funcionar como fusor.
- **Preço no nominal:** 3,0 cm vs 1,8 cm da IVW. A v1 chegava a 1,9 cm porque ponderava por 1/σ², algo que a
  LPA2v pura não faz: o ParaExtrctr trata os sensores igualmente. Vai para as limitações do paper.
- Falso alarme ≤ 0,1 % (v1: 2,5 %).
- **H2 reformulada:** confirmada para robustez (RMSE e erro máximo com falha); **não** confirmada para
  precisão nominal.
Arquivos: `results/e2_fusion.json`, `results/e2_tabela.md`, `results/e2_fusao.png`.

### E3 — Controle de altitude de quadricóptero (23/11/2026)
Planta 1-DOF: m = 1,5 kg; b = 0,4 N·s/m; motor de 1ª ordem com τ = 0,05 s; T ∈ [0, 30] N; 100 Hz; 25 s.
Perturbação: Ornstein-Uhlenbeck (σ = 0,6 N, τ = 1 s) + rajada de +4 N em [17, 18] s.
Sensores: barômetro (σ = 0,30 m + deriva), LiDAR (σ = 0,03 m), GPS (σ = 0,50 m, 10 Hz com retenção).
Referência: 0 → 2 → 5 → 3 m. Falhas (cenário F): dropout do LiDAR em [10, 12] s (lê 8 m) e salto de +3 m
no GPS em [20, 21] s. Arranjos: A PID+IVW, B PID+mediana, C PID+PAL2vFusion, D PAL2v-PI+PAL2vFusion.

#### Rodada 1 (descartada; registrada por transparência)
Sintonia por grade de 100 combinações (PID: kp ∈ 4…12, ki ∈ 1…4, kd ∈ 3…8; PAL2v-PI: kc ∈ 6…15, ki ∈ 1…4,
td ∈ 0,3…1,0, E = 2). Fusão com tol = 4σ + 0,2.

| Arranjo | IAE N | IAE F | Erro máx. falhas F [m] | Sobressinal [%] |
|---|---|---|---|---|
| A PID+IVW | 5,7 | 16,4 | 5,00 | 16 |
| B PID+mediana | 7,1 | 7,8 | 0,64 | 22 |
| C PID+PAL2vFusion | 7,6 | 7,9 | 0,43 | 21 |
| D PAL2v-PI+PAL2vFusion | 12,7 | 13,8 | 1,56 | 55 |

Problemas diagnosticados:
- **I2. Falso alarme do sensor mais preciso.** Medido: no nominal, a fusão rejeitava o LiDAR em 17,7 % das
  amostras. Causa: o consenso (mediana) costuma cair no barômetro ou no GPS (σ ≈ 0,3–0,5 m), mas a tolerância
  do LiDAR era 4·0,03 + 0,2 = 0,32 m, ou seja, não considerava a incerteza do próprio consenso. Isso explica
  o esforço de controle 3× maior em C. **Correção com base teórica (propagação de incerteza):**
  tolᵢ = k·√(σᵢ² + σ_c²), com σ_c = mediana(σ) e k = 4. Virou o construtor padrão `PAL2vFusion.from_sigma` e
  foi aplicado **igualmente** no E2 e no E3. Rejeição nominal após a correção: LiDAR 0,8 %, barômetro 2,1 %,
  GPS 1,7 %.
- **I3. Grade de sintonia estreita.** Os ótimos caíram na **borda** da grade para os dois controladores
  (PID kp = 12; PAL2v-PI kc = 15), logo a comparação não era conclusiva. **Correção:** busca aleatória
  log-uniforme com o **mesmo orçamento** (200 avaliações × 5 sementes de sintonia) em faixas largas:
  PID kp ∈ [1, 60], ki ∈ [0,1, 15], kd ∈ [0,3, 30]; PAL2v-PI kc ∈ [1, 120], ki ∈ [0,1, 15], td ∈ [0,05, 4],
  E ∈ [0,3, 6]. *Limitação:* o PAL2v-PI tem um parâmetro a mais (E).

#### Rodada 2 (fusão v1, com mediana e média ponderada — superada pela I4; NÃO usar no paper)
Sintonia (busca aleatória, 200 avaliações cada): PID kp = 37,09, ki = 0,242, kd = 12,53 (IAE de sintonia 4,30);
PAL2v-PI kc = 117,8, ki = 0,503, td = 0,756, E = 5,31 (IAE de sintonia 4,56).

**Nominal** (média ± desvio, 30 sementes)

| Arranjo | IAE [m·s] | Sobressinal [%] | Acomodação [s] | σ(dT/dt) [N/s] |
|---|---|---|---|---|
| A PID+IVW | **4,3 ± 0,1** | **2,0 ± 1,2** | **1,47 ± 0,99** | 1134 ± 17 |
| B PID+mediana | 6,7 ± 0,4 | 15,2 ± 6,2 | 5,89 ± 0,19 | 1609 ± 30 |
| C PID+PAL2vFusion | 4,4 ± 0,1 | 3,5 ± 1,9 | 3,18 ± 1,63 | 1126 ± 18 |
| D PAL2v-PI+PAL2vFusion | 4,7 ± 0,1 | 5,3 ± 1,7 | 4,10 ± 1,66 | **805 ± 16** |

**Com falhas de sensor**

| Arranjo | IAE [m·s] | Erro máx. nas falhas [m] | Sobressinal [%] | σ(dT/dt) [N/s] |
|---|---|---|---|---|
| A PID+IVW | 14,6 ± 0,2 | 5,00 ± 0,00 (**queda ao solo**) | 17,0 ± 4,3 | 1041 ± 17 |
| B PID+mediana | 7,4 ± 0,5 | 0,68 ± 0,24 | 15,3 ± 6,1 | 1607 ± 33 |
| C PID+PAL2vFusion | **4,7 ± 0,2** | 0,30 ± 0,16 | **8,0 ± 5,9** | 1199 ± 20 |
| D PAL2v-PI+PAL2vFusion | 5,0 ± 0,2 | **0,29 ± 0,15** | 8,7 ± 5,0 | **926 ± 19** |

Wilcoxon (IAE, pareado, n = 30): todas as diferenças contra D têm p = 1,9e−9 (as 30 sementes na mesma direção).

**Leitura para o paper:**
1. **A fusão PAL2v é a contribuição principal e a hipótese H3 se confirma na percepção.** Com falhas, C vs A:
   IAE −68 % (4,7 vs 14,6) e erro máximo 0,30 m vs 5,0 m. **Com IVW o drone cai ao solo** durante o dropout
   do LiDAR (o sensor lê 8 m, o controlador corta o empuxo). C vs B (mediana): IAE −36 % e erro máximo −56 %.
   No nominal, C ≈ A (4,4 vs 4,3): depois da correção I2, o custo da robustez é desprezível.
2. **O controlador PAL2v-PI não superou o PID em IAE** (+5 a 7 %, diferença pequena, porém consistente), mas
   reduziu o **esforço de controle em 29 % (nominal) e 23 % (falhas)**, o que significa menos variação de empuxo,
   menor desgaste dos motores e menos consumo. É um *trade-off* honesto, coerente com a atenuação por contradição
   (seção 3.2). Formular H3 assim no paper: "desempenho comparável com menor esforço".
3. Acomodação: C/D são mais lentos que A no nominal (3,2/4,1 s vs 1,5 s), com grande variância.
   Investigar (possível chaveamento ocasional de pesos na fusão).
4. **Atenção:** kc (117,8) e E (5,31) do PAL2v-PI ficaram perto do limite superior da busca. Como o ganho
   efetivo é kc/E ≈ 22 (em faixa interna), o efeito tende a ser pequeno, mas é preciso confirmar com uma busca
   ampliada (pendente, mantendo o orçamento igual para o PID).

#### Rodada 3 (válida, 23/11/2026): fusão v2 (LPA2v pura, com I5) + arranjo E (PI híbrido do CEP 2019)
Sintonia (busca aleatória, 200 avaliações cada, sementes 100–104, com a PAL2vFusion v2 na malha):
PID kp = 37,09, ki = 0,242, kd = 12,53; PAL2v-PI kc = 117,8, ki = 0,503, td = 0,756, E = 5,31;
PI híbrido CEP 2019 Kp = 4,83, Ki = 0,015 (**Ki na borda inferior** da faixa [0,01; 100]).

**Nominal** (média ± desvio, 30 sementes)

| Arranjo | IAE [m·s] | Sobressinal [%] | Acomodação [s] | σ(dT/dt) [N/s] |
|---|---|---|---|---|
| A PID+IVW | **4,3 ± 0,1** | **2,0 ± 1,2** | **1,47 ± 0,99** | 1134 ± 17 |
| B PID+mediana | 6,7 ± 0,4 | 15,2 ± 6,2 | 5,89 ± 0,19 | 1609 ± 30 |
| C PID+PAL2vFusion | 7,1 ± 0,4 | 19,6 ± 5,7 | 5,85 ± 0,26 | 1557 ± 26 |
| D PAL2v-PI+PAL2vFusion | 7,2 ± 0,4 | 20,4 ± 5,2 | 5,84 ± 0,31 | 1415 ± 26 |
| E PI híbrido CEP 2019+PAL2vFusion | 25,9 ± 4,1 | 55,2 ± 11,3 | 5,99 ± 0,00 | **128 ± 4** |

**Com falhas de sensor**

| Arranjo | IAE [m·s] | Erro máx. nas falhas [m] | Sobressinal [%] | σ(dT/dt) [N/s] |
|---|---|---|---|---|
| A PID+IVW | 14,6 ± 0,2 | 5,00 ± 0,00 (**queda ao solo**) | 17,0 ± 4,3 | 1041 ± 17 |
| B PID+mediana | 7,4 ± 0,5 | 0,68 ± 0,24 | 15,3 ± 6,1 | 1607 ± 33 |
| C PID+PAL2vFusion | **7,4 ± 0,5** | **0,44 ± 0,12** | 19,9 ± 5,7 | 1575 ± 24 |
| D PAL2v-PI+PAL2vFusion | 7,5 ± 0,5 | 0,45 ± 0,12 | 20,6 ± 5,1 | 1440 ± 24 |
| E PI híbrido CEP 2019+PAL2vFusion | 26,3 ± 4,0 | 1,86 ± 0,31 | 55,7 ± 10,9 | 139 ± 5 |

Wilcoxon C × B (PAL2v × mediana, mesmo PID, pareado, n = 30):
- Nominal: IAE 7,07 × 6,67, p = 4,4e−6 (mediana melhor; C < B em 3/30); esforço −3 %, p = 2,6e−8.
- Falhas: IAE 7,38 × 7,44, p = 0,60 (**empate**); erro máximo 0,44 × 0,68 m, **−35 %, p = 5,0e−5**
  (C < B em 25/30); esforço −2 %, p = 4,4e−6.
Wilcoxon contra D: A, E p = 1,9e−9; B p = 0,94 (falhas); C p = 3,8e−4 (falhas).

**Leitura para o paper (rodada 3):**
1. **Percepção sob falha (H3):** a fusão LPA2v pura evita a queda ao solo que a IVW provoca (IAE −49 %,
   erro máximo 0,44 m × 5,0 m) e, contra a mediana, empata em IAE e **reduz o erro máximo em 35 %**, a métrica
   de segurança mais relevante para um VANT.
2. **Preço no nominal:** IAE 7,1 × 4,3 da IVW (+65 %) e × 6,7 da mediana (+6 %). Mesma causa do E2: o
   ParaExtrctr não distingue o LiDAR (σ = 3 cm) do GPS (σ = 50 cm), e o PV fica com ≈ 0,2 m de ruído.
   É a principal limitação da v2 e o próximo problema a resolver (ver próximos passos).
3. **PAL2v-PI × PID** (D × C): IAE igual em falhas (+1 %), esforço de controle −9 % (nominal e falhas).
   A vantagem de esforço caiu (era −23 a −29 % com a fusão v1, que entregava um PV menos ruidoso).
4. **PI híbrido do CEP 2019 (E)** não serve para a altitude do drone: IAE 3,6× maior que o do PID e
   sobressinal de 55 %. É esperado: é um PI sem ação derivativa, projetado e validado em controle de nível
   (processo de 1.ª ordem), e a altitude é quase um duplo integrador. O esforço baixíssimo (128 N/s) mostra
   que a sintonia fugiu para ganhos pequenos, com Ki na borda inferior. Registrar como limite de aplicação
   da estrutura original, não como defeito do método. Pergunta ao orientador: existe versão PID ou com
   derivada paraconsistente desse controlador?
5. Acomodação: B, C e D ≈ 5,9 s (não acomodam na faixa de 2 % por causa do ruído do PV).

Arquivos: `results/e3_altitude.json` (inclui o histórico completo da sintonia), `results/e3_tabela.md`,
`results/e3_altitude.png`, `results/e3_log.txt`.

**[v1, superado pela I4] E2 refeito com a regra `from_sigma` (I2):** S0 1,9 ± 0,1 cm (IVW 1,8); S1 3,3; S2 2,2; S3 3,5; S4 3,2 cm.
Falso alarme 2,5 % (antes 3,0 %); detecção na falha 79 / 29 / 89 / 100 %. As conclusões do E2 não mudam.

### T1 — nós ROS 2 com o simulador de altitude 1-DOF (23/11/2026, Ubuntu 24.04 + ROS 2 Rolling)
Projeto copiado do NTFS para `~/Desktop/MESTRADO/MESTRADO - ALE/LPA2v_ROS`. ROS 2 Rolling + Gazebo já
instalados na máquina; `install_ubuntu.sh` não foi usado (corrigido um `\n` literal no `apt install`).
O Python do ROS é o do sistema (3.12): o micromamba tem de sair do PATH antes de `colcon`/`ros2`.
`colcon build` OK (lpa2v_msgs, lpa2v_ros). `altitude_demo.launch.py fault:=true`: LiDAR rejeitado em
10–12 s ([1], ≈201 msgs a 100 Hz) e GPS em 20–21 s ([2], ≈99 msgs); segue 0 → 2 → 5 → 3 m sem cair;
|real − fundida| ≤ 0,66 m (coerente com o arranjo D do E3: 0,45 ± 0,12 m nas falhas); nó de fusão ≈25 % de CPU.
Pendente: latência `ros2 topic delay` e figura do T1.

### E4 — TurtleBot3 no Gazebo, desvio reativo com fusão sob falha (23/11/2026) — H4
**Por quê:** levar o E2 para malha fechada com física e colisão reais: o método de fusão decide quando o
robô freia, então um erro de fusão vira colisão medida por sensor de contato, não só RMSE.

**Configuração** (pacote `ros2_ws/src/lpa2v_sim`):
- Robô: TurtleBot3 Burger (modelo da ROBOTIS, Apache-2.0, `turtlebot3_gazebo` 2.3.7) copiado para
  `models/turtlebot3_lpa`, com: LDS sem ruído e alcance mínimo 0,075 m (abaixo disso o sensor enxerga a
  própria carcaça); sensor auxiliar `front_ranger` (gpu_lidar, ±15°, 31 raios, 50 Hz, sem ruído) no mesmo
  ponto do LDS; sensor de contato na caixa do corpo (`base_collision`).
- Arena 5 × 5 m com 6 obstáculos fixos (`worlds/e4_arena.sdf`); física 2 ms; rtf fixado em 2,5 (headless).
- Grandeza medida: menor distância livre no setor frontal de ±15° a partir do centro do LDS.
  Verdade = `front_ranger` sem ruído. Sensores (nó `range_sensors`): sonar (20 Hz, σ = 0,05 m) e IR
  (20 Hz, σ = 0,08 m) emulados sobre a verdade; LiDAR = setor do LDS (5 Hz, como o LDS-01 real, σ = 0,02 m).
  σ iguais aos do E2. Ruído e falhas injetados com semente (reprodutível); clip em [0; 3,5] m.
- Falhas no LiDAR em 30–75 s (iguais ao E2): S1 travado, S2 picos (p = 0,15 por amostra, ±0,5–1,5 m),
  S3 deriva (+0,25 m/s), S4 dropout (= 3,5 m). Duração 90 s.
- Fusão a 20 Hz: `pal2v_fusion` (lpa2v_ros) com `from_sigma(σ, 0, 3,5, max_rate = 1,0 m/s, dt = 0,05)`;
  max_rate cobre o giro no lugar (a distância frontal salta quando um obstáculo entra no setor); limite
  temporal do LiDAR ≈ 0,16 m, ainda abaixo dos picos. Comparação: `baseline_fusion` (média, mediana, IVW,
  ParaExtrctr), mesma interface.
- Controle (`avoid_controller`, 20 Hz): v = 0,20·sat((d − 0,30)/(0,80 − 0,30)); se d < 0,40 gira à
  esquerda a 0,8 rad/s até d > 0,80. Só usa a distância fundida.
- Métricas (`experiments/e4_analysis.py`): episódios de colisão, tempo encostado, distância real mínima,
  distância percorrida (pose real do Gazebo), RMSE na falha, detecção/falso alarme (PAL2v); malha aberta
  pareada (os 5 métodos sobre os mesmos dados de sensor). 5 métodos × 5 cenários × 10 sementes.
- Execução: `experiments/e4_gazebo.py` (retoma; encerra cada rodada com SIGKILL no grupo, porque o
  `parameter_bridge` dá segfault com SIGINT e o Ubuntu abriria um aviso do apport por rodada).

**Piloto (S4 dropout em 15–45 s, semente 0):** Média e IVW batem (2 colisões, ≈21–23 s encostados, primeiro
contato em 22–24 s); PAL2vFusion 0 colisões, distância mínima 0,33 m, LiDAR rejeitado em 99 % da falha.
Evidências: `results/evidencias/` (prints do Gazebo, `e4_piloto_dropout.png`, `e4_painel_S4_dropout.png`).

**Notas:** (1) rtf 4 perdeu ≈4 % das amostras do logger; rtf 2,5 perde < 1 %. (2) Pose real: o ros_gz_bridge
(Rolling) entrega `Pose_V → TFMessage` com nomes vazios; usa-se a 1.ª transformada (o modelo `tb3`). As
primeiras rodadas do lote saíram sem x,y e serão refeitas. (3) Falso alarme da PAL2v no nominal ≈5 %, ligado
aos saltos de cena no giro e ao atraso do LDS a 5 Hz (ver resultados).

### E5 — PX4 SITL (x500 + LiDAR para baixo) no Gazebo, altitude por fusão (em preparação) — H4
**Por quê:** repetir o E3 (altitude com baro + LiDAR + GPS) num multirrotor 6-DOF com o piloto automático real.
**Configuração** (pacote `ros2_ws/src/lpa2v_px4`):
- PX4-Autopilot v1.16.0-alpha2-441 (`~/PX4-Autopilot`), airframe 4016 `gz_x500_lidar_down` (LiDAR LW20 para
  baixo), Gazebo Harmonic (gz 8) em ambiente limpo (`scripts/px4_sitl.sh`, modo `PX4_GZ_STANDALONE`), porque
  o PX4 foi compilado contra o Harmonic do sistema e o ROS Rolling traz o Jetty (gz 10).
- Ponte: agente Micro-XRCE-DDS v2.4.3 (`~/.local/bin`) + `px4_msgs` gerado das mensagens do próprio clone
  do PX4 (`~/px4_ros_ws`). Alteração no PX4: `dds_topics.yaml` passa a exportar `vehicle_air_data`,
  `distance_sensor` e `vehicle_local_position_groundtruth`.
- `alt_sensors`: altura relativa à decolagem (zero calibrado em solo, 3 s), LiDAR corrigido pela inclinação.
  Falhas injetadas na camada LPA2v: S1 LiDAR travado, S3 deriva, S4 dropout (8 m, como no E3) em 8–18 s
  (voo a 2 m), S5 salto de +3 m no GPS em 25–35 s.
- `offboard_alt`: referência 0 → 2 → 5 → 3 m (t = 0, 20, 40 s), malha P (kp = 0,8) que comanda a velocidade
  vertical ao PX4 em offboard usando só a altitude fundida; x, y retidos.
- **Limitação:** no Gazebo do PX4 o comando `failure` (injeção de falha no piloto) não está implementado
  para baro/LiDAR/GPS; o EKF2 vê os sensores sãos e aparece só como referência.

**Preparação do ambiente (23/11/2026), problemas e correções:**
1. Build antigo do PX4 tinha arquivos de root (um `sudo make` de 03/2025) → build movido para
   `build/px4_sitl_default.old_root` e refeito do zero. Com o micromamba no PATH o CMake misturou o protobuf
   do micromamba com o do sistema → build com PATH limpo e Python do sistema (+ `kconfiglib`,
   `pyros-genmsg`, `cerberus` via `pip --user --no-deps`).
2. Com Harmonic (8) e Ionic (9) instalados, o `gz` de linha de comando dos scripts do PX4 usava o Ionic e não
   via o servidor → `GZ_CONFIG_PATH=~/.gz_harmonic_config` (só os .yaml do Harmonic).
3. Bug do PX4 v1.16-alpha: em `PX4_GZ_STANDALONE`, `gz_command` fica vazio e o rcS trava esperando o mundo
   → o próprio PX4 sobe o Gazebo (modo normal).
4. Parâmetros para voo autônomo sem GCS/RC (`NAV_DLL_ACT=0`, `NAV_RCL_ACT=0`, `COM_RCL_EXCEPT=4`) aplicados
   pelo `px4-param` depois do rcS (antes disso o rcS os sobrescreve) e conferidos.
5. **`Tools/simulation/gz/models/x500/model.sdf` estava editado localmente** (03/2025): os 4 plugins de motor
   tinham virado 1 com texto de exemplo → drone armava mas não decolava. Restaurado com `git checkout`
   (cópia da versão editada em `model.sdf.bak_lpa2v`).

**Voos piloto (`results/e5_piloto/`):**
- Nominal (PAL2v): segue 0 → 2 → 5 → 3 m. Ruído medido em voo (t > 8 s, vs verdade): baro σ = 0,14 m
  (viés +0,04), LiDAR σ = 0,004 m, GPS σ = 0,04 m, fusão σ = 0,04 m, EKF2 σ = 0,05 m (viés −0,04).
  σ da fusão no lote: baro 0,15; LiDAR 0,02 (piso); GPS 0,05 m.
- S4 dropout do LiDAR (8 m) em 8–18 s a 2 m: **Média → o drone desce ao chão em ~2 s** (fusão em 2,7 m com o
  drone a 0 m). **PAL2v → LiDAR rejeitado em toda a falha, drone mantido em 1,5–2,0 m.**
- Num voo, aos 44–48 s o PX4 acusou `Accel #0 fail: TIMEOUT` (acelerômetro simulado não chegou), o EKF2
  divergiu (estimou subida enquanto o drone caía) e o drone caiu com os nossos sensores corretos. Repetido
  sem o problema. Atribuído a pico de carga da máquina (E4 em paralelo).
  **Critério de integridade:** voo com timeout de sensor simulado no log do PX4 é marcado INVALIDO (artefato
  do simulador, não do experimento) e refeito (até 3 tentativas); logs de todos os voos ficam em
  `results/e5_runs/logs/`.
- **Taxa de voos inválidos (lote, 23/11):** 30–50 % das tentativas, e **não depende da carga**: com o E4
  pausado (carga 5) a taxa foi a mesma ou maior que com carga 17. O timeout do acelerômetro simulado aparece
  em instantes variados, de 9 s antes até 49 s depois do armamento. Em vários desses voos o EKF2 divergiu de
  verdade (erro de 9 a 55 m), o que confirma o critério. Nos 11 primeiros inválidos, a distribuição por método
  foi parecida: IVW 3, ParaExtrctr 3, Média 2, PAL2v 2, Mediana 1. Por cenário: S4 6, S3 4, S1 1, nenhum no S0.
  O descarte não favorece nenhum método, mas a contagem deve ser reportada no artigo como ameaça à validade.
  Atenção: a taxa cresceu ao longo do lote (S0 0/5 → S4 6/11). Isso pode ser efeito do cenário (manobras
  bruscas e toques no chão sob falha) ou de algo que se acumula no tempo. O S0 da semente 1 vai separar as
  duas hipóteses. **Resultado:** o S0 da semente 1 teve 2 inválidos em 7 tentativas, e o S5 da semente 0
  teve só 1 em 6. O artefato aparece também sem falha injetada e parece aleatório, sem relação com o cenário.
  A taxa acumulada ficou estável em ~31 % (14 de 45 tentativas).
  **Causa provável, achada às 17:12:** throttling térmico do notebook, com x86_pkg_temp de 82 °C e os
  8 núcleos presos em 1,2 GHz (máximo de 4,6 GHz), ligado na tomada, com turbo habilitado e mais de 700 mil
  eventos de throttle de pacote. Nas 6 tentativas anteriores a taxa de inválidos foi de 100 %, e 2 voos
  esgotaram as 3 tentativas. Isso explica por que pausar o E4 não ajudou: o clock baixo independe da carga do
  momento. O lote E5 foi pausado (43/125) para retomar com a CPU fria.
  Recomendação para o artigo: rodar o E5 com a máquina resfriada e registrar temperatura e clock por voo.
  Causa raiz em aberto: suspeita de sincronismo lockstep PX4 ↔ gz Harmonic. Não há servidor gz duplicado.

---

## 6. Ameaças à validade (manter atualizado)
- Simulação 1-DOF em Python: sem acoplamento atitude/altitude, sem efeito solo, sem saturação por bateria.
  Mitigação: E4/E5 em Gazebo + PX4 SITL.
- Modelos de falha sintéticos (travado, picos, deriva, dropout): são representativos, mas não esgotam os
  casos. Mitigação: usar logs reais (ex.: datasets PX4/ArduPilot com falhas) num trabalho futuro.
- Sintonia por grade: pode favorecer um controlador se a grade for melhor para ele. Mitigação: grades do
  mesmo tamanho, cobrindo faixas plausíveis, e sementes separadas.
- Parâmetros da fusão (tol, rate_tol) definidos por regra prática (4σ). Fazer análise de sensibilidade (pendente).

## 7. Próximos passos
1. **Precisão nominal sem média ponderada (prioridade):** levar ao orientador a pergunta de como incorporar
   a precisão do sensor de forma paraconsistente. Candidatos a testar, todos do grupo: (a) pré-filtrar cada
   sensor com a lPANCell / PANCLCTX (art. 13, SN Comp Sci 2023), com fator de aprendizagem por sensor;
   (b) UD/limites por sensor. Medir também o atraso que o filtro introduz na malha.
2. Sensibilidade: k ∈ {3, 4, 5} na fusão; busca ampliada para o PAL2v-PI (kc, E na borda) e para o PI
   híbrido (Ki na borda inferior).
3. E4 (Ubuntu): TurtleBot3 no Gazebo com desvio de obstáculos, fundindo LiDAR + sonar com falha, via `pal2v_fusion`.
4. E5 (Ubuntu): PX4 SITL (x500) com altitude/posição usando `pal2v_fusion` em baro/rangefinder/GPS.
5. Medir a latência fim a fim dos nós ROS 2 (tópico → tópico) com `ros2 topic delay` / tracing.
6. ~~Refazer o E1 com a fusão v2~~ feito (65 µs).

### Baseline Kalman χ² e cenário S6 (23/11/2026)

- **Kalman χ²** (`lpa2v_core/lpa2v/baselines.py`, método `kf_chi2` no `baseline_fusion`):
  - Filtro de Kalman 1D com estado posição + velocidade e aceleração branca de densidade espectral q.
  - Detecção e exclusão de falha por sensor: teste χ² da inovação normalizada (NIS), limiar χ²₁ 99 % = 6,635.
    Os sensores aceitos entram em atualizações sequenciais.
  - Se todos os sensores forem rejeitados por 3 passos seguidos, o filtro reinicializa na mediana das
    leituras. Sem isso ele travaria num degrau real da grandeza, como num giro do robô.
  - Publica `fusion_state.rejected`, o que permite medir detecção e falso alarme como na PAL2v.
  - Sintonia de q feita **só com dados nominais** (S0, sementes 0–1). Critério: menor RMSE, com empate
    dentro de 5 % resolvido pelo menor falso alarme. Resultado: **E4 q = 100, E5 q = 30.**
- **S6_duplo** (duas falhas simultâneas, combinando modos já usados):
  - E4: LiDAR em dropout (S4) e IR travado (S1), ambos em 30–75 s.
  - E5: LiDAR em dropout (S4) e salto de +3 m no GPS (S5), ambos em 8–18 s.
- Lotes ampliados para 6 métodos × 6 cenários: E4 com 360 rodadas, E5 com 180 voos. Análise do E5 em
  `e5_analysis.py`.
- **Primeiras observações:**
  - Malha aberta no E5: o Kalman χ² é o melhor nas falhas **abruptas** (dropout 0,05 m, salto de GPS 0,00 m,
    contra 0,09 e 0,07 m da PAL2v). É o pior nas **graduais** (LiDAR travado 0,51 m, deriva 1,44 m, contra
    0,13 e 0,09 m da PAL2v): o LiDAR, de σ pequeno, arrasta o estado junto com a falha, e o NIS não cresce.
  - Prévia do S6 offline, com as falhas injetadas sobre os dados nominais:
    - E5: PAL2v 0,50 m; Mediana 3,00; Média 3,03; Kalman χ² 0,11.
    - E4: PAL2v 0,64 m; Mediana 0,72; Kalman χ² 0,63.
  - Teste em malha fechada, E4 S6 com o Kalman: as duas falhas foram detectadas, mas a reinicialização na
    mediana pegou o IR travado, o filtro passou a seguir o IR e o robô colidiu.

### E4 — lote final (23/11/2026, 22:25): 360/360 rodadas, 10 sementes × 6 métodos × 6 cenários

Tabelas: `experiments/results/e4_tabela.md`, `e4_gazebo.json`, `e4_colisoes.png`, `e4_series.png`.
- **Uma falha (S1, S3, S4):** a PAL2v e a Mediana tiveram 0 % de rodadas com colisão. A Média, a IVW e o
  ParaExtrctr tiveram 100 %, com ~38 s encostados (p = 0,002 contra a PAL2v). O Kalman χ² teve 100 % no S1 e
  no S3 (LiDAR rejeitado em 0 % das amostras: falha gradual, o NIS não cresce) e 40 % no S4.
- **Detecção do LiDAR pela PAL2v:** 73 % das amostras no S1, 96 % no S3, 99 % no S4; falso alarme de ~4 %.
- **S6_duplo (LiDAR em dropout + IR travado):** **a PAL2v falha** (100 % de colisões), como a Média, a
  Mediana, a IVW e o ParaExtrctr. Ela rejeitou o LiDAR em 100 % das amostras, mas ficou com o IR travado
  contra o sonar. O Kalman χ² teve 50 %. Com 2 de 3 sensores defeituosos e um deles travado (temporalmente
  coerente), não sobra maioria sã. Esse é um limite a discutir no artigo.
- **Malha aberta, RMSE na falha:** a Mediana ≤ PAL2v em todos os cenários de uma falha (diferenças de
  0,01–0,04 m). A PAL2v supera a Média, a IVW, o ParaExtrctr e o Kalman χ² nos cenários de uma falha.
- **Nota técnica:** a rodada `S2_picos/pal2v_s1` da 1ª passada saiu com o robô parado (o controlador não
  subiu); foi descartada e refeita. O executor agora detecta esse caso.

### E5 — lote final (24/11/2026, 02:15): 180/180 voos, 5 sementes × 6 métodos × 6 cenários

Tabelas: `experiments/results/e5_tabela.md`, `e5_px4.json`, `e5_series.png`. Tentativas no log: 238, das quais
58 INVALIDO (artefato "Accel #0 fail" do simulador), todas refeitas; nenhum voo esgotou as 3 tentativas.
- **Toque no chão (% dos voos):** S3 deriva — PAL2v 0, Mediana 20, IVW 80, **Kalman χ² 100**; S4 dropout — PAL2v 0,
  Mediana 0, Kalman 0, Média/IVW/ParaExtrctr 100; **S6 duplo — PAL2v 0**, Kalman 60, Média/Mediana/IVW/ParaExtrctr 100.
- **RMSE da fusão na falha [m], PAL2v × Mediana × Kalman χ²:** S1 0,11 × 0,09 × 1,10; S3 0,09 × 0,12 × 1,44;
  S4 0,08 × 0,14 × 0,05; S5 0,07 × 0,11 × 0,08; S6 1,87 × 3,01 × 2,07. Nominal 0,04 × 0,02 × 0,01.
- Detecção da PAL2v: S1 15 %, S3 76 %, S4 100 %, S5 100 %; falso alarme 0,1 %. Kalman: 0 % no S1/S3 (falha gradual),
  100 % no S4, 99 % no S5 com 11 % de falso alarme.
- **S6 no drone (ao contrário do robô):** a PAL2v não deixou o drone tocar o chão em nenhum voo (alt. mín. 1,57 m),
  mesmo sem isolar os dois sensores ao mesmo tempo (detecção conjunta 0 %); erro grande (1,87 m) mas seguro.
- **Estatística:** com n = 5, o menor p possível do Wilcoxon pareado é 0,0625 (todas as 5 sementes na mesma
  direção). Reportar como "5/5 sementes" e tamanho de efeito; para p < 0,05 seriam necessárias ≥ 6 sementes.

### Auditoria de integridade do E5 e prints próximos (24/11/2026)
- **Segundo artefato do simulador: "Preflight Fail: Battery unhealthy" → "Failsafe activated"**, de 5 a 8 s após armar.
  Foi achado nas capturas de tela: num voo de captura (Média, S6) ele impediu o rearme depois do pouso
  provocado pela falha, e o voo foi descartado. O executor do lote só checava sensores (Accel/Gyro/Baro/Mag).
- **Auditoria dos 180 voos válidos:** o aviso apareceu em 9. Em 7 deles não houve troca de modo, pouso nem
  desarme, ou seja, nenhum efeito no voo. Nos outros 2 (S6 IVW s3: "Attitude failure" → blind land; S6
  ParaExtrctr s2: desarme aos 57 s), o failsafe veio depois de o drone bater no chão por causa do próprio
  método. São métodos que já têm 100 % de toque no chão nesse cenário, então as tabelas não mudam.
- `e5_screenshots.py` agora apaga o log da captura anterior antes de cada voo (antes, o grep pegava logs
  antigos e marcava "artefato" por engano) e inclui "Battery unhealthy" na checagem. `run_prints_e5_retry.sh`
  refaz a captura até 3 vezes. O critério do lote (`e5_px4.py`) foi mantido como estava, para o código
  continuar sendo o que gerou os dados; a auditoria virou o script `e5_audit_failsafe.py` (`results/e5_auditoria_failsafe.md`:
  9 voos, 4 com aviso de bateria e 5 de atitude). Para um lote novo, avaliar incluir "Battery unhealthy" no critério.
- Prints próximos: `e4_screenshots.py` (câmera a ~0,8 m atrás do robô, rastro no chão, raios fundido × real),
  `e5_screenshots.py` (câmera a 1,9 m do drone, mirando nele), painéis em `evidence_panels.py` →
  `results/evidencias/painel_e{4,5}_{S4_dropout,S6_duplo}.png`.

### Repositório e pacote de dados (24/11/2026)
- `lpa2v_core` virou pacote `ament_python` do workspace (`ros2_ws/src/lpa2v_core`, com atalho na raiz):
  o `colcon build` o instala e `lpa2v_ros`, `lpa2v_sim` e `lpa2v_px4` o declaram em `<exec_depend>`.
  Antes, dependia de `pip install -e` manual e não estava declarado. Conferido com `PYTHONNOUSERSITE=1`.
- Alteração do PX4 salva em `patches/`; `scripts/setup_px4.sh` refaz PX4, agente XRCE-DDS e px4_msgs nos commits
  usados; `scripts/env.sh` e `experiments/run_{offline,e4,e5}.sh` rodam cada ensaio; roteiro em `REPRODUCIBILIDADE.md`.
- Dados brutos: `dist/lpa2v_ros_dados_v1.0.tar.xz` (85 MB, SHA-256 em `dist/SHA256SUMS`), para o Zenodo.
  As análises refeitas a partir dele dão `e4_tabela.md` e `e5_tabela.md` idênticas byte a byte.
