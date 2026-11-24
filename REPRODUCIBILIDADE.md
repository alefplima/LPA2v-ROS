# Reprodutibilidade dos ensaios E1–E5

Este roteiro refaz, do zero, todos os números, tabelas e figuras do artigo. São dois caminhos:

- **A. Refazer as análises a partir dos dados publicados** (minutos): baixe o pacote do Zenodo
  ([DADOS.md](DADOS.md)) e rode os scripts de análise. Reproduz as tabelas exatamente.
- **B. Refazer as simulações** (~11 h de máquina): rode os lotes. Gazebo e PX4 SITL não são determinísticos
  bit a bit (escalonamento, fator de tempo real), então as rodadas refeitas dão resultados estatisticamente
  equivalentes, mas não idênticos. Ruído e falhas dos sensores, porém, são gerados com semente fixa.

## 1. Ambiente usado

| Item | Versão |
| --- | --- |
| Máquina | notebook Intel Core i7-8565U (4 núcleos/8 threads), 1 voo/rodada por vez |
| Sistema | Ubuntu 24.04.3 LTS, kernel 6.14 |
| ROS 2 | Rolling (pacotes de jan/2026: `rclpy` 10.0.4, `ros_gz_sim` 3.0.5) |
| Python | 3.12.3 do sistema; numpy 1.26.4, scipy 1.11.4, matplotlib 3.6.3, Pillow 10.2.0 |
| E4 | Gazebo Jetty (gz-sim 10.0.0, o do ROS Rolling); TurtleBot3 Burger de `turtlebot3_gazebo` 2.3.7 (cópia ajustada no repositório) |
| E5 | Gazebo Harmonic (gz-sim 8.10.0, `gz-harmonic` 1.0.0); PX4-Autopilot `9ac03f03eb` (v1.16.0-alpha2-441) com `patches/px4_dds_topics_vehicle_air_data.patch`; airframe 4016 `gz_x500_lidar_down`; Micro-XRCE-DDS Agent v2.4.3; `px4_msgs` `7a079b5` |

O micromamba/conda **não** pode estar no PATH: o ROS usa o Python do sistema, e o protobuf do conda quebra o
build do PX4. `scripts/env.sh` limpa o PATH e carrega o ambiente.

Ubuntu 24.04 com ROS 2 Jazzy (que usa o Gazebo Harmonic) deve funcionar e simplificaria o E5, mas **não foi
testado**. Com outra versão, registre-a junto dos resultados.

## 2. Instalação

```bash
git clone https://github.com/alefplima/LPA2v-ROS.git && cd LPA2v-ROS
bash install_ubuntu.sh              # ROS 2, ros_gz, Gazebo; colcon build; 26 testes do núcleo
bash scripts/setup_px4.sh           # só para o E5: PX4 no commit usado + patch, agente XRCE-DDS, px4_msgs
```

Verificação: `source scripts/env.sh && ros2 pkg list | grep lpa2v` lista `lpa2v`, `lpa2v_msgs`, `lpa2v_ros`,
`lpa2v_sim` e `lpa2v_px4`, e `colcon test --packages-select lpa2v` dá 26 testes sem falha.

## 3. Ensaios, sementes e saídas

| Ensaio | Comando | Sementes | Tempo | Saídas (`experiments/results/`) |
| --- | --- | --- | --- | --- |
| E1 custo | `run_offline.sh` | `random.Random(0)` | 1 min | `e1_benchmark.json` |
| E2 fusão offline | `run_offline.sh` | avaliação 0–29 | 2 min | `e2_fusion.json`, `e2_tabela.md`, `e2_fusao.png` |
| E3 altitude 1-DOF | `run_offline.sh` | sintonia 100–104, avaliação 0–29 | 5 min | `e3_altitude.json`, `e3_tabela.md`, `e3_altitude.png` |
| E4 TurtleBot3 | `run_e4.sh` | 0–9 | ~6 h | `e4_runs/<cenário>/<método>_s<n>.csv`, `e4_gazebo.json`, `e4_tabela.md`, `e4_colisoes.png`, `e4_series.png` |
| E5 PX4 SITL | `run_e5.sh` | 0–4 | ~5 h | `e5_runs/...csv`, `e5_runs/logs/`, `e5_px4.json`, `e5_tabela.md`, `e5_series.png`, `e5_auditoria_failsafe.md` |
| Capturas | `run_prints.sh` (interface gráfica) | 0 | ~40 min | `evidencias/*.png`, `evidencias/painel_*.png` |

Os lotes retomam de onde pararam: uma rodada cujo CSV já existe é pulada. Rode os lotes com a máquina
ociosa, sem outro Gazebo aberto.

## 4. Do resultado ao artigo

| Artigo | Origem |
| --- | --- |
| Custo de 65 µs por ciclo | `e1_benchmark.json` |
| Validação offline (seção 5.1) | `e2_tabela.md` |
| Tabela 2 (E4, % com colisão), detecção e malha aberta | `e4_tabela.md`, `e4_gazebo.json` |
| Tabela 3 (E5, RMSE e toque no chão), detecção, Wilcoxon | `e5_tabela.md`, `e5_px4.json` |
| Figura 1 (reticulado) e Figura 2 (arquitetura) | `artigo/figuras/gera_figuras.py` |
| Figura 3 | `e4_colisoes.png` |
| Figuras 4, 5, 7 e 8 (capturas) | `run_prints.sh` → `evidence_panels.py` |
| Figura 6 | `e5_series.png` |
| Integridade do E5 (tentativas, inválidos) | `e5_runs/progresso.log`, `e5_auditoria_failsafe.md` |

## 5. Integridade do E5

- Um voo cujo log do PX4 tem timeout de sensor simulado (`Accel/Gyro/Baro/Mag #0 fail`) é marcado
  `INVALIDO` e refeito, até 3 tentativas (`e5_px4.py`, `SIM_ARTIFACTS`). No lote publicado foram 58 inválidos
  em 238 tentativas, sem relação com o método, e nenhum voo esgotou as tentativas.
- A taxa de inválidos cresce com o throttling térmico da CPU. Com a CPU acima de ~85 °C e o clock preso em
  ~1,2 GHz, quase todos os voos saem inválidos: deixe a máquina esfriar e mantenha-a na tomada.
- Depois do lote apareceu um segundo aviso do simulador, `Preflight Fail: Battery unhealthy` →
  `Failsafe activated`. O critério do lote **não** foi mudado, para que o código continue sendo o que gerou
  os dados. `e5_audit_failsafe.py` audita esses voos: no lote publicado foram 9 voos com aviso; em 7 não houve
  troca de modo, pouso nem desarme, e nos 2 restantes (S6, IVW e ParaExtrctr) o aviso veio depois de o drone
  já ter tocado o chão.

## 6. Problemas conhecidos do ambiente

| Sintoma | Causa | Solução no repositório |
| --- | --- | --- |
| PX4 não vê o mundo do Gazebo | `gz` de linha de comando pega o Ionic/Jetty em vez do Harmonic | `px4_sitl.sh` define `GZ_CONFIG_PATH` só com os .yaml do Harmonic |
| PX4 trava em `PX4_GZ_STANDALONE` | bug do v1.16-alpha (`gz_command` vazio) | o próprio PX4 sobe o Gazebo |
| Drone não decola em offboard | sem estação de solo/rádio | `px4_sitl.sh` ajusta `NAV_DLL_ACT`, `NAV_RCL_ACT`, `COM_RCL_EXCEPT` depois do rcS |
| x500 arma e não sai do chão | `models/x500/model.sdf` editado localmente | `git checkout` do modelo (o `setup_px4.sh` usa o commit limpo) |
| Avisos do apport a cada rodada do E4 | `parameter_bridge` dá segfault com SIGINT | `e4_gazebo.py` encerra o grupo com SIGKILL |
| `ImportError: lpa2v` | workspace não carregado | `source scripts/env.sh` |
