# LPA2v-ROS: Lógica Paraconsistente Anotada para ROS 2

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.24497841.svg)](https://doi.org/10.5281/zenodo.24497841)

Biblioteca da **Lógica Paraconsistente Anotada de dois valores (LPA2v / PAL2v)** para percepção e
controle em robôs móveis e drones. O núcleo é em Python puro, sem dependências, e há nós ROS 2 prontos.
O repositório traz também todos os ensaios do artigo *"Fusão paraconsistente de sensores redundantes com a
lógica PAL2v em ROS 2"* (E1–E5), com os scripts que geram cada tabela e figura.

## Componentes
| Pacote (`ros2_ws/src/`) | Conteúdo |
|---|---|
| `lpa2v_core` (pacote `lpa2v`) | NAP com a regra de indefinição (φE ≤ 0,25 ou d > 1), Para-Analisador de 12 estados, PANCd, ParaExtrctr, célula de aprendizagem/filtro PAL2v, **PAL2vFusion** (rede NAP + ParaExtrctr) e **PAL2v-PI**. Python puro, 26 testes. |
| `lpa2v_msgs` | mensagens `Evidence`, `PANState`, `FusionState` |
| `lpa2v_ros` | nós `para_analyzer`, `pal2v_fusion` (estado em `/diagnostics`), `pal2v_filter`, `pal2v_controller`, `altitude_sim` |
| `lpa2v_sim` | E4: TurtleBot3 no Gazebo, arena, sensores com falha injetada, métodos de referência, logger |
| `lpa2v_px4` | E5: PX4 SITL (x500 + LiDAR para baixo), sensores de altitude, controle offboard, logger |

`lpa2v_core/` na raiz é um atalho para `ros2_ws/src/lpa2v_core/`.

## Como a biblioteca entra no ROS 2
O núcleo `lpa2v` é um pacote `ament_python` do próprio workspace. O `colcon build` o compila e instala junto
com os demais, e os pacotes `lpa2v_ros`, `lpa2v_sim` e `lpa2v_px4` o declaram como `<exec_depend>`. Os nós
fazem só `from lpa2v import PAL2vFusion`; toda a lógica fica no núcleo, testado fora do ROS.

```bash
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
# limites do E4: PAL2vFusion.from_sigma([0.05, 0.02, 0.08], 0.0, 3.5, max_rate=1.0, dt=0.05)
ros2 run lpa2v_ros pal2v_fusion --ros-args -p input_topics:="[sonar, lidar, ir]" \
  -p vmin:=0.0 -p vmax:=3.5 -p ct_lim:="[0.1078, 0.0942, 0.1078]" -p rate_lim:="[0.0951, 0.0466, 0.1436]"
```
Os launch files dos ensaios calculam `ct_lim` e `rate_lim` com `from_sigma` (ver `lpa2v_sim/launch/e4.launch.py`).

Fora do ROS, o mesmo pacote se instala com pip:
```bash
pip install ./lpa2v_core
```
```python
from lpa2v import PAL2vFusion
fus = PAL2vFusion.from_sigma([0.05, 0.02, 0.08], vmin=0.0, vmax=4.0, max_rate=0.6, dt=0.02)
fus.update([2.00, 2.00, 2.00])
out = fus.update([2.01, 3.99, 2.03])          # sensor 1 em dropout
print(out.value, out.rejected, out.labels)    # 2.02 [1] ['t', '⊤', 't']
```

## Reproduzir o artigo
Passo a passo, versões exatas e tempo de cada etapa: **[REPRODUCIBILIDADE.md](REPRODUCIBILIDADE.md)**.
Dados brutos (CSVs de todas as rodadas e voos, logs do PX4, capturas): **[DADOS.md](DADOS.md)** (Zenodo).

```bash
bash install_ubuntu.sh                  # ROS 2 + Gazebo + workspace (Ubuntu 24.04)
bash experiments/run_offline.sh         # E1–E3, sem ROS (minutos)
bash experiments/run_e4.sh              # E4, TurtleBot3 no Gazebo (~6 h)
bash scripts/setup_px4.sh               # PX4 no commit usado + patch
bash experiments/run_e5.sh              # E5, PX4 SITL (~5 h)
```

## Como citar
Software: DOI [10.5281/zenodo.24497841](https://doi.org/10.5281/zenodo.24497841) (versão 1.0.0, usada no artigo);
[10.5281/zenodo.24497840](https://doi.org/10.5281/zenodo.24497840) aponta sempre para a versão mais recente.
Ver [CITATION.cff](CITATION.cff).

## Licença
Apache-2.0 (ver [LICENSE](LICENSE) e [NOTICE](NOTICE)). O modelo do TurtleBot3 em
`ros2_ws/src/lpa2v_sim/models/turtlebot3_lpa` deriva do `turtlebot3_gazebo` 2.3.7 da ROBOTIS (Apache-2.0).

Autor: Alessandro Ferreira Paz Lima (UNISANTA).
