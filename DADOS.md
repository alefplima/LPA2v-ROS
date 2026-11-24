# Dados dos ensaios

Os dados brutos não ficam no git (1,2 GB). Estão no Zenodo:

- **Arquivo:** `lpa2v_ros_dados_v1.0.tar.xz` (85 MB; 1,19 GB descomprimido)
- **DOI:** 10.5281/zenodo.XXXXXXX *(preencher após o depósito)*
- **SHA-256:** `72052ee7dd9c57bb4ffaa096f1a727ba7a8cd1ef56e5eb2c912ca7bef8a209af`
- **Licença dos dados:** CC BY 4.0

Para usar, extraia dentro de `experiments/` (cria `experiments/results/...`) e rode as análises:
```bash
sha256sum -c dist/SHA256SUMS            # se baixou para dist/
tar -xJf lpa2v_ros_dados_v1.0.tar.xz -C experiments
cd experiments && python3 e4_analysis.py && python3 e5_analysis.py && python3 e5_audit_failsafe.py
```

## Conteúdo
| Caminho | O que é |
| --- | --- |
| `results/e4_runs/<cenário>/<método>_s<semente>.csv` | 360 rodadas do E4 (20 Hz): tempo, sensores, valor fundido, verdade, rejeitados, contato, pose real |
| `results/e4_runs/progresso.log` | registro do lote E4 (parâmetros, amostras e duração de cada rodada) |
| `results/e5_runs/<cenário>/<método>_s<semente>.csv` | 180 voos válidos do E5: tempo, sensores, valor fundido, verdade, referência, rejeitados |
| `results/e5_runs/logs/<voo>/` | log completo do PX4/launch de cada tentativa; `*.anterior_<t>` = tentativas inválidas, mantidas por transparência |
| `results/e5_runs/progresso.log` | registro do lote E5, com as tentativas `INVALIDO` e o motivo |
| `results/e5_piloto/`, `results/v1_mediana/` | voos piloto e a versão descartada da fusão (citados no caderno `METODOLOGIA.md`) |
| `results/evidencias/` | capturas do Gazebo, CSVs e logs das rodadas de captura, painéis das Figuras 4, 5, 7 e 8 |
| `results/*.json`, `results/*.md` | saídas agregadas das análises (as mesmas versionadas no git) |
