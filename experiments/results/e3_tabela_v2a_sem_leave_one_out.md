Sintonia (busca aleatória, 200 aval.): PID (kp,ki,kd)=[37.092  0.242 12.528]; PAL2v-PI (kc,ki,td,E)=[117.812   0.503   0.756   5.31 ]; HybridPI CEP2019 (kp,ki)=[4.831 0.015]

**Cenário nominal** (média ± desvio, 30 sementes)

| Arranjo | IAE [m·s] | Sobressinal [%] | Acomodação [s] | Erro máx. falhas [m] | σ(dT/dt) [N/s] | p (IAE vs D) |
|---|---|---|---|---|---|---|
| A_PID+IVW | 4.3 ± 0.1 | 2.0 ± 1.2 | 1.47 ± 0.99 | 0.05 ± 0.01 | 1134 ± 17 | 1.9e-09 |
| B_PID+mediana | 6.7 ± 0.4 | 15.2 ± 6.2 | 5.89 ± 0.19 | 0.30 ± 0.08 | 1609 ± 30 | 1.7e-06 |
| C_PID+PAL2vFusion | 7.1 ± 0.4 | 19.6 ± 5.7 | 5.85 ± 0.26 | 0.31 ± 0.10 | 1557 ± 26 | 2.8e-04 |
| D_PAL2vPI+PAL2vFusion | 7.2 ± 0.4 | 20.4 ± 5.2 | 5.84 ± 0.31 | 0.32 ± 0.11 | 1415 ± 26 | 1.0e+00 |
| E_HybridPI_CEP2019+PAL2vFusion | 25.9 ± 4.1 | 55.2 ± 11.3 | 5.99 ± 0.00 | 1.82 ± 0.37 | 128 ± 4 | 1.9e-09 |

**Cenário com falhas de sensor** (média ± desvio, 30 sementes)

| Arranjo | IAE [m·s] | Sobressinal [%] | Acomodação [s] | Erro máx. falhas [m] | σ(dT/dt) [N/s] | p (IAE vs D) |
|---|---|---|---|---|---|---|
| A_PID+IVW | 14.6 ± 0.2 | 17.0 ± 4.3 | 5.97 ± 0.05 | 5.00 ± 0.00 | 1041 ± 17 | 1.9e-09 |
| B_PID+mediana | 7.4 ± 0.5 | 15.3 ± 6.1 | 5.87 ± 0.23 | 0.68 ± 0.24 | 1607 ± 33 | 4.7e-08 |
| C_PID+PAL2vFusion | 8.5 ± 0.7 | 21.7 ± 6.1 | 5.88 ± 0.26 | 1.21 ± 0.37 | 1542 ± 27 | 1.3e-02 |
| D_PAL2vPI+PAL2vFusion | 8.6 ± 0.7 | 21.6 ± 5.4 | 5.88 ± 0.26 | 1.20 ± 0.38 | 1409 ± 28 | 1.0e+00 |
| E_HybridPI_CEP2019+PAL2vFusion | 26.9 ± 3.1 | 54.7 ± 10.5 | 5.99 ± 0.01 | 1.94 ± 0.23 | 142 ± 7 | 1.9e-09 |
