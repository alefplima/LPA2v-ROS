# E5 - auditoria de failsafe nos voos válidos

Voos válidos com aviso: 9

| voo | aviso após armar [s] | 1º aviso | modos de failsafe | pousos | desarmes |
| --- | --- | --- | --- | --- | --- |
| S0_nominal_mean_s3 | 5 | Preflight Fail: Battery unhealthy | — | 0 | 0 |
| S1_travado_ivw_s2 | 47 | Preflight Fail: Attitude failure (roll) | — | 0 | 0 |
| S3_deriva_median_s3 | 43 | Preflight Fail: Attitude failure (roll) | — | 0 | 0 |
| S3_deriva_pal2v_s1 | 7 | Preflight Fail: Battery unhealthy | — | 0 | 0 |
| S4_dropout_pal2v_s0 | 8 | Preflight Fail: Battery unhealthy | — | 0 | 0 |
| S5_salto_gps_kf_chi2_s1 | 37 | Preflight Fail: Attitude failure (roll) | — | 0 | 0 |
| S5_salto_gps_paraextrctr_s0 | 6 | Preflight Fail: Battery unhealthy | — | 0 | 0 |
| S6_duplo_ivw_s3 | 11 | Preflight Fail: Attitude failure (pitch) | blind land | 0 | 0 |
| S6_duplo_paraextrctr_s2 | 57 | Preflight Fail: Attitude failure (roll) | — | 1 | 1 |

Sem troca de modo, pouso nem desarme = o aviso não alterou o voo. Com efeito, conferir na série de altura (CSV do voo) se o toque no chão veio antes do aviso.
