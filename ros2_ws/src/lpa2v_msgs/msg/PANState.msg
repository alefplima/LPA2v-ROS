# Saida completa de um No de Analise Paraconsistente (PAN) - LPA2v
std_msgs/Header header
float64 mu          # grau de evidencia favoravel [0,1]
float64 lam         # grau de evidencia desfavoravel [0,1]
float64 dc          # grau de certeza [-1,1]
float64 dct         # grau de contradicao [-1,1]
float64 dcr         # grau de certeza real [-1,1]
float64 mu_er       # grau de evidencia real resultante [0,1]
float64 phi         # intervalo de certeza [0,1]
float64 phi_signed  # intervalo de certeza sinalizado phi(+/-)
string label        # estado logico (12 regioes do Para-analisador)
float64 decision    # 1.0 verdadeiro, 0.0 falso, 0.5 indefinido
