# Estado da fusao paraconsistente (rede NAP + ParaExtrctr) de N sensores redundantes
std_msgs/Header header
float64 value           # valor fundido (unidade fisica)
float64 mu_group        # muE do grupo de sensores aceitos (saida do ParaExtrctr, no UD)
float64 certainty       # min(phiE) dos sensores aceitos (conectivo E); 0 = indefinicao
float64 contradiction   # max |Gct| entre sensores e grupo (conectivo OU)
bool indefinite         # nenhuma decisao possivel; value = ultima saida definida
float64[] mu            # grau de evidencia de cada sensor no UD
float64[] gct           # grau de contradicao de cada sensor contra o grupo
float64[] phi_e         # intervalo de evidencia de cada sensor (1 - |Gct|)
string[] labels         # "t" consistente, "TOP"/"BOT" contradicao
int32[] rejected        # indices dos sensores rejeitados
