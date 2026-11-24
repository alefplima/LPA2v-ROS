#!/usr/bin/env bash
# Sobe Gazebo Harmonic (gz 8) + PX4 SITL (x500 com LiDAR para baixo) + agente uXRCE-DDS, num ambiente
# LIMPO (sem o ROS/Jetty e sem micromamba), porque o PX4 foi compilado contra o Harmonic do sistema.
# Uso: px4_sitl.sh [gui 0|1] [partição gz]
# Ao sair (fim do PX4, SIGINT/SIGTERM), encerra o Gazebo e o agente: nada de servidores órfãos.

if [ -z "$PX4_SITL_CLEAN" ]; then
  GUI=${1:-0}
  PART=${2:-px4e5}
  # Com Harmonic (8) e Ionic (9) instalados, o `gz` de linha de comando usado pelos scripts do PX4 pegaria o
  # Ionic e não enxergaria o servidor Harmonic. Restringe as ferramentas gz às configurações do Harmonic.
  GZCFG="$HOME/.gz_harmonic_config"
  mkdir -p "$GZCFG"
  for f in fuel9 gui8 launch7 model8 msgs10 plugin2 sdformat14 sim8 transport13 transportlog13 transportparam13; do
    ln -sf "/usr/share/gz/$f.yaml" "$GZCFG/"
  done
  exec env -i PX4_SITL_CLEAN=1 HOME="$HOME" USER="$USER" DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" \
    TERM=dumb PATH=/usr/local/bin:/usr/bin:/bin LD_LIBRARY_PATH="$HOME/.local/lib" \
    GZ_PARTITION="$PART" GZ_CONFIG_PATH="$GZCFG" GUI="$GUI" \
    PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}" AGENT="${XRCE_AGENT:-$HOME/.local/bin/MicroXRCEAgent}" \
    bash "$0"
fi

B="$PX4_DIR/build/px4_sitl_default"
cleanup() {
  trap - EXIT INT TERM
  pkill -TERM -P $$ 2>/dev/null
  sleep 1
  pkill -KILL -P $$ 2>/dev/null
  # o `gz sim` (ruby) cria o servidor como neto: mata pelo mundo + partição
  for p in $(pgrep -f "gz sim .*${PX4_GZ_WORLDS}/default.sdf") $(pgrep -fx "gz sim -g"); do
    [ "$(tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -c "^GZ_PARTITION=$GZ_PARTITION$")" = 1 ] && kill -9 "$p"
  done
}
trap cleanup EXIT INT TERM

# O próprio PX4 sobe o Gazebo (modo normal; o modo PX4_GZ_STANDALONE do v1.16-alpha deixa `gz_command`
# vazio e trava esperando o mundo). Com GZ_CONFIG_PATH acima, `gz sim` é o Harmonic.
PX4_GZ_WORLDS="$PX4_DIR/Tools/simulation/gz/worlds"
[ "$GUI" = "1" ] || export HEADLESS=1
"$AGENT" udp4 -p 8888 >/dev/null 2>&1 &
cd "$B/rootfs" || exit 1
PX4_SYS_AUTOSTART=4016 PX4_SIM_MODEL=gz_x500_lidar_down PX4_GZ_WORLD=default \
  "$B/bin/px4" -d "$B/etc" &
PX4_PID=$!
# Voo autônomo via ROS 2, sem estação de solo nem rádio: desliga as exigências correspondentes.
# Aplicado só depois do rcS (o cliente uXRCE-DDS é o último a subir), senão o rcS sobrescreve; confere.
for i in $(seq 120); do
  "$B/bin/px4-uxrce_dds_client" status >/dev/null 2>&1 && break
  sleep 0.5
done
for i in $(seq 10); do
  "$B/bin/px4-param" set NAV_DLL_ACT 0 >/dev/null 2>&1
  "$B/bin/px4-param" set NAV_RCL_ACT 0 >/dev/null 2>&1
  "$B/bin/px4-param" set COM_RCL_EXCEPT 4 >/dev/null 2>&1
  "$B/bin/px4-param" show NAV_DLL_ACT 2>/dev/null | grep -q "NAV_DLL_ACT.*: 0" && { echo "LPA2V: parametros aplicados"; break; }
  sleep 1
done
wait $PX4_PID
