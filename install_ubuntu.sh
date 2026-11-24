#!/usr/bin/env bash
# Instala ROS 2 (Rolling, testado), ros_gz, Gazebo Harmonic (E5) e compila o workspace lpa2v.
# Uso (no Ubuntu do dual boot ou no WSL):  bash install_ubuntu.sh
set -euo pipefail
. /etc/os-release
# Testado: Ubuntu 24.04 + ROS 2 Rolling (ver REPRODUCIBILIDADE.md). Outra distro: ROS_DISTRO=jazzy bash install_ubuntu.sh
[ "$VERSION_ID" = "24.04" ] || echo "AVISO: testado só no Ubuntu 24.04 (encontrado $VERSION_ID)"
ROS_DISTRO=${ROS_DISTRO:-rolling}
echo ">> Ubuntu $VERSION_ID -> ROS 2 $ROS_DISTRO"
sudo apt update && sudo apt install -y software-properties-common curl git python3-pip python3-venv \
  python3-numpy python3-scipy python3-matplotlib
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $UBUNTU_CODENAME main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
sudo apt update
sudo apt install -y ros-$ROS_DISTRO-desktop ros-dev-tools python3-colcon-common-extensions \
  ros-$ROS_DISTRO-ros-gz python3-pil
# E5: Gazebo Harmonic (o PX4 do ensaio foi compilado contra ele)
sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $UBUNTU_CODENAME main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
sudo apt update && sudo apt install -y gz-harmonic
grep -q "/opt/ros/$ROS_DISTRO/setup.bash" ~/.bashrc || echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc
HERE="$(cd "$(dirname "$0")" && pwd)"
# o núcleo lpa2v é um pacote do workspace: o colcon o compila junto (não precisa de pip)
# workspace ROS 2
source /opt/ros/$ROS_DISTRO/setup.bash
cd "$HERE/ros2_ws" && colcon build --symlink-install
# validação do núcleo (deve dar 26 testes OK)
(cd "$HERE/lpa2v_core" && python3 -m unittest discover -s tests)
echo ">> Pronto. Em um novo terminal:  source $HERE/ros2_ws/install/setup.bash"
echo ">> Teste: ros2 launch lpa2v_ros altitude_demo.launch.py   |   Ensaios: REPRODUCIBILIDADE.md"
