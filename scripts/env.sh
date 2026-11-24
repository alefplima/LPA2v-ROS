# Ambiente dos ensaios (fonte: source scripts/env.sh [px4]). Testado em Ubuntu 24.04 + ROS 2 Rolling.
# Tira micromamba/conda do PATH (o Python do ROS é o do sistema) e carrega ROS, px4_msgs e o workspace.
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -viE "micromamba|conda" | paste -sd:)
unset CONDA_PREFIX PYTHONPATH
source /opt/ros/${ROS_DISTRO:-rolling}/setup.bash
[ "$1" = "px4" ] && source "${PX4_ROS_WS:-$HOME/px4_ros_ws}/install/setup.bash"
source "$ROOT/ros2_ws/install/setup.bash"
