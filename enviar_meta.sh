#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if (( $# != 3 )); then
  echo "Uso: $0 x_mapa y_mapa yaw_radianos" >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
exec ros2 run meu_robo_control enviar_meta "$@"
