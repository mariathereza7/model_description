#!/usr/bin/env bash
# Insere o robô na arena já iniciada; mantenha este processo aberto.
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
export GAZEBO_IP="${GAZEBO_IP:-127.0.0.1}"
export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11345}"

if [[ $# -gt 1 ]] || [[ $# -eq 1 && "$1" != "--teleop" ]]; then
  echo "Uso: $0 [--teleop]" >&2
  exit 2
fi
teleop=false
[[ ${1:-} != --teleop ]] || teleop=true

if ! states="$(timeout 15 ros2 topic echo /gazebo/model_states gazebo_msgs/msg/ModelStates --once --no-daemon 2>/dev/null)"; then
  echo 'Arena indisponível: inicie ./iniciar_arena.sh no mesmo domínio ROS.' >&2
  exit 1
fi
if [[ "$states" =~ (^|[[:space:]])-\ meu_robo($|[[:space:]]) ]]; then
  echo 'O modelo meu_robo já está na arena; não será inserido novamente.' >&2
  exit 1
fi
if ! nodes="$(timeout 12 ros2 node list --no-daemon --spin-time 3 2>/dev/null)"; then
  echo 'Não foi possível verificar os nós ROS existentes.' >&2
  exit 1
fi
if [[ "$nodes" == *'/motion_noise_node'* || "$nodes" == *'/robot_state_publisher'* ]]; then
  echo 'Já existe bringup de robô ou publicador de estado neste domínio ROS.' >&2
  exit 1
fi

echo 'Inserindo meu_robo em HOME, com ruídos e esfera de apoio sem atrito.'
exec ros2 launch meu_robo_control spawn_robot.launch.py \
  sensor_noise:=true motion_noise:=true caster_frictionless:=true "teleop:=$teleop"
