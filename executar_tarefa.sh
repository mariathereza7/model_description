#!/usr/bin/env bash
# Ponto de entrada da missão: executor do desafio ainda será integrado.
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ $# -eq 0 ]]; then
  echo 'A missão logística do desafio ainda não está implementada neste workspace.' >&2
  echo 'Faltam Nav2, árvore de comportamentos e integração com /challenge04.' >&2
  echo "Para executar apenas a missão de waypoints legada: $0 --waypoints" >&2
  exit 2
fi
if [[ $# -ne 1 || "$1" != --waypoints ]]; then
  echo "Uso: $0 [--waypoints]" >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
export GAZEBO_IP="${GAZEBO_IP:-127.0.0.1}"
export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11345}"
if ! controllers="$(timeout 15 ros2 control list_controllers 2>/dev/null)"; then
  echo 'Controlador indisponível. Inicie a arena e depois ./inserir_robo.sh.' >&2
  exit 1
fi
controllers="$(printf '%s\n' "$controllers" | sed -E 's/\x1B\[[0-9;]*[[:alpha:]]//g')"
for name in diff_drive_base_controller joint_state_broadcaster; do
  if ! grep -Eq "^${name}[[:space:]]+[^[:space:]]+[[:space:]]+active" <<< "$controllers"; then
    echo "Controlador $name não está ativo." >&2
    exit 1
  fi
done
if ! nodes="$(timeout 12 ros2 node list --no-daemon --spin-time 3 2>/dev/null)" || [[ "$nodes" != *'/motion_noise_node'* ]]; then
  echo 'Nó de perturbação não encontrado; inicie o bringup atualizado do robô.' >&2
  exit 1
fi
if [[ "$nodes" == *'/mission_node'* || "$nodes" == *'/explorer_node'* || "$nodes" == *'/trajectory_node'* || "$nodes" == *'/teleop_keyboard'* ]]; then
  echo 'Outro nó de movimento está ativo; encerre-o antes da missão.' >&2
  exit 1
fi
if ! cmd_info="$(timeout 12 ros2 topic info /cmd_vel -v --no-daemon --spin-time 3 2>/dev/null)"; then
  echo 'Não foi possível verificar publicadores de /cmd_vel.' >&2
  exit 1
fi
if ! grep -Eq '^Publisher count: 0[[:space:]]*$' <<< "$cmd_info"; then
  echo 'Há outro publicador de /cmd_vel; encerre-o antes da missão.' >&2
  exit 1
fi
echo 'Iniciando apenas a missão legada de waypoints; ela não executa a prova logística.'
exec ros2 launch meu_robo_control mission.launch.py
