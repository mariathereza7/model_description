#!/usr/bin/env bash
# Inicia os servidores de navegação com localização já ativa.
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if (( $# != 0 )); then
  echo "Uso: $0" >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
for package in ros-humble-tf2 ros-humble-tf2-ros; do
  version="$(dpkg-query -W -f='${Version}' "$package" 2>/dev/null || true)"
  if [[ -n "$version" ]] && dpkg --compare-versions "$version" lt '0.25.24'; then
    echo "$package $version tem um bloqueio de TF conhecido; atualize os pacotes tf2 para 0.25.24 ou superior." >&2
    exit 1
  fi
done
for package in nav2_controller nav2_planner nav2_behaviors nav2_bt_navigator nav2_velocity_smoother; do
  if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
    echo "Pacote ausente: $package. Instale ros-humble-navigation2." >&2
    exit 1
  fi
done
if ! nodes="$(timeout -k 2 12 ros2 node list --no-daemon --spin-time 3 2>/dev/null)"; then
  echo 'Não foi possível verificar os nós ROS.' >&2
  exit 1
fi
for node in /amcl /map_server /motion_noise_node; do
  if ! grep -Fxq "$node" <<< "$nodes"; then
    echo "O nó $node não está ativo. Inicie a arena, o robô e a localização." >&2
    exit 1
  fi
done
for node in /slam_toolbox /explorer_node /teleop_keyboard /mission_node /trajectory_node /controller_server /planner_server /behavior_server /bt_navigator /velocity_smoother; do
  if grep -Fxq "$node" <<< "$nodes"; then
    echo "O nó $node já está ativo; encerre-o antes de iniciar o Nav2." >&2
    exit 1
  fi
done
if ! info="$(timeout -k 2 12 ros2 topic info /cmd_vel -v --no-daemon --spin-time 3 2>/dev/null)" ||
   ! grep -Eq '^Publisher count: 0[[:space:]]*$' <<< "$info"; then
  echo 'Há outro publicador de /cmd_vel ou não foi possível verificá-lo.' >&2
  exit 1
fi
ros2 run meu_robo_control verificar_navegacao
if ! guard="$(timeout -k 2 12 ros2 param get /motion_noise_node nav2_exclusive_guard --no-daemon --spin-time 3 2>/dev/null)"; then
  echo 'Não foi possível verificar a proteção de comandos do robô.' >&2
  exit 1
fi
guard_changed=false
if [[ "$guard" == *'Boolean value is: False'* ]]; then
  if ! timeout -k 2 12 ros2 param set /motion_noise_node nav2_exclusive_guard true --no-daemon --spin-time 3 >/dev/null; then
    echo 'Não foi possível ativar a proteção de comandos.' >&2
    exit 1
  fi
  guard_changed=true
elif [[ "$guard" != *'Boolean value is: True'* ]]; then
  echo 'Estado desconhecido da proteção de comandos.' >&2
  exit 1
fi
nav_pid=
cleanup() {
  trap - EXIT INT TERM
  if [[ -n "$nav_pid" ]]; then
    kill -INT -- "-$nav_pid" 2>/dev/null || kill -INT "$nav_pid" 2>/dev/null || true
    local deadline=$((SECONDS + 15))
    while kill -0 -- "-$nav_pid" 2>/dev/null && (( SECONDS < deadline )); do sleep 0.2; done
    if kill -0 -- "-$nav_pid" 2>/dev/null; then
      echo 'Nav2 não encerrou normalmente; enviando SIGTERM ao grupo.' >&2
      kill -TERM -- "-$nav_pid" 2>/dev/null || true
      deadline=$((SECONDS + 3))
      while kill -0 -- "-$nav_pid" 2>/dev/null && (( SECONDS < deadline )); do sleep 0.2; done
    fi
    if kill -0 -- "-$nav_pid" 2>/dev/null; then
      echo 'Nav2 ainda está ativo; enviando SIGKILL ao grupo.' >&2
      kill -KILL -- "-$nav_pid" 2>/dev/null || true
    fi
    wait "$nav_pid" 2>/dev/null || true
  fi
  if [[ "$guard_changed" == true ]] && { [[ -z "$nav_pid" ]] || ! kill -0 -- "-$nav_pid" 2>/dev/null; }; then
    if ! timeout -k 2 12 ros2 param set /motion_noise_node nav2_exclusive_guard false --no-daemon --spin-time 3 >/dev/null 2>&1; then
      echo 'Não foi possível restaurar a proteção de comandos; verifique /motion_noise_node.' >&2
    fi
  elif [[ "$guard_changed" == true ]]; then
    echo 'Proteção de comandos mantida ativa porque há processos de navegação remanescentes.' >&2
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
echo 'Iniciando Nav2; nenhum movimento é iniciado até receber uma meta.'
setsid ros2 launch meu_robo_control navegacao.launch.py &
nav_pid=$!
wait "$nav_pid"
