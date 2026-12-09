#!/usr/bin/env bash
set -eo pipefail

usage() {
  echo "Uso: $0 [--sem-interface]"
  echo '  --sem-interface  Inicia a arena sem abrir o gzclient.'
}

interface=true
case "${1:-}" in
  '') ;;
  --sem-interface) interface=false ;;
  -h|--help) usage; exit 0 ;;
  *) usage >&2; exit 2 ;;
esac
if (( $# > 1 )); then
  usage >&2
  exit 2
fi

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"

export ROS_LOCALHOST_ONLY=1
export GAZEBO_IP=127.0.0.1
export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11345}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ros_logs}"
export GAZEBO_LOG_PATH="${GAZEBO_LOG_PATH:-/tmp/gazebo_logs}"
export LIBGL_ALWAYS_SOFTWARE=1
export LIBGL_DRI3_DISABLE=1
export MESA_GL_VERSION_OVERRIDE=3.3
aws_share="$(ros2 pkg prefix aws_robomaker_small_warehouse_world)/share/aws_robomaker_small_warehouse_world"
export GAZEBO_RESOURCE_PATH="$aws_share${GAZEBO_RESOURCE_PATH:+:$GAZEBO_RESOURCE_PATH}"
mkdir -p "$ROS_LOG_DIR" "$GAZEBO_LOG_PATH"

if pgrep -x gzserver >/dev/null; then
  echo 'Já existe um gzserver em execução. Encerre-o antes de iniciar outra arena.' >&2
  exit 1
fi

ros2 launch warehouse_task_challenge arena.launch.py \
  robot_name:=meu_robo headless:=True start_rviz:=False &
server_pid=$!
client_pid=
cleanup() {
  trap - EXIT INT TERM
  if [[ -n "$client_pid" ]]; then kill "$client_pid" 2>/dev/null || true; fi
  kill -INT "$server_pid" 2>/dev/null || true
  wait "$server_pid" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo 'Aguardando o servidor Gazebo...'
ready=false
for ((i=0; i<60; i++)); do
  if ! kill -0 "$server_pid" 2>/dev/null; then
    echo 'O launch da arena encerrou antes de o servidor ficar pronto.' >&2
    exit 1
  fi
  if timeout 2 gz topic -l 2>/dev/null | grep -q /gazebo/default/world_stats; then
    ready=true
    break
  fi
  sleep 1
done
if [[ "$ready" != true ]]; then
  echo 'O servidor Gazebo não ficou pronto em 60 tentativas.' >&2
  exit 1
fi

echo 'Aguardando a criação dos oito marcadores...'
markers_ready=false
for ((i=0; i<12; i++)); do
  if ! kill -0 "$server_pid" 2>/dev/null; then
    echo 'O launch da arena terminou durante a criação dos marcadores.' >&2
    exit 1
  fi
  states="$(timeout 5 ros2 topic echo /gazebo/model_states gazebo_msgs/msg/ModelStates --once --no-daemon 2>/dev/null || true)"
  markers_ready=true
  for station in HOME RACK_A RACK_B RACK_C RACK_D PACK_A PACK_B AUDIT; do
    if [[ "$states" != *"challenge04_marker_$station"* ]]; then
      markers_ready=false
      break
    fi
  done
  [[ "$markers_ready" == true ]] && break
  sleep 1
done
if [[ "$markers_ready" != true ]]; then
  echo 'Não foi possível confirmar os oito marcadores. Confira os logs da arena.' >&2
  exit 1
fi

if [[ "$interface" == true ]]; then
  echo 'Iniciando interface em processo separado. Feche-a ou pressione Ctrl+C para encerrar.'
  gzclient &
  client_pid=$!
  wait "$client_pid"
else
  echo 'Arena em execução sem interface Gazebo. Pressione Ctrl+C para encerrar.'
  wait "$server_pid"
fi
