#!/usr/bin/env bash
set -eo pipefail
pkill -f rviz2 || true

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1
export LIBGL_DRI3_DISABLE=1
export MESA_GL_VERSION_OVERRIDE=3.3

converter_pid=
rviz_pid=
cleanup() {
  trap - EXIT INT TERM
  if [[ -n "$rviz_pid" ]]; then kill -INT -- "-$rviz_pid" 2>/dev/null || true; fi
  if [[ -n "$converter_pid" ]]; then kill -INT -- "-$converter_pid" 2>/dev/null || true; fi
  [[ -z "$rviz_pid" ]] || wait "$rviz_pid" 2>/dev/null || true
  [[ -z "$converter_pid" ]] || wait "$converter_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

nodes="$(timeout -k 2 10 ros2 node list --no-daemon --spin-time 2 2>/dev/null || true)"
if grep -Fxq /marcadores_no_mapa <<< "$nodes"; then
  echo 'Usando o conversor de marcadores já ativo.'
else
  echo 'Iniciando conversor dos marcadores para o mapa calibrado.'
  setsid ros2 run meu_robo_control marcadores_no_mapa --ros-args -p use_sim_time:=true &
  converter_pid=$!
fi
setsid rviz2 -d "$workspace/rviz/mapeamento.rviz" --ros-args -p use_sim_time:=true &
rviz_pid=$!
wait "$rviz_pid"
