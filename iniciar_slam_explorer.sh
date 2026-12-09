#!/usr/bin/env bash
# Inicia SLAM, aguarda o primeiro mapa e inicia a exploração reativa.
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
export GAZEBO_IP="${GAZEBO_IP:-127.0.0.1}"
export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11345}"

if [[ $# -ne 0 ]]; then
  echo "Uso: $0" >&2
  exit 2
fi
if ! nodes="$(timeout 12 ros2 node list --no-daemon --spin-time 3 2>/dev/null)"; then
  echo 'Não foi possível verificar os nós ROS.' >&2
  exit 1
fi
for node in /slam_toolbox /amcl /map_server /explorer_node /mission_node /trajectory_node /teleop_keyboard; do
  if grep -Fxq "$node" <<< "$nodes"; then
    echo "O nó $node já está ativo; encerre-o antes de iniciar." >&2
    exit 1
  fi
done
if ! grep -Fxq '/motion_noise_node' <<< "$nodes"; then
  echo 'Robô indisponível: inicie a arena e ./inserir_robo.sh.' >&2
  exit 1
fi
if ! info="$(timeout 12 ros2 topic info /cmd_vel -v --no-daemon --spin-time 3 2>/dev/null)" ||
   ! grep -Eq '^Publisher count: 0[[:space:]]*$' <<< "$info"; then
  echo 'Há outro publicador de /cmd_vel ou não foi possível verificá-lo.' >&2
  exit 1
fi
for spec in '/lidar_plugin/out sensor_msgs/msg/LaserScan' '/diff_drive_base_controller/odom nav_msgs/msg/Odometry'; do
  read -r topic type <<< "$spec"
  if ! timeout 15 ros2 topic echo "$topic" "$type" --once --no-daemon --field header >/dev/null 2>&1; then
    echo "Sem mensagens em $topic; verifique a simulação e o robô." >&2
    exit 1
  fi
done

slam_pid=
explorer_pid=
cleanup() {
  trap - EXIT INT TERM
  local pid deadline alive
  local -a groups=()
  for pid in "$explorer_pid" "$slam_pid"; do
    [[ -n "$pid" ]] || continue
    groups+=("$pid")
    # Each launch runs in its own session, so its PID is also its group ID.
    # SIGINT lets ros2 launch perform its normal shutdown of child nodes.
    kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true
  done
  deadline=$((SECONDS + 12))
  while (( SECONDS < deadline )); do
    alive=false
    for pid in "${groups[@]}"; do
      if kill -0 -- "-$pid" 2>/dev/null; then alive=true; fi
    done
    [[ "$alive" == false ]] && break
    sleep 0.2
  done
  for pid in "${groups[@]}"; do
    if kill -0 -- "-$pid" 2>/dev/null; then
      echo "O processo $pid não encerrou normalmente; enviando SIGTERM." >&2
      kill -TERM -- "-$pid" 2>/dev/null || true
    fi
  done
  deadline=$((SECONDS + 3))
  while (( SECONDS < deadline )); do
    alive=false
    for pid in "${groups[@]}"; do
      if kill -0 -- "-$pid" 2>/dev/null; then alive=true; fi
    done
    [[ "$alive" == false ]] && break
    sleep 0.2
  done
  for pid in "${groups[@]}"; do
    if kill -0 -- "-$pid" 2>/dev/null; then
      echo "O processo $pid ainda está ativo; enviando SIGKILL." >&2
      kill -KILL -- "-$pid" 2>/dev/null || true
    fi
  done
  for pid in "$explorer_pid" "$slam_pid"; do
    if [[ -n "$pid" ]]; then wait "$pid" 2>/dev/null || true; fi
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo 'Iniciando SLAM e aguardando a primeira mensagem de /map...'
setsid ros2 launch meu_robo_control slam.launch.py odom_noise:=false &
slam_pid=$!
if ! timeout 45 ros2 topic echo /map nav_msgs/msg/OccupancyGrid --once --no-daemon --field info >/dev/null 2>&1; then
  echo 'O mapa não ficou disponível; verifique os logs do SLAM e a TF.' >&2
  exit 1
fi
if ! kill -0 "$slam_pid" 2>/dev/null; then
  echo 'O SLAM foi encerrado antes de iniciar a exploração.' >&2
  exit 1
fi

echo 'Iniciando exploração reativa. Pressione Ctrl+C para encerrar os dois nós.'
setsid ros2 launch meu_robo_control explorer.launch.py &
explorer_pid=$!
set +e
wait -n "$slam_pid" "$explorer_pid"
status=$?
set -e
echo 'Um dos componentes terminou; encerrando o restante.' >&2
exit "$status"
