#!/usr/bin/env bash
# Registra parâmetros, rosbag e logs de uma nova missão. Não monitora contatos.
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ $# -ne 1 ]]; then
  echo "Uso: $0 DIRETORIO_DE_REGISTRO" >&2
  exit 2
fi
out="$1"
if [[ -e "$out" ]]; then
  echo 'O destino já existe; escolha outro diretório para preservar os dados.' >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
mkdir -p "$out"
out="$(realpath "$out")"
"$workspace/scripts/registrar_ruido.sh" "$out/ruido"
bag_pid=
mission_pid=
cleanup() {
  trap - EXIT INT TERM
  if [[ -n "$mission_pid" ]]; then kill -INT -- "-$mission_pid" 2>/dev/null || true; fi
  if [[ -n "$bag_pid" ]]; then kill -INT -- "-$bag_pid" 2>/dev/null || true; fi
  [[ -z "$mission_pid" ]] || wait "$mission_pid" 2>/dev/null || true
  [[ -z "$bag_pid" ]] || wait "$bag_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid ros2 bag record -o "$out/rosbag" /challenge04/events /challenge04/score \
  /challenge04/mission /challenge04/commands /clock /tf /tf_static /amcl_pose \
  /lidar_plugin/out /odom /cmd_vel /gazebo/model_states > "$out/rosbag.log" 2>&1 &
bag_pid=$!
for ((i=0; i<30; i++)); do
  if [[ -f "$out/rosbag/rosbag_0.db3" ]]; then break; fi
  if ! kill -0 "$bag_pid" 2>/dev/null; then echo 'O rosbag terminou antes de iniciar a missão.' >&2; exit 1; fi
  sleep 0.5
done
if [[ ! -f "$out/rosbag/rosbag_0.db3" ]]; then echo 'O rosbag não ficou pronto a tempo.' >&2; exit 1; fi
# Tempo para descoberta DDS dos tópicos antes de o avaliador iniciar a prova.
sleep 4
echo "Registrando em $out. Acompanhe o robô; este script não monitora colisões."
setsid "$workspace/executar_tarefa.sh" > >(tee "$out/missao.log") 2>&1 &
mission_pid=$!
set +e
wait "$mission_pid"
result=$?
set -e
mission_pid=
if ! kill -0 "$bag_pid" 2>/dev/null; then
  echo 'AVISO: o rosbag encerrou antes da missão; a gravação pode estar incompleta.' >&2
  printf 'incompleto\n' > "$out/estado_rosbag.txt"
else
  printf 'ativo_ate_fim_da_missao\n' > "$out/estado_rosbag.txt"
fi
exit "$result"
