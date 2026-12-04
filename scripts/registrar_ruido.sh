#!/usr/bin/env bash
# Capture os parâmetros ativos, descrição efetiva e arquivos de origem da sessão.
set -euo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
set -u
if [[ $# -ne 1 ]]; then
  echo "Uso: $0 DIRETORIO_DE_REGISTRO" >&2
  exit 2
fi
out="$1"
if [[ -e "$out" ]]; then
  echo "O destino já existe; escolha outro para preservar o registro." >&2
  exit 1
fi
mkdir -p "$out"
trap 'echo "Registro incompleto em $out; confira os nós e repita em outro diretório." >&2' ERR
node_dir="$workspace/src/model_description/model_description/src/meu_robo_control"
printf 'Data: %s\nROS_DOMAIN_ID: %s\nROS_LOCALHOST_ONLY: %s\n' "$(date -Is)" "${ROS_DOMAIN_ID:-0}" "${ROS_LOCALHOST_ONLY:-0}" > "$out/contexto.txt"
ros2 param dump /motion_noise_node > "$out/motion_noise_ativo.yaml"
ros2 param dump /robot_state_publisher > "$out/robot_state_publisher_ativo.yaml"
ros2 param dump /diff_drive_base_controller > "$out/controlador_ativo.yaml"
ros2 topic info /cmd_vel -v > "$out/cmd_vel_info.txt"
ros2 topic info /diff_drive_base_controller/cmd_vel_unstamped -v > "$out/controlador_cmd_info.txt"
cp "$node_dir/urdf/robot.urdf" "$out/robot.urdf"
cp "$node_dir/config/motion_noise.yaml" "$out/motion_noise_origem.yaml"
cp "$node_dir/config/diff_drive_controller.yaml" "$out/diff_drive_controller_origem.yaml"
(cd "$out" && sha256sum robot.urdf motion_noise_origem.yaml diff_drive_controller_origem.yaml > SHA256SUMS)
trap - ERR
echo "Parâmetros e descrição ativa registrados em $out"
echo 'Confirme que enabled é true e que a descrição ativa é a esperada para o ensaio.'
