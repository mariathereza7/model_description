#!/usr/bin/env bash
# Inicia mapa estático e AMCL; a pose inicial é definida separadamente.
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
if (( $# > 1 )); then
  echo "Uso: $0 [caminho_do_mapa.yaml]" >&2
  exit 2
fi
map="${1:-$workspace/mapas/mapeamento_20261208_135821/mapa.yaml}"
if [[ ! -f "$map" ]]; then
  echo "Mapa não encontrado: $map" >&2
  exit 1
fi
map="$(realpath "$map")"
for package in nav2_amcl nav2_map_server nav2_lifecycle_manager; do
  if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
    echo "Pacote ausente: $package. Veja a instalação do Nav2 no README." >&2
    exit 1
  fi
done
if ! nodes="$(timeout -k 2 12 ros2 node list --no-daemon --spin-time 3 2>/dev/null)"; then
  echo 'Não foi possível verificar os nós ROS.' >&2
  exit 1
fi
for node in /slam_toolbox /amcl /map_server /lifecycle_manager_localizacao; do
  if grep -Fxq "$node" <<< "$nodes"; then
    echo "O nó $node já está ativo; encerre-o antes de iniciar a localização." >&2
    exit 1
  fi
done
echo "Iniciando localização com $map. Defina a pose inicial no frame map."
exec ros2 launch meu_robo_control localizacao.launch.py "map:=$map"
