#!/usr/bin/env bash
# Converte as posições das estações do mundo para o mapa calibrado.
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if (( $# != 0 )); then
  echo "Uso: $0" >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
exec ros2 run meu_robo_control converter_estacoes
