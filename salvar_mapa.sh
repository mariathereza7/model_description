#!/usr/bin/env bash
# Salva grade, grafo e parâmetros ativos sem sobrescrever ensaios anteriores.
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
if [[ $# -gt 1 ]]; then
  echo "Uso: $0 [diretorio_de_saida]" >&2
  exit 2
fi
out="${1:-$workspace/mapas/mapeamento_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$(dirname "$out")"
parent="$(cd "$(dirname "$out")" && pwd)"
out="$parent/$(basename "$out")"
if [[ ! "$out" =~ ^/[a-zA-Z0-9_./-]+$ ]]; then
  echo 'Use um caminho sem espaços ou caracteres especiais.' >&2
  exit 2
fi
if [[ -e "$out" ]]; then
  echo "Destino já existe: $out; escolha outro para não sobrescrever." >&2
  exit 1
fi
mkdir "$out"
trap 'echo "Salvamento incompleto em $out; verifique os logs." >&2' ERR
printf 'Data: %s\nROS_DOMAIN_ID: %s\n' "$(date -Is)" "${ROS_DOMAIN_ID:-0}" > "$out/contexto.txt"
timeout 25 ros2 param dump /slam_toolbox > "$out/slam_parametros_ativos.yaml"
timeout 25 ros2 run nav2_map_server map_saver_cli -f "$out/mapa"
response="$(timeout 30 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$out/grafo'}")"
printf '%s\n' "$response" > "$out/serializacao.txt"
if ! grep -Eq 'result=0([),]|$)' <<< "$response"; then
  echo 'O SLAM não confirmou a serialização do grafo.' >&2
  exit 1
fi
[[ -s "$out/grafo.posegraph" && -s "$out/grafo.data" ]] || { echo 'Arquivos do grafo ausentes.' >&2; exit 1; }
trap - ERR
printf 'Mapa, parâmetros e grafo salvos em %s\n' "$out"
