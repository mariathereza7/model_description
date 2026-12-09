"""Convert challenge station coordinates using the measured world-to-map relation."""
import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml


def main():
    robot_share = Path(get_package_share_directory('meu_robo_control'))
    challenge_share = Path(get_package_share_directory('warehouse_task_challenge'))
    with (robot_share / 'config' / 'transformacao_world_map.yaml').open(encoding='utf-8') as f:
        transform = yaml.safe_load(f)
    with (challenge_share / 'config' / 'stations.json').open(encoding='utf-8') as f:
        stations = json.load(f)
    x0, y0 = float(transform['x_m']), float(transform['y_m'])
    c, s = math.cos(float(transform['yaw_rad'])), math.sin(float(transform['yaw_rad']))
    output = {}
    for name, station in stations.items():
        x, y = float(station['x']), float(station['y'])
        output[name] = {'x': round(x0 + c * x - s * y, 4),
                        'y': round(y0 + s * x + c * y, 4),
                        'frame': 'map', 'kind': station['kind']}
    print(json.dumps({'mapa': transform['mapa'], 'estacoes': output}, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
