import copy
import itertools
import json
import math
from pathlib import Path

import pytest
from meu_robo_control.planejador_tarefas import planejar, world_to_map, map_to_world

ROOT = Path(__file__).resolve().parents[5] / 'warehouse_task_challenge' / 'config'


def mission():
    spec = json.loads((ROOT / 'mission.json').read_text())
    stations = json.loads((ROOT / 'stations.json').read_text())
    return {'frame': 'world', 'tasks': spec['initial_tasks'], 'stations': stations,
            'completed_tasks': [], 'blocked_stations': []}


def valid_and_cost(m, order, start):
    table = {t['id']: t for t in m['tasks']}
    done = set(m['completed_tasks']); xy = start; cost = 0.0
    for tid in order:
        t = table[tid]
        if not set(t['depends_on']) <= done: return None
        p = m['stations'][t['station']]; nxt = p['x'], p['y']
        cost += math.dist(xy, nxt); xy = nxt; done.add(tid)
    return cost


def test_optimal_and_precedence():
    m = mission(); order, cost = planejar(m, (0.0, 0.0))
    costs = [valid_and_cost(m, seq, (0, 0)) for seq in itertools.permutations(t['id'] for t in m['tasks'])]
    assert cost == pytest.approx(min(c for c in costs if c is not None))
    assert valid_and_cost(m, order, (0, 0)) == pytest.approx(cost)


def test_completed_tasks_and_current_position():
    m = mission(); m['completed_tasks'] = ['T1', 'T5']
    order, cost = planejar(m, (1.5, -3.0))
    assert set(order) == {'T2', 'T3', 'T4'}
    costs = [valid_and_cost(m, seq, (1.5, -3.0)) for seq in itertools.permutations(order)]
    assert cost == pytest.approx(min(c for c in costs if c is not None))
    m['completed_tasks'] = [t['id'] for t in m['tasks']]
    assert planejar(m, (0, 0)) == ([], 0.0)


def test_invalid_missions_fail_closed():
    m = mission(); m['tasks'][0]['depends_on'] = ['T2']
    with pytest.raises(ValueError): planejar(m, (0, 0))
    m = mission(); m['blocked_stations'] = ['PACK_A']
    with pytest.raises(ValueError): planejar(m, (0, 0))
    m = mission(); m['tasks'][0]['depends_on'] = ['missing']
    with pytest.raises(ValueError): planejar(m, (0, 0))


def test_frame_round_trip():
    pose = (-3.9, -0.96); params = (1.77046603, 2.45842647, -0.15848016)
    assert map_to_world(*world_to_map(*pose, *params), *params) == pytest.approx(pose)
