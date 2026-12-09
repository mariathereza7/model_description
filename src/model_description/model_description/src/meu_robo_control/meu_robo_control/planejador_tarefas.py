"""Planejamento exato da rota de tarefas segundo o custo do avaliador."""
import math


def planejar(missao, inicio):
    if missao.get('frame') != 'world':
        raise ValueError('Frame da missão deve ser world')
    tasks = missao['tasks']
    stations = missao['stations']
    done = set(missao['completed_tasks'])
    if not isinstance(tasks, list) or not isinstance(stations, dict):
        raise ValueError('Catálogo inválido')
    table = {t['id']: t for t in tasks}
    if len(table) != len(tasks) or not done.issubset(table):
        raise ValueError('IDs repetidos ou tarefas concluídas desconhecidas')
    pending = set(table) - done
    blocked = set(missao['blocked_stations'])
    for tid, task in table.items():
        if not isinstance(tid, str) or not isinstance(task['depends_on'], list):
            raise ValueError('Tarefa inválida')
        if not set(task['depends_on']).issubset(table):
            raise ValueError('Dependência desconhecida')
        if task['station'] not in stations:
            raise ValueError('Estação desconhecida')
        if tid in pending and task['station'] in blocked:
            raise ValueError('Tarefa pendente em estação bloqueada')
        p = stations[task['station']]
        if not all(math.isfinite(float(p[k])) for k in ('x', 'y')):
            raise ValueError('Coordenada inválida')
    if not all(math.isfinite(float(v)) for v in inicio):
        raise ValueError('Pose inválida')
    best = None

    def visit(order, remaining, position, cost):
        nonlocal best
        if not remaining:
            candidate = (cost, tuple(order))
            if best is None or candidate < best:
                best = candidate
            return
        for tid in sorted(remaining):
            task = table[tid]
            if not set(task['depends_on']).issubset(done | set(order)):
                continue
            pt = stations[task['station']]
            xy = (float(pt['x']), float(pt['y']))
            visit(order + [tid], remaining - {tid}, xy,
                  cost + math.hypot(xy[0] - position[0], xy[1] - position[1]))

    visit([], pending, tuple(inicio), 0.0)
    if best is None:
        raise ValueError('Dependências cíclicas ou inconsistentes')
    return list(best[1]), best[0]


def world_to_map(x, y, tx, ty, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return tx + c*x - s*y, ty + s*x + c*y


def map_to_world(x, y, tx, ty, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c*(x-tx) + s*(y-ty), -s*(x-tx) + c*(y-ty)
