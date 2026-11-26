"""Testes do planejador usando os mapas reais do simulador (sem ROS)."""

import csv
import glob
import os

import pytest

from cg_solver import planner

MAPS_DIR = os.path.join(os.path.dirname(__file__), '..', '..',
                        'culling_games', 'src', 'cg', 'maps')
MAPS = sorted(glob.glob(os.path.join(MAPS_DIR, '*.csv')))


def load(path):
    with open(path) as f:
        return [row for row in csv.reader(f) if row]


def simulate(grid, start, directions):
    """Reproduz as regras do simulador: parede bloqueia o movimento."""
    pos = start
    for d in directions:
        dr, dc = planner.MOVES[d]
        nxt = (pos[0] + dr, pos[1] + dc)
        assert planner.is_free(grid, nxt), f'bateu na parede em {nxt}'
        pos = nxt
    return pos


def test_maps_found():
    assert MAPS, f'nenhum mapa em {MAPS_DIR}'


@pytest.mark.parametrize('map_path', MAPS, ids=os.path.basename)
def test_bfs_and_astar_reach_target_with_same_optimal_length(map_path):
    grid = load(map_path)
    start = planner.find(grid, planner.ROBOT)
    goal = planner.find(grid, planner.TARGET)

    bfs_path, _ = planner.bfs(grid, start, goal)
    astar_path, _ = planner.astar(grid, start, goal)

    assert bfs_path is not None and astar_path is not None
    # Ambos são ótimos -> mesmo comprimento.
    assert len(bfs_path) == len(astar_path)
    for path in (bfs_path, astar_path):
        assert simulate(grid, start, planner.path_to_directions(path)) == goal


def test_unflatten_roundtrip():
    grid = load(MAPS[0])
    flat = [c for row in grid for c in row]
    assert planner.unflatten(flat, (len(grid), len(grid[0]))) == grid


def test_no_path_returns_none():
    grid = [list('brbtb')]
    assert planner.bfs(grid, (0, 1), (0, 3))[0] is None
    assert planner.astar(grid, (0, 1), (0, 3))[0] is None
