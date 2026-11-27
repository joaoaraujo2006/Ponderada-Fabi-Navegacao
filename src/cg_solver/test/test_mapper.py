"""Testes da Parte 2 com um simulador falso que segue as regras do Game.py."""

import copy
import csv
import glob
import os

import pytest

from cg_solver import planner
from cg_solver.mapper import MazeMapper, SENSOR_OFFSETS

MAPS_DIR = os.path.join(os.path.dirname(__file__), '..', '..',
                        'culling_games', 'src', 'cg', 'maps')
MAPS = sorted(glob.glob(os.path.join(MAPS_DIR, '*.csv')))


def load(path):
    with open(path) as f:
        return [row for row in csv.reader(f) if row]


class FakeSim:
    """Mesmas regras do simulador: parede bloqueia; pisar no alvo = vitória
    e movimentos seguintes são ignorados."""

    def __init__(self, grid):
        self.grid = copy.deepcopy(grid)
        self.pos = planner.find(self.grid, planner.ROBOT)
        self.win = False

    def sense(self):
        r, c = self.pos
        return {name: self.grid[r + dr][c + dc]
                for name, (dr, dc) in SENSOR_OFFSETS.items()}

    def move(self, direction):
        if self.win:
            return False
        dr, dc = planner.MOVES[direction]
        nxt = (self.pos[0] + dr, self.pos[1] + dc)
        if self.grid[nxt[0]][nxt[1]] == planner.WALL:
            return False
        if self.grid[nxt[0]][nxt[1]] == planner.TARGET:
            self.win = True
        self.grid[self.pos[0]][self.pos[1]] = 'f'
        self.grid[nxt[0]][nxt[1]] = planner.ROBOT
        self.pos = nxt
        return True


def explore(grid):
    sim = FakeSim(grid)
    mapper = MazeMapper()
    assert mapper.explore(sim.sense, sim.move)
    assert not sim.win, 'a exploração não pode pisar no alvo'
    return mapper


@pytest.mark.parametrize('map_path', MAPS, ids=os.path.basename)
def test_mapped_route_matches_part1(map_path):
    true_grid = load(map_path)
    start = planner.find(true_grid, planner.ROBOT)
    goal = planner.find(true_grid, planner.TARGET)
    part1_path, _ = planner.astar(true_grid, start, goal)

    mapper = explore(true_grid)
    built, path, _ = mapper.plan_route()

    # 1) O mapa construído concorda com o mapa real em toda célula conhecida.
    _, (r0, c0) = mapper.to_grid()
    off_r, off_c = start[0] - (0 - r0), start[1] - (0 - c0)  # grid -> real
    for r, row in enumerate(built):
        for c, value in enumerate(row):
            if value == planner.UNKNOWN:
                continue
            real = true_grid[r + off_r][c + off_c]
            real = 'f' if real == planner.ROBOT else real
            value = 'f' if value == planner.ROBOT else value
            assert value == real, f'célula {(r, c)} errada'

    # 2) A rota no mapa construído tem o mesmo tamanho ótimo da Parte 1.
    assert path is not None
    assert len(path) == len(part1_path)

    # 3) Executar a rota num simulador "resetado" chega ao alvo.
    sim = FakeSim(true_grid)
    for d in planner.path_to_directions(path):
        assert sim.move(d)
    assert sim.win


def test_open_area_does_not_need_to_visit_every_cell():
    grid = load(os.path.join(MAPS_DIR, 'test.csv'))
    free = sum(cell != planner.WALL for row in grid for cell in row)
    mapper = explore(grid)
    assert len(set(mapper.trajectory)) < free


def test_stale_reading_is_detected():
    grid = load(MAPS[0])
    sim = FakeSim(grid)
    mapper = MazeMapper()
    mapper.update(sim.sense())
    # Simula: o robô andou, mas a leitura ainda é da posição antiga.
    old = sim.sense()
    moved = next(d for d in planner.MOVES if sim.move(d))
    mapper.pos = (mapper.pos[0] + planner.MOVES[moved][0],
                  mapper.pos[1] + planner.MOVES[moved][1])
    assert mapper.conflicts(old)
    assert not mapper.conflicts(sim.sense())
