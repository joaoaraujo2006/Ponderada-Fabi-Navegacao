"""Parte 2 — mapeamento do labirinto por exploração (independente do ROS).

O robô NÃO conhece o mapa. A cada posição ele lê os 8 sensores (células
vizinhas, inclusive diagonais) e anota o que viu num mapa próprio. As
coordenadas são RELATIVAS à posição inicial, que é (0, 0): o robô não precisa
saber onde está no grid absoluto do simulador.

Estratégia de exploração — "fronteira mais próxima" (frontier-based):
    * fronteira = célula livre já conhecida que ainda tem algum vizinho
      (cima/baixo/esquerda/direita) desconhecido;
    * a cada passo, faz uma BFS no mapa conhecido a partir da posição atual
      até a fronteira mais próxima e dá UM passo nessa direção;
    * lê os sensores de novo, atualiza o mapa e repete;
    * termina quando não existe mais fronteira alcançável: todas as células
      alcançáveis já foram vistas.

O alvo é anotado quando aparece nos sensores, mas o robô NUNCA entra nele
durante a exploração: no simulador, pisar no alvo encerra o jogo e os
movimentos seguintes são ignorados.

No fim, o mapa construído é convertido para um grid (desconhecido = '?') e o
mesmo A* da Parte 1 calcula a rota até o alvo.
"""

from collections import deque

from . import planner

# nome do campo em RobotSensors -> (delta_linha, delta_coluna)
SENSOR_OFFSETS = {
    'up': (-1, 0),
    'down': (1, 0),
    'left': (0, -1),
    'right': (0, 1),
    'up_left': (-1, -1),
    'up_right': (-1, 1),
    'down_left': (1, -1),
    'down_right': (1, 1),
}

FREE = 'f'


def _normalize(value):
    """Valores dos sensores: 'b' (parede), 'f' (livre), 't' (alvo)."""
    value = value.strip().lower()
    if value in (planner.WALL, planner.TARGET):
        return value
    # 'f', ou 'r' (não deveria aparecer em vizinhos): ambos são passáveis.
    return FREE


class MazeMapper:

    def __init__(self):
        self.start = (0, 0)
        self.pos = self.start
        self.cells = {self.start: FREE}   # (linha, coluna) relativa -> valor
        self.target = None
        self.moves = 0                    # movimentos enviados
        self.trajectory = [self.start]    # caminho percorrido na exploração

    # ---------- percepção ----------
    def conflicts(self, readings):
        """Leituras que contradizem o que já sabemos.

        Usado para descartar mensagens antigas do sensor (lidas antes do
        robô terminar de se mover).
        """
        bad = []
        for name, (dr, dc) in SENSOR_OFFSETS.items():
            cell = (self.pos[0] + dr, self.pos[1] + dc)
            known = self.cells.get(cell)
            if known is not None and known != _normalize(readings[name]):
                bad.append((name, known, readings[name]))
        return bad

    def update(self, readings):
        """Anota no mapa as 8 células ao redor da posição atual."""
        for name, (dr, dc) in SENSOR_OFFSETS.items():
            cell = (self.pos[0] + dr, self.pos[1] + dc)
            value = _normalize(readings[name])
            self.cells[cell] = value
            if value == planner.TARGET:
                self.target = cell

    # ---------- consultas no mapa conhecido ----------
    def _walkable(self, cell):
        """Pode ser atravessada durante a exploração (alvo não)."""
        return self.cells.get(cell) == FREE

    def _is_frontier(self, cell):
        if not self._walkable(cell):
            return False
        return any((cell[0] + dr, cell[1] + dc) not in self.cells
                   for dr, dc in planner.MOVES.values())

    def path_to_nearest_frontier(self):
        """BFS no mapa conhecido até a fronteira mais próxima (ou None)."""
        parent = {self.pos: None}
        queue = deque([self.pos])
        while queue:
            cur = queue.popleft()
            if self._is_frontier(cur):
                path = [cur]
                while parent[path[-1]] is not None:
                    path.append(parent[path[-1]])
                return path[::-1]
            for dr, dc in planner.MOVES.values():
                nxt = (cur[0] + dr, cur[1] + dc)
                if nxt not in parent and self._walkable(nxt):
                    parent[nxt] = cur
                    queue.append(nxt)
        return None

    # ---------- laço de exploração ----------
    def explore(self, sense, move, max_moves=100_000, on_step=None):
        """Explora até não restar fronteira.

        sense()          -> dict com as 8 leituras na posição atual
        move(direction)  -> True se o robô se moveu
        on_step(mapper)  -> callback opcional para log/visualização
        """
        self.update(sense())
        while self.moves < max_moves:
            path = self.path_to_nearest_frontier()
            if path is None:
                return True                 # mapa completo
            if len(path) == 1:
                # Já estamos numa fronteira: as leituras daqui já revelaram
                # tudo que dava; isso só ocorre se algo ficou inconsistente.
                raise RuntimeError(f'Fronteira presa em {self.pos}')
            direction = planner.path_to_directions(path[:2])[0]
            nxt = path[1]
            self.moves += 1
            if not move(direction):
                # O mapa dizia livre mas o simulador bloqueou: corrige.
                self.cells[nxt] = planner.WALL
                continue
            self.pos = nxt
            self.trajectory.append(nxt)
            self.update(sense())
            if on_step:
                on_step(self)
        return False

    # ---------- saída ----------
    def bounds(self):
        rows = [r for r, _ in self.cells]
        cols = [c for _, c in self.cells]
        return min(rows), min(cols), max(rows), max(cols)

    def to_grid(self):
        """Converte para matriz. Retorna (grid, offset).

        offset = (linha, coluna) relativa que vira o canto (0, 0) do grid.
        O início é marcado com 'r' e o alvo com 't'.
        """
        r0, c0, r1, c1 = self.bounds()
        grid = [[planner.UNKNOWN] * (c1 - c0 + 1) for _ in range(r1 - r0 + 1)]
        for (r, c), value in self.cells.items():
            grid[r - r0][c - c0] = value
        sr, sc = self.start
        grid[sr - r0][sc - c0] = planner.ROBOT
        return grid, (r0, c0)

    def plan_route(self, algorithm='astar'):
        """Rota ótima no mapa construído. Retorna (grid, caminho, expandidos)."""
        grid, _ = self.to_grid()
        if self.target is None:
            return grid, None, 0
        start = planner.find(grid, planner.ROBOT)
        goal = planner.find(grid, planner.TARGET)
        path, expanded = planner.ALGORITHMS[algorithm](grid, start, goal)
        return grid, path, expanded
