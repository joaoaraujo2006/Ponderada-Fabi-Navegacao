"""Algoritmos de busca em grafo para o labirinto (independente do ROS).

O labirinto é um grid em que cada célula é um vértice e existe uma aresta
entre duas células livres vizinhas (cima, baixo, esquerda, direita).
Todas as arestas têm custo 1.

Legenda das células:
    'b' -> parede (bloqueado)
    'f' -> livre
    'r' -> robô
    't' -> alvo
    '?' -> desconhecida (só no mapa construído na Parte 2; tratada como
           bloqueada pelo planejador)
"""

from collections import deque
import heapq

WALL = 'b'
ROBOT = 'r'
TARGET = 't'
UNKNOWN = '?'
BLOCKED = (WALL, UNKNOWN)

# direção -> (delta_linha, delta_coluna)
MOVES = {
    'up': (-1, 0),
    'down': (1, 0),
    'left': (0, -1),
    'right': (0, 1),
}
DELTA_TO_DIRECTION = {delta: name for name, delta in MOVES.items()}


def unflatten(flat, shape):
    """Reconstrói a matriz a partir da lista achatada do /get_map."""
    rows, cols = shape
    if len(flat) != rows * cols:
        raise ValueError(
            f'Tamanho inconsistente: {len(flat)} células para shape {shape}')
    return [list(flat[r * cols:(r + 1) * cols]) for r in range(rows)]


def find(grid, value):
    """Retorna (linha, coluna) da primeira ocorrência de `value`, ou None."""
    for r, row in enumerate(grid):
        for c, cell in enumerate(row):
            if cell == value:
                return (r, c)
    return None


def is_free(grid, pos):
    r, c = pos
    return (0 <= r < len(grid) and 0 <= c < len(grid[r])
            and grid[r][c] not in BLOCKED)


def neighbors(grid, pos):
    """Vizinhos acessíveis (4-conectividade) de uma célula."""
    r, c = pos
    for dr, dc in MOVES.values():
        nxt = (r + dr, c + dc)
        if is_free(grid, nxt):
            yield nxt


def _rebuild(parent, goal):
    path = [goal]
    while parent[path[-1]] is not None:
        path.append(parent[path[-1]])
    path.reverse()
    return path


def bfs(grid, start, goal):
    """Busca em largura. Ótima porque todas as arestas custam 1.

    Retorna (caminho, nós_expandidos). Caminho é None se não houver rota.
    """
    parent = {start: None}
    queue = deque([start])
    expanded = 0
    while queue:
        current = queue.popleft()
        expanded += 1
        if current == goal:
            return _rebuild(parent, goal), expanded
        for nxt in neighbors(grid, current):
            if nxt not in parent:
                parent[nxt] = current
                queue.append(nxt)
    return None, expanded


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar(grid, start, goal):
    """A* com heurística de Manhattan.

    A distância de Manhattan nunca superestima o custo real num grid com
    movimentos em 4 direções (é admissível e consistente), então o caminho
    retornado é ótimo. Retorna (caminho, nós_expandidos).
    """
    g = {start: 0}
    parent = {start: None}
    counter = 0  # desempate estável no heap
    open_heap = [(manhattan(start, goal), counter, start)]
    closed = set()
    expanded = 0
    while open_heap:
        _, _, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        closed.add(current)
        expanded += 1
        if current == goal:
            return _rebuild(parent, goal), expanded
        for nxt in neighbors(grid, current):
            new_g = g[current] + 1
            if new_g < g.get(nxt, float('inf')):
                g[nxt] = new_g
                parent[nxt] = current
                counter += 1
                heapq.heappush(
                    open_heap, (new_g + manhattan(nxt, goal), counter, nxt))
    return None, expanded


ALGORITHMS = {'bfs': bfs, 'astar': astar}


def path_to_directions(path):
    """Converte [(r,c), ...] em ['up', 'right', ...]."""
    directions = []
    for (r0, c0), (r1, c1) in zip(path, path[1:]):
        delta = (r1 - r0, c1 - c0)
        if delta not in DELTA_TO_DIRECTION:
            raise ValueError(f'Passo inválido de {(r0, c0)} para {(r1, c1)}')
        directions.append(DELTA_TO_DIRECTION[delta])
    return directions


def render(grid, path=()):
    """Desenho em texto do grid com o caminho marcado por '·'."""
    on_path = set(path)
    chars = {WALL: '█', ROBOT: 'R', TARGET: 'T', UNKNOWN: '?'}
    lines = []
    for r, row in enumerate(grid):
        line = ''
        for c, cell in enumerate(row):
            if cell in chars:
                line += chars[cell]
            elif (r, c) in on_path:
                line += '·'
            else:
                line += ' '
        lines.append(line)
    return '\n'.join(lines)
