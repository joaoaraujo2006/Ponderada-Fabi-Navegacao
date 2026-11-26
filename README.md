# Desafio de navegação autônoma

Solução da atividade ponderada de navegação em labirinto usando ROS 2 e o
simulador [culling_games](https://github.com/rmnicola/culling_games)
(cópia incluída em `src/culling_games`, licença MIT do autor original).

- **Parte 1 — navegação com mapa:** o nó `part1` lê o mapa completo
  (`/get_map`), calcula a rota ótima com **A\*** (ou **BFS**) e a executa via
  `/move_command`.
- **Parte 2 — mapeamento:** _em desenvolvimento._

## Estrutura

```
src/
├── cg_solver/              # pacote desta solução
│   ├── cg_solver/
│   │   ├── planner.py          # BFS, A*, utilitários de grid (sem ROS)
│   │   └── part1_navigator.py  # nó ROS 2 da Parte 1
│   └── test/test_planner.py
└── culling_games/          # simulador (cópia do repositório original)
```

## Como rodar

```bash
git clone https://github.com/joaoaraujo2006/navegacao-autonoma.git
cd navegacao-autonoma
colcon build
source install/setup.bash
```

Terminal 1 — simulador:
```bash
ros2 run cg maze -- --map 1.csv
```

Terminal 2 — Parte 1:
```bash
ros2 run cg_solver part1                                   # A*
ros2 run cg_solver part1 --ros-args -p algorithm:=bfs      # BFS
ros2 run cg_solver part1 --ros-args -p step_delay:=0.02    # mais rápido
```

Testes do planejador (não precisam do simulador rodando):
```bash
cd src/cg_solver && python3 -m pytest test
```

## Por que A\* / BFS

Cada célula livre é um vértice e cada movimento (cima/baixo/esquerda/direita)
é uma aresta de custo 1. Com pesos iguais, o **BFS** já garante o menor
caminho em O(V+E); **Dijkstra** daria o mesmo resultado com o custo extra do
heap. O **A\*** é Dijkstra guiado pela distância de Manhattan até o alvo, que
é admissível nesse grid — logo também é ótimo, mas expande menos células:

| Mapa | Passos | BFS expandiu | A\* expandiu |
|---|---|---|---|
| 1.csv | 102 | 129 | 122 |
| 3.csv | 192 | 319 | 306 |
| 8.csv | 164 | 283 | 247 |
| 9.csv | 190 | 345 | 311 |
| test.csv | 25 | 339 | 182 |
