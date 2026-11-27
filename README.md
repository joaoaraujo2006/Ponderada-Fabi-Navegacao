# Desafio de navegação autônoma

Solução da atividade ponderada de navegação em labirinto usando ROS 2 e o
simulador [culling_games](https://github.com/rmnicola/culling_games)
(cópia incluída em `src/culling_games`, licença MIT do autor original).

- **Parte 1 — navegação com mapa:** o nó `part1` lê o mapa completo
  (`/get_map`), calcula a rota ótima com **A\*** (ou **BFS**) e a executa via
  `/move_command`.
- **Parte 2 — mapeamento:** o nó `part2` explora o labirinto **sem** usar
  `/get_map`, só com os sensores (`/culling_games/robot_sensors`), monta o
  próprio mapa, calcula a rota com o mesmo A\* sobre esse mapa, reinicia o
  labirinto e executa a rota até o alvo.

## Estrutura

```
src/
├── cg_solver/              # pacote desta solução
│   ├── cg_solver/
│   │   ├── planner.py          # BFS, A*, utilitários de grid (sem ROS)
│   │   ├── mapper.py           # exploração por fronteira (sem ROS)
│   │   ├── part1_navigator.py  # nó ROS 2 da Parte 1
│   │   └── part2_mapper.py     # nó ROS 2 da Parte 2
│   └── test/
│       ├── test_planner.py     # Parte 1 nos 11 mapas
│       └── test_mapper.py      # Parte 2 nos 11 mapas (simulador falso)
└── culling_games/          # simulador (cópia do repositório original)
```

A lógica (grafos, busca, exploração) fica em módulos Python puros; os nós ROS
só fazem a comunicação. Assim os algoritmos são testáveis sem o simulador.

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

Terminal 2 — Parte 2 (reinicie o simulador ou use a tecla `r` do teleop antes):
```bash
ros2 run cg_solver part2
ros2 run cg_solver part2 --ros-args -p explore_delay:=0.05   # exploração mais lenta, para ver
ros2 run cg_solver part2 --ros-args -p output:=mapa.csv -p validate:=false
```

| Parâmetro (part2) | Padrão | Descrição |
|---|---|---|
| `algorithm` | `astar` | `astar` ou `bfs` para a rota final |
| `explore_delay` | `0.0` | pausa (s) entre passos da exploração |
| `step_delay` | `0.1` | pausa (s) entre passos da rota final |
| `output` | `mapa_explorado.csv` | onde salvar o mapa construído |
| `validate` | `true` | compara com `/get_map` **depois** do mapeamento |

Testes (não precisam do ROS nem do simulador rodando):
```bash
cd src/cg_solver && python3 -m pytest test
```

## Parte 1 — por que A\* / BFS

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

## Parte 2 — mapeamento

### Como o robô explora

1. **Coordenadas relativas.** O robô não sabe onde está no grid: a posição
   inicial é `(0, 0)` e ele soma os próprios movimentos (odometria).
2. **Percepção.** Em cada posição, lê os 8 sensores e anota as células
   vizinhas no seu mapa (`b` parede, `f` livre, `t` alvo; o resto é
   desconhecido).
3. **Exploração por fronteira.** *Fronteira* é uma célula livre conhecida com
   algum vizinho ainda desconhecido. A cada passo, uma **BFS sobre o mapa
   conhecido** acha a fronteira mais próxima e o robô dá um passo até ela.
   Termina quando não há mais fronteira: tudo o que é alcançável já foi visto.
   (No labirinto, isso se comporta como uma DFS com backtracking; em áreas
   abertas é mais eficiente, porque os sensores diagonais revelam células sem
   precisar visitá-las.)
4. **O alvo é visto, mas não pisado.** No simulador, entrar no alvo encerra o
   jogo e os movimentos seguintes são ignorados; então a exploração trata o
   alvo como "não atravessável" até terminar de mapear.
5. **Leituras atrasadas.** Após cada movimento, mensagens antigas do sensor
   são descartadas e qualquer leitura que contradiga o que já se sabe é
   relida. A posição devolvida pelo `/move_command` confere a odometria.
   `target_pos` **não** é usado.

### Como se comprova que o mapa basta

1. O mapa construído é salvo em CSV (`mapa_explorado.csv`), com `?` nas
   células nunca vistas.
2. O **mesmo A\* da Parte 1** roda sobre esse mapa (desconhecido = bloqueado).
3. O nó chama `/reset` e executa a rota só com o mapa construído — o robô
   chega ao alvo.
4. Com `validate:=true`, **só depois** disso, o nó pede `/get_map` e mostra:
   células divergentes, número de passos da Parte 1 × Parte 2 e se as rotas
   são a mesma sequência de células.

### Por que a rota sai ótima

A exploração só para quando não há fronteira, então toda célula livre
alcançável sem passar pelo alvo é conhecida. Um caminho mínimo até o alvo só
passa pelo alvo no último passo, logo usa apenas células conhecidas: o A\* no
mapa construído encontra o mesmo comprimento ótimo da Parte 1.

### Resultados (simulador falso com as mesmas regras, `test/test_mapper.py`)

| Mapa | Células livres | Movimentos explorando | Rota Parte 1 | Rota Parte 2 |
|---|---|---|---|---|
| 1.csv | 392 | 635 | 102 | 102 |
| 3.csv | 392 | 677 | 192 | 192 |
| 5.csv | 392 | 619 | 204 | 204 |
| 8.csv | 392 | 653 | 164 | 164 |
| 9.csv | 392 | 709 | 190 | 190 |
| test.csv (área aberta) | 729 | 390 | 25 | 25 |

Em todos os 11 mapas o mapa construído tem 0 células divergentes do real e a
rota da Parte 2 tem o mesmo comprimento da Parte 1.
