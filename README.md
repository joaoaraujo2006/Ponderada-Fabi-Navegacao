# Desafio de navegação autônoma

**Nome:** João Pedro Gonçalves Corrêa Araujo
**Sala:** T16

## 1. Introdução

&emsp; Esta atividade ponderada pede que um robô encontre o caminho até um alvo dentro de um labirinto, aplicando os algoritmos de grafos vistos nas aulas de computação. O labirinto é o simulador [culling_games](https://github.com/rmnicola/culling_games), feito em pygame e controlado por ROS 2, em que o mapa é um grid de células do mesmo tamanho. Nele, o robô aparece em azul, o alvo em vermelho, as células livres em branco e as paredes em preto, e o robô só anda uma célula por vez, para cima, para baixo, para a esquerda ou para a direita.

&emsp; O desafio foi dividido em duas partes. Na primeira, o robô tem acesso ao mapa inteiro e precisa chegar ao alvo pela rota mais curta. Na segunda, ele começa sem conhecer nada, explora o labirinto usando apenas os próprios sensores e monta um mapa no caminho, e depois precisamos comprovar que esse mapa é suficiente para reproduzir a rota da primeira parte.

&emsp; Por conta dessas duas situações, separamos o trabalho em duas camadas. A primeira guarda a lógica de grafos, de busca e de exploração em Python puro, sem nenhuma dependência do ROS, o que permite testar os algoritmos nos mapas do simulador sem precisar abrir o jogo. A segunda é formada pelos nós ROS 2, que apenas conversam com o simulador, pedindo o mapa, lendo os sensores e enviando os movimentos. Com isso, os mesmos algoritmos servem às duas partes, e o que muda entre elas é só de onde vem o mapa.

## 2. Organização do projeto

&emsp; Como foi dito na introdução, o repositório é um workspace ROS 2 com dois conjuntos de pacotes dentro da pasta `src`. O primeiro é uma cópia do simulador em `src/culling_games`, mantida com a licença MIT do autor original, que traz o jogo no pacote `cg`, as mensagens e os serviços no pacote `cg_interfaces` e a teleoperação pelo teclado no pacote `cg_teleop`. O segundo é o pacote `cg_solver`, que contém a nossa solução.

&emsp; Dentro do `cg_solver`, o arquivo `planner.py` transforma o grid em grafo e implementa o BFS e o A\*, enquanto o `mapper.py` guarda a lógica de exploração da segunda parte. Os nós ROS ficam em `part1_navigator.py` e `part2_mapper.py`, e a pasta `test` reúne os testes dos dois módulos de lógica, que rodam sobre os onze mapas do simulador.

## 3. Como executar

&emsp; Para rodar o projeto, é preciso ter o ROS 2 Jazzy instalado, que é a versão correspondente ao Ubuntu 24.04, além do pygame usado pelo simulador. Com isso pronto, o repositório é clonado e compilado com o colcon.

```bash
git clone https://github.com/joaoaraujo2006/navegacao-autonoma.git
cd navegacao-autonoma
colcon build
source install/setup.bash
```

&emsp; O `colcon build` compila os quatro pacotes do workspace, e o `source` registra esses pacotes no terminal atual. Esse último comando precisa ser repetido em todo terminal novo que for usar o projeto. Em seguida, o simulador é aberto em um terminal próprio.

```bash
ros2 run cg maze -- --map 1.csv
```

&emsp; O argumento do comando escolhe o mapa a ser carregado. Sem ele, o simulador sorteia um dos mapas da pasta `src/culling_games/src/cg/maps`. Com o jogo aberto, as duas partes são executadas a partir de outro terminal.

```bash
ros2 run cg_solver part1
ros2 run cg_solver part1 --ros-args -p algorithm:=bfs -p step_delay:=0.02

ros2 service call /reset cg_interfaces/srv/Reset "{is_random: false}"
ros2 run cg_solver part2
ros2 run cg_solver part2 --ros-args -p explore_delay:=0.05 -p validate:=false
```

&emsp; Os parâmetros alteram o comportamento dos nós sem mexer no código. O `algorithm` escolhe entre `astar`, que é o padrão, e `bfs`, e o `step_delay` define a pausa em segundos entre os passos da rota final. Na segunda parte, o `explore_delay` desacelera a exploração para que ela possa ser acompanhada na tela, o `output` define onde o mapa construído é salvo, com o padrão `mapa_explorado.csv`, e o `validate` liga ou desliga a comparação com o mapa real ao final. O `/reset` antes da segunda parte é necessário porque, quando o robô chega ao alvo, o simulador considera o jogo vencido e passa a ignorar os movimentos seguintes.

## 4. Parte 1: navegação com mapa

### 4.1 O labirinto como grafo

&emsp; Para usar um algoritmo de busca, primeiro precisamos enxergar o labirinto como um grafo. Por isso, cada célula livre virou um vértice, e cada par de células livres vizinhas ganhou uma aresta entre elas. Como o robô só anda para cima, para baixo, para a esquerda ou para a direita, cada vértice tem no máximo quatro arestas, e todas têm custo 1, já que qualquer movimento ocupa exatamente um passo.

&emsp; O nó da primeira parte começa pedindo o mapa ao simulador pelo serviço `/get_map`, que devolve o grid achatado em uma única lista junto com as dimensões. Após isso, o nó reconstrói a matriz, localiza o robô e o alvo e calcula a rota. A rota sai como uma sequência de células, que é convertida em direções e enviada ao serviço `/move_command`, um passo por chamada. A cada resposta, o nó confere se a posição devolvida pelo simulador é a esperada, e interrompe a execução caso algo saia do previsto.

### 4.2 A escolha do algoritmo

&emsp; Comparamos o BFS, o Dijkstra e o A\*, que encontram o menor caminho nesse tipo de grafo. Como todas as arestas têm o mesmo custo, o BFS já garante a rota mais curta, porque percorre o labirinto em camadas e chega a cada célula pela primeira vez já pelo menor número de passos. O Dijkstra daria o mesmo resultado, mas com o custo extra da fila de prioridade, que só se justifica quando as arestas têm pesos diferentes.

&emsp; Escolhemos o A\* como padrão porque ele também garante a menor rota e explora menos células do que o BFS. Isso porque o A\* é um Dijkstra guiado por uma heurística, que nesse caso é a distância de Manhattan até o alvo, ou seja, a soma das diferenças de linha e de coluna. Essa distância nunca supera o número real de passos que faltam, já que não existe atalho em um grid de quatro direções, e é essa propriedade que mantém a rota ótima. O BFS continua disponível pelo parâmetro `algorithm` para comparação.

| Mapa | Passos da rota | Células expandidas pelo BFS | Células expandidas pelo A\* |
|---|---|---|---|
| 1.csv | 102 | 129 | 122 |
| 3.csv | 192 | 319 | 306 |
| 8.csv | 164 | 283 | 247 |
| 9.csv | 190 | 345 | 311 |
| test.csv | 25 | 339 | 182 |

&emsp; A tabela mostra que os dois algoritmos chegaram sempre ao mesmo número de passos, o que confirma que ambos são ótimos, enquanto o A\* expandiu menos células em todos os mapas. A diferença é maior no `test.csv`, que é uma área aberta sem corredores, porque ali a heurística consegue puxar a busca direto na direção do alvo. Nos labirintos, os corredores obrigam o robô a se afastar do alvo em vários momentos, e por isso a vantagem fica menor.

## 5. Parte 2: mapeamento do labirinto

### 5.1 Como o robô explora

&emsp; Na segunda parte, o robô não pode usar o `/get_map`, então a única fonte de informação é o tópico `/culling_games/robot_sensors`, que publica o conteúdo das oito células ao redor do robô, incluindo as diagonais. Como o robô também não sabe onde está no grid, definimos um sistema de coordenadas próprio, em que a posição inicial é a origem e cada movimento bem sucedido é somado a ela, o que chamamos de odometria.

&emsp; Com isso, a cada posição o robô lê os sensores e anota no seu mapa se cada vizinha é parede, célula livre ou o alvo, e tudo o que ainda não foi visto fica marcado como desconhecido. Para decidir para onde ir, usamos a exploração por fronteira, em que fronteira é uma célula livre já conhecida que ainda tem alguma vizinha desconhecida. A cada passo, um BFS sobre o mapa conhecido encontra a fronteira mais próxima, o robô dá um passo na direção dela, lê os sensores de novo e o processo se repete até que não exista mais fronteira.

&emsp; Nessa etapa usamos o BFS no lugar do A\* porque a exploração não tem um destino fixo. O A\* depende de uma distância até o alvo para calcular a heurística, e aqui o objetivo é qualquer fronteira, sem saber de antemão qual é a mais próxima. O BFS resolve esse problema de forma natural, já que se espalha igualmente em todas as direções e a primeira fronteira que encontra é, por definição, a mais próxima.

### 5.2 Cuidados com o simulador

&emsp; Durante o desenvolvimento, encontramos dois comportamentos do simulador que exigiram tratamento. O primeiro é que pisar no alvo encerra o jogo e faz o simulador ignorar os movimentos seguintes. Por conta disso, a exploração anota o alvo quando ele aparece nos sensores, mas nunca entra na célula dele até terminar de mapear.

&emsp; O segundo é que o sensor é publicado continuamente, e logo depois de um movimento ainda podem chegar mensagens lidas na posição anterior. Para evitar que essas leituras atrasadas sujem o mapa, o nó descarta as primeiras mensagens após cada passo e confere se a leitura concorda com o que já se sabe. Caso alguma célula conhecida apareça com outro valor, a leitura é refeita. Além disso, a posição devolvida pelo `/move_command` é usada para conferir a odometria, enquanto o campo `target_pos` da mesma resposta, que entregaria a posição do alvo, não é usado em nenhum momento.

### 5.3 A comprovação de que o mapa basta

&emsp; Ao final da exploração, o mapa construído é salvo em CSV e o mesmo A\* da primeira parte é executado sobre ele, tratando as células desconhecidas como paredes. Em seguida, o nó reinicia o labirinto pelo serviço `/reset` e leva o robô até o alvo usando somente essa rota, o que mostra na prática que o mapa criado é suficiente.

&emsp; A rota obtida dessa forma tem o mesmo tamanho da primeira parte por uma razão simples. A exploração só termina quando não há mais fronteira, então toda célula livre que pode ser alcançada sem passar pelo alvo já está no mapa. Como um menor caminho só toca o alvo no último passo, todas as células que ele usa são conhecidas, e o A\* encontra o mesmo comprimento ótimo.

&emsp; Por último, com o parâmetro `validate` ligado, o nó pede o `/get_map` somente depois de todo o processo, e usa o mapa real apenas para conferir o resultado. Nessa conferência, ele conta quantas células do mapa construído divergem do real, compara o número de passos das duas partes e verifica se as duas rotas passam exatamente pelas mesmas células.

## 6. Resultados

&emsp; Executamos as duas partes no ROS 2 real, com o simulador aberto, em três mapas diferentes. Escolhemos dois labirintos, um mais curto e um mais longo, e a área aberta do `test.csv`, que se comporta de forma bem diferente dos corredores.

| Mapa | Rota da Parte 1 | Movimentos na exploração | Tempo de exploração | Células divergentes | Rota da Parte 2 |
|---|---|---|---|---|---|
| 1.csv | 102 passos | 635 | 19,8 s | 0 | 102 passos |
| 8.csv | 164 passos | 653 | 28,2 s | 0 | 164 passos |
| test.csv | 25 passos | 390 | 16,5 s | 0 | 25 passos |

&emsp; Em todos os casos, o mapa construído não teve nenhuma célula diferente do mapa real, e a rota da segunda parte passou exatamente pelas mesmas células da primeira. Nos labirintos, a exploração precisou de cerca de 650 movimentos para cobrir as 392 células livres, porque o robô percorre cada corredor sem saída e depois volta por ele. Já no `test.csv`, a exploração gastou menos movimentos do que as 729 células livres do mapa, porque os sensores diagonais revelam várias células sem que o robô precise passar por elas.

## 7. Testes

&emsp; Além da execução no ROS, os algoritmos são testados sem o simulador, com o pytest.

```bash
cd src/cg_solver
python3 -m pytest test
```

&emsp; O arquivo `test_planner.py` confere, nos onze mapas, que o BFS e o A\* chegam ao alvo sem atravessar paredes e com rotas do mesmo tamanho. Já o `test_mapper.py` usa um simulador falso, que segue as mesmas regras do jogo, para explorar cada mapa e verificar que a exploração nunca pisa no alvo, que o mapa construído não diverge do real e que a rota obtida tem o mesmo tamanho da primeira parte. Os 27 testes passam.

<img src="src/assets/Gojo-morto-1024x748.webp">
