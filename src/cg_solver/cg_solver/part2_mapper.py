"""Parte 2 — mapeamento do labirinto.

Fluxo:
    1. EXPLORAÇÃO: sem usar /get_map, o robô lê /culling_games/robot_sensors,
       monta o próprio mapa e anda até a fronteira mais próxima até não
       restar nada desconhecido alcançável (ver mapper.py).
    2. PLANEJAMENTO: roda o mesmo A* da Parte 1 sobre o MAPA CONSTRUÍDO e
       salva esse mapa em CSV.
    3. PROVA: reinicia o labirinto (/reset) e executa a rota planejada só com
       o mapa construído, chegando ao alvo.
    4. VERIFICAÇÃO (opcional, validate:=true): só DEPOIS de tudo acima, pede
       /get_map para comparar o mapa construído e a rota com os da Parte 1.

Uso:
    ros2 run cg_solver part2
    ros2 run cg_solver part2 --ros-args -p explore_delay:=0.05 \
        -p output:=mapa.csv -p validate:=false
"""

import csv
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cg_interfaces.msg import RobotSensors
from cg_interfaces.srv import GetMap, MoveCmd, Reset

from . import planner
from .mapper import MazeMapper, SENSOR_OFFSETS


class Part2Mapper(Node):

    def __init__(self):
        super().__init__('part2_mapper')
        self.declare_parameter('algorithm', 'astar')
        self.declare_parameter('explore_delay', 0.0)   # s entre passos
        self.declare_parameter('step_delay', 0.1)      # s na rota final
        self.declare_parameter('fresh_msgs', 3)        # msgs a descartar
        self.declare_parameter('output', 'mapa_explorado.csv')
        self.declare_parameter('validate', True)

        self.move_cli = self.create_client(MoveCmd, '/move_command')
        self.reset_cli = self.create_client(Reset, '/reset')
        self.map_cli = self.create_client(GetMap, '/get_map')  # só validação
        for cli in (self.move_cli, self.reset_cli):
            while not cli.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(
                    f'Aguardando serviço {cli.srv_name}... '
                    '(o simulador está rodando? `ros2 run cg maze`)')

        self.sensor_msg = None
        self.sensor_count = 0
        self.create_subscription(RobotSensors, '/culling_games/robot_sensors',
                                 self._on_sensor, qos_profile_sensor_data)

        self.mapper = MazeMapper()
        # Posição absoluta do início no simulador: descoberta pela resposta
        # do primeiro movimento. Usada apenas para conferir a execução.
        self.start_abs = None

    # ---------- comunicação ----------
    def _on_sensor(self, msg):
        self.sensor_msg = msg
        self.sensor_count += 1

    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def _wait_fresh_sensor(self, timeout=5.0):
        """Espera mensagens publicadas DEPOIS do último movimento."""
        target = self.sensor_count + int(self.get_parameter('fresh_msgs').value)
        deadline = time.monotonic() + timeout
        while self.sensor_count < target:
            if time.monotonic() > deadline:
                raise RuntimeError('Sem mensagens do sensor. O simulador caiu?')
            rclpy.spin_once(self, timeout_sec=0.05)
        return {name: getattr(self.sensor_msg, name) for name in SENSOR_OFFSETS}

    def sense(self):
        """Leitura dos 8 sensores, descartando leituras velhas/inconsistentes."""
        for _ in range(20):
            readings = self._wait_fresh_sensor()
            bad = self.mapper.conflicts(readings)
            if not bad:
                return readings
            self.get_logger().debug(f'Leitura inconsistente, relendo: {bad}')
        raise RuntimeError(f'Sensores inconsistentes em {self.mapper.pos}')

    def move(self, direction):
        req = MoveCmd.Request()
        req.direction = direction
        res = self._call(self.move_cli, req)
        if not res.success:
            return False
        # Confere a odometria: posição relativa esperada x absoluta recebida.
        dr, dc = planner.MOVES[direction]
        rel = (self.mapper.pos[0] + dr, self.mapper.pos[1] + dc)
        pos = tuple(int(v) for v in res.robot_pos)  # int8[2] -> ints
        if self.start_abs is None:
            self.start_abs = (pos[0] - rel[0], pos[1] - rel[1])
        elif pos != (self.start_abs[0] + rel[0], self.start_abs[1] + rel[1]):
            raise RuntimeError(f'Odometria divergiu: rel {rel}, abs {pos}')
        return True

    # ---------- etapas ----------
    def explore(self):
        delay = float(self.get_parameter('explore_delay').value)

        def on_step(m):
            if m.moves % 50 == 0:
                self.get_logger().info(
                    f'Explorando... {m.moves} movimentos, '
                    f'{len(m.cells)} células conhecidas')
            if delay > 0:
                time.sleep(delay)

        self.get_logger().info('Iniciando exploração (sem /get_map).')
        t0 = time.monotonic()
        while self.sensor_msg is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.mapper.explore(self.sense, self.move, on_step=on_step)
        self.get_logger().info(
            f'Exploração concluída: {self.mapper.moves} movimentos, '
            f'{len(self.mapper.cells)} células mapeadas, '
            f'{time.monotonic() - t0:.1f} s. Alvo '
            f'{"encontrado em " + str(self.mapper.target) if self.mapper.target else "NÃO encontrado"} '
            '(coordenadas relativas ao início).')

    def save_map(self, grid):
        path = self.get_parameter('output').value
        with open(path, 'w', newline='') as f:
            csv.writer(f).writerows(grid)
        self.get_logger().info(f'Mapa construído salvo em {path}')

    def reset_maze(self):
        req = Reset.Request()
        req.is_random = False
        req.map_name = ''
        res = self._call(self.reset_cli, req)
        if not res.success:
            raise RuntimeError('Falha no /reset')
        # O reset é aplicado no próximo quadro do pygame: espera e confere
        # com os sensores que o robô voltou para o início.
        self.mapper.pos = self.mapper.start
        time.sleep(0.5)
        self.sense()
        self.get_logger().info(
            f'Labirinto reiniciado ({res.loaded_map_name}); robô no início.')

    def execute(self, path):
        delay = float(self.get_parameter('step_delay').value)
        directions = planner.path_to_directions(path)
        for i, direction in enumerate(directions, start=1):
            if not self.move(direction):
                raise RuntimeError(f'Passo {i} ({direction}) bloqueado')
            dr, dc = planner.MOVES[direction]
            self.mapper.pos = (self.mapper.pos[0] + dr, self.mapper.pos[1] + dc)
            if delay > 0:
                time.sleep(delay)
        return directions

    def validate(self, built, built_path, offset):
        """Comparação com o mapa real (/get_map) — só para verificação."""
        if not self.map_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('/get_map indisponível; pulando validação.')
            return
        res = self._call(self.map_cli, GetMap.Request())
        real = planner.unflatten(list(res.occupancy_grid_flattened),
                                 tuple(res.occupancy_grid_shape))
        start = planner.find(real, planner.ROBOT)
        goal = planner.find(real, planner.TARGET)
        part1_path, _ = planner.astar(real, start, goal)

        # Converte o caminho do grid construído para coordenadas reais.
        dr = self.start_abs[0] + offset[0]
        dc = self.start_abs[1] + offset[1]
        built_in_real = [(r + dr, c + dc) for r, c in built_path]

        def norm(v):
            return 'f' if v == planner.ROBOT else v

        known = wrong = 0
        for r, row in enumerate(built):
            for c, v in enumerate(row):
                if v == planner.UNKNOWN:
                    continue
                known += 1
                wrong += norm(v) != norm(real[r + dr][c + dc])
        free_real = sum(v != planner.WALL for row in real for v in row)
        free_built = sum(v not in planner.BLOCKED for row in built for v in row)

        log = self.get_logger().info
        log('===== VALIDAÇÃO (usa /get_map só agora, após o mapeamento) =====')
        log(f'Células conhecidas: {known} | divergentes do mapa real: {wrong}')
        log(f'Células livres: mapa real {free_real} | mapa construído '
            f'{free_built}')
        log(f'Rota Parte 1 (mapa real): {len(part1_path) - 1} passos')
        log(f'Rota Parte 2 (mapa construído): {len(built_path) - 1} passos')
        log('Mesmo comprimento ótimo: '
            f'{"SIM" if len(part1_path) == len(built_path) else "NÃO"} | '
            f'mesma sequência de células: '
            f'{"SIM" if part1_path == built_in_real else "não (empate)"}')

    def run(self):
        self.explore()

        algorithm = self.get_parameter('algorithm').value
        built, path, expanded = self.mapper.plan_route(algorithm)
        self.save_map(built)
        if path is None:
            self.get_logger().error('Sem rota até o alvo no mapa construído.')
            return False
        _, offset = self.mapper.to_grid()
        self.get_logger().info(
            f'[{algorithm}] rota no mapa construído: {len(path) - 1} passos, '
            f'{expanded} nós expandidos.\n' + planner.render(built, path))

        self.reset_maze()
        directions = self.execute(path)
        self.get_logger().info(
            f'Alvo alcançado usando apenas o mapa construído! '
            f'{len(directions)} passos: {" ".join(directions)}')

        if self.get_parameter('validate').value:
            self.reset_maze()
            self.validate(built, path, offset)
        return True


def main(args=None):
    rclpy.init(args=args)
    node = Part2Mapper()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        node.get_logger().error(str(e))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
