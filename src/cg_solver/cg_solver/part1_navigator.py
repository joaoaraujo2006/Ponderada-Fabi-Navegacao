"""Parte 1 — navegação com mapa.

Fluxo:
    1. Pede o mapa completo ao simulador (serviço /get_map).
    2. Localiza robô ('r') e alvo ('t') no grid.
    3. Calcula a rota ótima (A* por padrão, ou BFS).
    4. Envia a rota passo a passo pelo serviço /move_command.

Uso:
    ros2 run cg_solver part1
    ros2 run cg_solver part1 --ros-args -p algorithm:=bfs -p step_delay:=0.05
"""

import time

import rclpy
from rclpy.node import Node

from cg_interfaces.srv import GetMap, MoveCmd

from . import planner


class Part1Navigator(Node):

    def __init__(self):
        super().__init__('part1_navigator')
        self.declare_parameter('algorithm', 'astar')   # 'astar' ou 'bfs'
        self.declare_parameter('step_delay', 0.1)      # s entre passos

        self.map_cli = self.create_client(GetMap, '/get_map')
        self.move_cli = self.create_client(MoveCmd, '/move_command')
        for cli in (self.map_cli, self.move_cli):
            while not cli.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(
                    f'Aguardando serviço {cli.srv_name}... '
                    '(o simulador está rodando? `ros2 run cg maze`)')

    # ---------- chamadas de serviço ----------
    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def get_map(self):
        res = self._call(self.map_cli, GetMap.Request())
        shape = tuple(res.occupancy_grid_shape)
        return planner.unflatten(list(res.occupancy_grid_flattened), shape)

    def move(self, direction):
        req = MoveCmd.Request()
        req.direction = direction
        return self._call(self.move_cli, req)

    # ---------- lógica principal ----------
    def run(self):
        algorithm = self.get_parameter('algorithm').value
        step_delay = float(self.get_parameter('step_delay').value)
        if algorithm not in planner.ALGORITHMS:
            self.get_logger().error(
                f'Algoritmo desconhecido "{algorithm}". '
                f'Use um de: {list(planner.ALGORITHMS)}')
            return False

        grid = self.get_map()
        start = planner.find(grid, planner.ROBOT)
        goal = planner.find(grid, planner.TARGET)
        self.get_logger().info(
            f'Mapa {len(grid)}x{len(grid[0])} | robô em {start} | '
            f'alvo em {goal}')
        if start is None or goal is None:
            self.get_logger().error('Robô ou alvo não encontrado no mapa.')
            return False

        t0 = time.perf_counter()
        path, expanded = planner.ALGORITHMS[algorithm](grid, start, goal)
        elapsed_ms = (time.perf_counter() - t0) * 1000
        if path is None:
            self.get_logger().error('Não existe caminho até o alvo.')
            return False

        directions = planner.path_to_directions(path)
        self.get_logger().info(
            f'[{algorithm}] rota com {len(directions)} passos, '
            f'{expanded} nós expandidos, {elapsed_ms:.2f} ms')
        self.get_logger().info('Rota planejada:\n' + planner.render(grid, path))

        # Executa a rota, conferindo cada posição com a esperada.
        for i, (direction, expected) in enumerate(zip(directions, path[1:]),
                                                  start=1):
            res = self.move(direction)
            pos = tuple(int(v) for v in res.robot_pos)  # int8[2] -> ints
            if not res.success or pos != expected:
                self.get_logger().error(
                    f'Passo {i} ({direction}) falhou: esperado {expected}, '
                    f'robô em {pos}')
                return False
            if step_delay > 0:
                time.sleep(step_delay)

        self.get_logger().info(
            f'Alvo alcançado em {len(directions)} passos! '
            f'Sequência: {" ".join(directions)}')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = Part1Navigator()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
