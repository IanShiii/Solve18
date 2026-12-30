import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from solve18_interfaces.srv import SolveCube


class Solver(Node):
    def __init__(self):
        super().__init__('solve18_solver')
        self.solve_service = self.create_service(SolveCube, '~/solve', self.on_solve)

    def on_solve(self, request: SolveCube.Request, response: SolveCube.Response):
        self.get_logger().warning('Cube detection and solving are not implemented.')
        response.cube_state = ''
        response.solution = ''
        response.pusher_1_face = ''
        response.pusher_2_face = ''
        response.pusher_3_face = ''
        return response


def main(args=None):
    rclpy.init(args=args)
    node = Solver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
