import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from solve18_interfaces.srv import ScanAndSolveCube


class Solver(Node):
    def __init__(self):
        super().__init__('solve18_solver')
        self.scan_and_solve_service = self.create_service(
            ScanAndSolveCube, '~/scan_and_solve', self.on_scan_and_solve)

    def on_scan_and_solve(
        self, request: ScanAndSolveCube.Request, response: ScanAndSolveCube.Response
    ):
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
