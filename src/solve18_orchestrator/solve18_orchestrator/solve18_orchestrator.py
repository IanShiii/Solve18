import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from solve18_interfaces.srv import ExecuteSolution, ScanAndSolveCube
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Orchestrator(Node):
    """Coordinate cube scans, operator review and physical execution."""

    def __init__(self):
        super().__init__('solve18_orchestrator')

        self.camera_1_last_image: CompressedImage | None = None
        self.camera_2_last_image: CompressedImage | None = None

        self.last_scanned_cube_state: str | None = None
        self.last_pusher_faces: tuple[str, str, str] | None = None
        self.last_solution: str | None = None

        self.camera_1_image_subscription = self.create_subscription(
            CompressedImage, 'camera_1/image_raw/compressed',
            self.on_camera_1_image, qos_profile_sensor_data)
        self.camera_2_image_subscription = self.create_subscription(
            CompressedImage, 'camera_2/image_raw/compressed',
            self.on_camera_2_image, qos_profile_sensor_data)

        self.cube_state_publisher = self.create_publisher(String, '~/cube_state', 10)
        self.solution_publisher = self.create_publisher(String, '~/solution', 10)

        self.scan_and_solve_client = self.create_client(
            ScanAndSolveCube, 'solve18_solver/scan_and_solve')
        self.execute_client = self.create_client(ExecuteSolution, 'solve18_controller/execute')

        # Let new clicks reach the busy check while an earlier callback awaits a reply.
        self.button_group = ReentrantCallbackGroup()
        self.busy_message: str | None = None
        self.rescan_service = self.create_service(
            Trigger, '~/rescan', self.on_rescan, callback_group=self.button_group)
        self.confirm_and_execute_service = self.create_service(
            Trigger, '~/confirm_and_execute', self.on_confirm_and_execute,
            callback_group=self.button_group)

    def on_camera_1_image(self, image: CompressedImage) -> None:
        self.camera_1_last_image = image

    def on_camera_2_image(self, image: CompressedImage) -> None:
        self.camera_2_last_image = image

    async def on_rescan(self, request, response):
        if self.busy_message:
            return Trigger.Response(success=False, message=self.busy_message)

        self.last_scanned_cube_state = None
        self.last_pusher_faces = None
        self.last_solution = None

        if self.camera_1_last_image is None or self.camera_2_last_image is None:
            response.success = False
            response.message = 'Waiting for both camera images.'
            return response
        if not self.scan_and_solve_client.service_is_ready():
            response.success = False
            response.message = 'Solver unavailable.'
            return response

        scan_and_solve_request = ScanAndSolveCube.Request()
        scan_and_solve_request.camera_1_image = self.camera_1_last_image
        scan_and_solve_request.camera_2_image = self.camera_2_last_image

        self.busy_message = 'Solver is busy. Try again after the scan finishes.'

        try:
            result = await self.scan_and_solve_client.call_async(scan_and_solve_request)
            if result is None:
                response.success = False
                response.message = 'Solver returned no response.'
                return response
            if len(result.cube_state) != 150:
                response.success = False
                response.message = 'Solver did not return a 150-facelet cube state.'
                return response
            faces = (result.pusher_1_face, result.pusher_2_face, result.pusher_3_face)
            if any(len(face) != 1 or face not in 'URFDLB' for face in faces):
                response.success = False
                response.message = 'Expected one URFDLB face letter per pusher.'
                return response
            self.last_pusher_faces = faces
            self.last_scanned_cube_state = result.cube_state
            self.last_solution = result.solution
            self.cube_state_publisher.publish(String(data=result.cube_state))
            self.solution_publisher.publish(String(data=result.solution))
            response.success = True
            response.message = result.solution or 'No moves required.'
        except Exception as error:
            response.success = False
            response.message = f'Solver request failed: {error}'
        finally:
            self.busy_message = None
        return response

    async def on_confirm_and_execute(self, request, response):
        if self.busy_message:
            response.success = False
            response.message = self.busy_message
            return response
        if self.last_solution is None or self.last_pusher_faces is None:
            response.success = False
            response.message = 'No solution available to execute.'
            return response
        if not self.execute_client.service_is_ready():
            response.success = False
            response.message = 'Controller unavailable.'
            return response

        execute_request = ExecuteSolution.Request(
            solution=self.last_solution,
            pusher_1_face=self.last_pusher_faces[0],
            pusher_2_face=self.last_pusher_faces[1],
            pusher_3_face=self.last_pusher_faces[2],
        )

        self.busy_message = 'Waiting for the controller to accept the solution.'
        try:
            result: ExecuteSolution.Response | None = await self.execute_client.call_async(
                execute_request)
            if result is None:
                self.last_solution = None
                response.success = False
                response.message = 'Controller returned no response.'
                return response
            response.success = result.success
            response.message = result.message
            if result.success:
                self.last_solution = None
        except Exception as error:
            self.last_solution = None
            response.success = False
            response.message = f'Execution request failed: {error}'
        finally:
            self.busy_message = None
        return response


def main(args=None):
    rclpy.init(args=args)
    node = Orchestrator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
