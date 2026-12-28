import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from .cube_markers import cube_marker_array
from .moves import apply_move, parse_move


MOVE_NS = 500_000_000


class Visualizer(Node):
    def __init__(self):
        super().__init__('solve18_visualizer')

        self.cube_state: str | None = None
        self.preview_states: list[str] = []
        self.moves: list[str] = []
        self.move_index = 0
        self.elapsed_ns = 0
        self.playback_timer = self.create_timer(1 / 30, self.animate)
        self.playback_timer.cancel()

        self.cube_state_subscription = self.create_subscription(
            String, 'solve18_orchestrator/cube_state', self.on_cube_state, 10)
        self.solution_subscription = self.create_subscription(
            String, 'solve18_orchestrator/solution', self.on_solution, 10)

        self.marker_array_publisher = self.create_publisher(
            MarkerArray, 'solve18_visualizer/marker_array',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.rewind_service = self.create_service(Trigger, '~/rewind', self.on_rewind)
        self.play_pause_service = self.create_service(Trigger, '~/play_pause', self.on_play_pause)
        self.fast_forward_service = self.create_service(
            Trigger, '~/fast_forward', self.on_fast_forward)

    def on_cube_state(self, message: String) -> None:
        self.playback_timer.cancel()
        try:
            markers = cube_marker_array(message.data, self.get_clock().now().to_msg())
        except ValueError as error:
            self.get_logger().warning(f'Ignoring invalid cube state: {error}')
            return
        self.marker_array_publisher.publish(markers)
        if self.cube_state is not None:
            self.moves.clear()
        self.cube_state = message.data
        self.preview_states = [message.data]
        self.move_index = 0
        self.elapsed_ns = 0

    def on_solution(self, message: String) -> None:
        self.playback_timer.cancel()
        moves = message.data.split()
        try:
            for move in moves:
                parse_move(move)
        except ValueError as error:
            self.get_logger().warning(str(error))
            moves = []
        self.moves = moves
        if self.cube_state is not None:
            self.preview_states = [self.cube_state]
            if self.move_index or self.elapsed_ns:
                self.show_move(0)

    def show_move(self, index: int) -> None:
        """Keep earlier states for exact rewind without changing the original scan."""
        if index == len(self.preview_states):
            self.preview_states.append(apply_move(self.preview_states[-1], self.moves[index - 1]))
        self.move_index = index
        self.elapsed_ns = 0
        self.render()

    def render(self) -> None:
        """Label the active turn or the most recently completed move."""
        active = self.elapsed_ns > 0
        number = self.move_index + int(active)
        label = f'{number}/{len(self.moves)}  {self.moves[number - 1]}' if number else ''
        turn = parse_move(self.moves[self.move_index]) if active else None
        self.marker_array_publisher.publish(cube_marker_array(
            self.preview_states[self.move_index], self.get_clock().now().to_msg(),
            preview=True, turn=turn, progress=self.elapsed_ns / MOVE_NS, label=label))

    def animate(self) -> None:
        """Use elapsed ROS time so frame rendering cost does not set the turn speed."""
        self.elapsed_ns = self.get_clock().now().nanoseconds - self.start_ns
        if self.elapsed_ns >= MOVE_NS:
            self.start_ns += MOVE_NS
            self.advance()
        else:
            self.render()

    def on_rewind(self, request, response):
        self.playback_timer.cancel()
        if self.elapsed_ns:
            self.show_move(self.move_index)
            return Trigger.Response(success=True, message='Returned to start of turn.')
        if self.move_index == 0:
            return Trigger.Response(success=False, message='Already at the start.')
        self.show_move(self.move_index - 1)
        return Trigger.Response(success=True, message=f'Rewound to move {self.move_index}.')

    def on_play_pause(self, request, response):
        if not self.playback_timer.is_canceled():
            self.playback_timer.cancel()
            return Trigger.Response(success=True, message='Preview paused.')
        if self.cube_state is None or not self.moves:
            return Trigger.Response(
                success=False, message='No cube state provided or no moves to preview.')
        if self.move_index == len(self.moves):
            self.show_move(0)
        self.start_ns = self.get_clock().now().nanoseconds - self.elapsed_ns
        self.playback_timer.reset()
        return Trigger.Response(success=True, message='Preview playing.')

    def on_fast_forward(self, request, response):
        self.playback_timer.cancel()
        if self.cube_state is None or self.move_index == len(self.moves):
            return Trigger.Response(success=False, message='No next move.')
        self.advance()
        return Trigger.Response(success=True, message=f'Advanced to move {self.move_index}.')

    def advance(self) -> None:
        if self.move_index >= len(self.moves):
            self.playback_timer.cancel()
            return
        move = self.moves[self.move_index]
        self.show_move(self.move_index + 1)
        self.get_logger().info(f'Move {self.move_index}/{len(self.moves)}: {move}')
        if self.move_index == len(self.moves):
            self.playback_timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = Visualizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
