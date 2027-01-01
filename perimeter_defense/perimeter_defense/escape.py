"""Moves a robot that stands still out of the place it cannot turn in."""
from action_msgs.msg import GoalStatus
from nav2_msgs.action import BackUp, DriveOnHeading
from rclpy.action import ActionClient
from rclpy.duration import Duration


class Escape:
    """A short straight move by the Nav2 behaviour server: back, or forward if the back is
    not free. Nothing is switched off for it: both behaviours check the local costmap all
    the way, so a robot with a person behind it stays where it is."""

    def __init__(self, node, robot: str, distance: float, speed: float):
        self.node, self.robot = node, robot
        self.distance, self.speed = distance, speed
        self.clients = [ActionClient(node, BackUp, f'/{robot}/backup'),
                        ActionClient(node, DriveOnHeading, f'/{robot}/drive_on_heading')]
        self.seq = 0            # number of the move; answers to an older one are ignored
        self.busy = False
        self.handle = None

    def start(self) -> bool:
        self.cancel()
        return self._try(0)

    def _try(self, k: int) -> bool:
        while k < len(self.clients) and not self.clients[k].server_is_ready():
            k += 1
        if k >= len(self.clients):
            self.busy = False
            return False
        goal = (BackUp if k == 0 else DriveOnHeading).Goal()
        goal.target.x, goal.speed = float(self.distance), float(self.speed)
        goal.time_allowance = Duration(seconds=2.0 * self.distance / self.speed).to_msg()
        self.seq += 1
        self.busy = True
        future = self.clients[k].send_goal_async(goal)
        future.add_done_callback(lambda f, s=self.seq: self._accepted(f.result(), s, k))
        return True

    def _accepted(self, handle, seq: int, k: int) -> None:
        if seq != self.seq:             # cancelled before the answer came
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self._try(k + 1)
            return
        self.handle = handle
        handle.get_result_async().add_done_callback(
            lambda f, s=seq: self._done(f.result().status, s, k))

    def _done(self, status: int, seq: int, k: int) -> None:
        if seq != self.seq:
            return
        self.handle = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.busy = False
        elif not self._try(k + 1):
            self.node.get_logger().warn(f'{self.robot}: no free way out, neither back nor forward')

    def cancel(self) -> None:
        self.seq += 1
        self.busy = False
        if self.handle is not None:
            self.handle.cancel_goal_async()
            self.handle = None
