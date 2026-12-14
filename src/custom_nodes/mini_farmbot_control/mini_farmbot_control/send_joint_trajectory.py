from __future__ import annotations

from typing import List, Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future

from control_msgs.action import FollowJointTrajectory
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

from mini_farmbot_control.joint_limits import find_violations, joint_limits_from_urdf


class JointTrajectory1Client(Node):
    def __init__(self) -> None:
        super().__init__('joint_trajectory_1_client')

        self.declare_parameter('controller_name', 'joint_trajectory_controller')
        self.declare_parameter(
            'joint_names',
            ['x_joint', 'y_joint', 'z_joint'],
        )
        # Standardziel innerhalb der Grenzen des Mini Farmbot:
        # Y 0..0.27 m (ab linkem Endschalter), Z -0.20..0 m (ab oberem Endschalter, unten = negativ)
        self.declare_parameter('positions', [0.2, 0.05, -0.05])
        self.declare_parameter('duration_sec', 4.0)
        # Absicherung: Ziel vor dem Senden gegen die Gelenkgrenzen im Robotermodell pruefen
        self.declare_parameter('check_limits', True)
        self.declare_parameter('limits_timeout_sec', 5.0)

        self._controller_name = str(self.get_parameter('controller_name').value)
        self._joint_names: List[str] = list(self.get_parameter('joint_names').value)
        self._positions: List[float] = [float(value) for value in self.get_parameter('positions').value]
        self._duration_sec = float(self.get_parameter('duration_sec').value)
        self._check_limits = bool(self.get_parameter('check_limits').value)
        self._limits_timeout_sec = float(self.get_parameter('limits_timeout_sec').value)

        if len(self._joint_names) != len(self._positions):
            raise ValueError('joint_names and positions must have the same length')

        action_name = f'/{self._controller_name}/follow_joint_trajectory'
        self._client = ActionClient(self, FollowJointTrajectory, action_name)

    def _wait_for_robot_description(self) -> Optional[str]:
        """Liest das Robotermodell vom Topic /robot_description (vom robot_state_publisher,
        dauerhaft gespeichert -> kommt auch bei spaetem Abonnieren an)."""
        future: Future = Future()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)

        def on_description(msg: String) -> None:
            if not future.done():
                future.set_result(msg.data)

        subscription = self.create_subscription(String, '/robot_description', on_description, qos)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self._limits_timeout_sec)
        self.destroy_subscription(subscription)
        return future.result() if future.done() else None

    def _target_within_limits(self) -> bool:
        """Absicherung: Ziel nur senden, wenn es innerhalb der Gelenkgrenzen des Robotermodells liegt."""
        urdf = self._wait_for_robot_description()
        if urdf is None:
            self.get_logger().error(
                f'Kein Robotermodell auf /robot_description innerhalb von {self._limits_timeout_sec:.0f} s '
                'empfangen -> Grenzen nicht pruefbar, Ziel wird NICHT gesendet '
                '(laeuft die Simulation bzw. hardware.launch.py?)')
            return False
        try:
            limits = joint_limits_from_urdf(urdf, self._joint_names)
        except ValueError as error:
            self.get_logger().error(f'Grenzen nicht lesbar: {error} -> Ziel wird NICHT gesendet')
            return False

        violations = find_violations(self._joint_names, self._positions, limits)
        if violations:
            self.get_logger().error('Ziel abgelehnt, ausserhalb der Gelenkgrenzen:')
            for violation in violations:
                self.get_logger().error(f'  {violation}')
            return False

        self.get_logger().info(
            'Ziel innerhalb der Grenzen: ' + ', '.join(
                f'{name} [{lower:.3f}, {upper:.3f}]' for name, (lower, upper) in limits.items()))
        return True

    def send_goal(self) -> None:
        if self._check_limits and not self._target_within_limits():
            rclpy.shutdown()
            return

        self.get_logger().info(f'Waiting for action server: /{self._controller_name}/follow_joint_trajectory')
        if not self._client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Trajectory action server not available')
            rclpy.shutdown()
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self._joint_names

        point = JointTrajectoryPoint()
        point.positions = self._positions
        point.time_from_start.sec = int(self._duration_sec)
        point.time_from_start.nanosec = int((self._duration_sec - int(self._duration_sec)) * 1e9)
        goal.trajectory.points = [point]

        self.get_logger().info(
            f'Sending trajectory for joints {self._joint_names} with positions {self._positions}'
        )

        send_goal_future = self._client.send_goal_async(goal, feedback_callback=self._feedback_callback)
        send_goal_future.add_done_callback(self._goal_response_callback)

    def _feedback_callback(self, feedback_msg: FollowJointTrajectory.FeedbackMessage) -> None:
        self.get_logger().debug(f'Feedback: {feedback_msg.feedback}')

    def _goal_response_callback(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Trajectory goal rejected')
            rclpy.shutdown()
            return

        self.get_logger().info('Trajectory goal accepted')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future) -> None:
        result = future.result().result
        self.get_logger().info(f'Trajectory execution finished with error_code={result.error_code}')
        rclpy.shutdown()


def main() -> None:
    rclpy.init()
    node = JointTrajectory1Client()
    node.send_goal()
    try:
        if rclpy.ok():
            rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
