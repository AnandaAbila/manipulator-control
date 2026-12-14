import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32MultiArray

from manipulator_kinematics.kinematics import ArmDimensions, ManipulatorKinematics


class KinematicsNode(Node):
    """ROS 2 node that solves 4-DOF IK for target points and publishes joint states."""

    def __init__(self) -> None:
        super().__init__('kinematics_node')

        desc_share = get_package_share_directory('arm_4dof_description')
        yaml_path = os.path.join(desc_share, 'config', 'arm_dimensions.yaml')
        dimensions = ArmDimensions.from_yaml(yaml_path)

        self.solver = ManipulatorKinematics(dimensions)

        self.current_angles: List[float] = [0.0, 0.0, 0.0, 0.0]
        self.joint_names: List[str] = ['joint_1', 'joint_2', 'joint_3', 'joint_4']

        self.target_sub = self.create_subscription(
            Point,
            '/target_point',
            self.target_callback,
            10,
        )
        self.joint_state_pub = self.create_publisher(
            JointState,
            '/joint_states',
            10,
        )
        self.joint_steps_pub = self.create_publisher(
            Int32MultiArray,
            '/joint_steps',
            10,
        )
        self.timer = self.create_timer(0.05, self.publish_joint_states)

        self.get_logger().info(
            'KinematicsNode ready. Waiting for /target_point (x, y, z) in meters...'
        )

    def target_callback(self, msg: Point) -> None:
        """Compute IK when a new target coordinate arrives."""
        try:
            cmd = self.solver.compute_command(msg.x, msg.y, msg.z)
        except ValueError as err:
            self.get_logger().warn(f'IK rejected target: {err}')
            return

        self.current_angles = list(cmd.angles_rad)

        steps_msg = Int32MultiArray()
        steps_msg.data = list(cmd.steps)
        self.joint_steps_pub.publish(steps_msg)

        self.get_logger().info(
            f'Target ({msg.x:.3f}, {msg.y:.3f}, {msg.z:.3f}) -> '
            f'Steps {cmd.steps}'
        )

    def publish_joint_states(self) -> None:
        """Continuously publish current joint angles so RViz2/tf2 stays updated."""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = self.current_angles
        self.joint_state_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = KinematicsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
