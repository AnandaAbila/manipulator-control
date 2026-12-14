import math
import os
from typing import Optional, Tuple

from ament_index_python.packages import get_package_share_directory
import cv2
from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node

from manipulator_vision.detector import ColorTargetDetector, VisionConfig


class VisionNode(Node):
    """ROS 2 node that reads webcam frames, detects colored target, and publishes /target_point."""

    def __init__(self) -> None:
        super().__init__('vision_node')

        vision_share = get_package_share_directory('manipulator_vision')
        yaml_path = os.path.join(vision_share, 'config', 'vision_params.yaml')
        self.cfg = VisionConfig.from_yaml(yaml_path)

        self.detector = ColorTargetDetector(self.cfg)
        self.target_pub = self.create_publisher(Point, '/target_point', 10)

        self.cap = cv2.VideoCapture(self.cfg.camera_index)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.cfg.frame_width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.cfg.frame_height)

        if not self.cap.isOpened():
            self.get_logger().error(
                f'Failed to open camera at index {self.cfg.camera_index}'
            )

        self.last_published_xyz: Optional[Tuple[float, float, float]] = None
        self.min_publish_delta_m: float = 0.003  # 3 mm deadband to reduce jitter

        # Run vision loop at ~15 Hz
        self.timer = self.create_timer(0.066, self.timer_callback)
        self.get_logger().info(
            f'VisionNode started using camera_index={self.cfg.camera_index}. Press Q in preview window to close preview.'
        )

    def timer_callback(self) -> None:
        """Capture frame, detect target, publish world coordinates, and render preview."""
        if not self.cap.isOpened():
            return

        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('Failed to grab frame from camera.')
            return

        result = self.detector.process_frame(frame)

        if result.detected and result.world_xyz is not None:
            x_m, y_m, z_m = result.world_xyz
            if self._has_moved_enough((x_m, y_m, z_m)):
                msg = Point()
                msg.x = x_m
                msg.y = y_m
                msg.z = z_m
                self.target_pub.publish(msg)
                self.last_published_xyz = (x_m, y_m, z_m)

        cv2.imshow('Manipulator Vision (Laptop Webcam)', result.annotated_frame)
        cv2.waitKey(1)

    def _has_moved_enough(self, xyz: Tuple[float, float, float]) -> bool:
        """Return True if target moved beyond deadband threshold."""
        if self.last_published_xyz is None:
            return True
        dx = xyz[0] - self.last_published_xyz[0]
        dy = xyz[1] - self.last_published_xyz[1]
        dz = xyz[2] - self.last_published_xyz[2]
        return math.sqrt(dx * dx + dy * dy + dz * dz) >= self.min_publish_delta_m

    def destroy_node(self) -> None:
        """Release camera resource cleanly on shutdown."""
        if self.cap.isOpened():
            self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionNode()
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
