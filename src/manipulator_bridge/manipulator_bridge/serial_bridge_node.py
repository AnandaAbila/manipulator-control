from typing import Optional

import rclpy
from rclpy.node import Node
import serial
from std_msgs.msg import Int32MultiArray


class SerialBridgeNode(Node):
    """Subscribes to /joint_steps and streams framed ASCII step targets to STM32."""

    def __init__(self) -> None:
        super().__init__('serial_bridge_node')

        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)

        port: str = self.get_parameter('serial_port').get_parameter_value().string_value
        baud: int = self.get_parameter('baud_rate').get_parameter_value().integer_value

        self.serial_conn: Optional[serial.Serial] = None
        self._connect_serial(port, baud)

        self.steps_sub = self.create_subscription(
            Int32MultiArray,
            '/joint_steps',
            self.steps_callback,
            10,
        )

    def _connect_serial(self, port: str, baud: int) -> None:
        """Attempt serial connection; fall back to dry-run logging if MCU is unplugged."""
        try:
            self.serial_conn = serial.Serial(port=port, baudrate=baud, timeout=0.1)
            self.get_logger().info(f'Connected to STM32 on {port} @ {baud} bps.')
        except serial.SerialException as err:
            self.serial_conn = None
            self.get_logger().warn(
                f'Serial port {port} unavailable ({err}). Running in DRY-RUN mode.'
            )

    def steps_callback(self, msg: Int32MultiArray) -> None:
        """Format 4 integer step targets into <j1,j2,j3,j4>\\n and transmit."""
        if len(msg.data) != 4:
            self.get_logger().warn(f'Expected 4 joint step values, received {len(msg.data)}.')
            return

        packet: str = f'<{msg.data[0]},{msg.data[1]},{msg.data[2]},{msg.data[3]}>\n'

        if self.serial_conn is not None and self.serial_conn.is_open:
            self.serial_conn.write(packet.encode('utf-8'))
            self.get_logger().info(f'Sent to STM32: {packet.strip()}')
        else:
            self.get_logger().info(f'[DRY-RUN] Serial payload: {packet.strip()}')

    def destroy_node(self) -> None:
        """Close serial port cleanly on shutdown."""
        if self.serial_conn is not None and self.serial_conn.is_open:
            self.serial_conn.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SerialBridgeNode()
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
