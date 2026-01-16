#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode


class FlightReadyNode(Node):
    def __init__(self):
        super().__init__('flight_ready_node')

        # --- Drone state ---
        self.state = State()

        # --- Subscriber ---
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_callback,
            10
        )

        # --- Service clients ---
        self.arming_client = self.create_client(
            CommandBool,
            '/mavros/cmd/arming'
        )

        self.mode_client = self.create_client(
            SetMode,
            '/mavros/set_mode'
        )

        # --- Control loop ---
        self.timer = self.create_timer(1.0, self.control_loop)

        self.get_logger().info("🟢 FlightReady node started")

    def state_callback(self, msg):
        self.state = msg

    def control_loop(self):
        # 1️⃣ Wait for MAVROS connection
        if not self.state.connected:
            self.get_logger().info("⏳ Waiting for MAVROS...")
            return

        # 2️⃣ Ensure GUIDED mode
        if self.state.mode != 'GUIDED':
            self.get_logger().info("🔄 Setting GUIDED mode")
            req = SetMode.Request()
            req.custom_mode = 'GUIDED'
            self.mode_client.call_async(req)
            return

        # 3️⃣ Ensure armed
        if not self.state.armed:
            self.get_logger().info("🔐 Arming vehicle")
            req = CommandBool.Request()
            req.value = True
            self.arming_client.call_async(req)
            return

        # 4️⃣ Hold ready state
        self.get_logger().info("✅ Vehicle READY (GUIDED + ARMED)")


def main(args=None):
    rclpy.init(args=args)
    node = FlightReadyNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
#vel_pub
#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped

class VelocitySetpointPublisher(Node):

    def __init__(self):
        super().__init__('velocity_setpoint_publisher')

        self.cmd = TwistStamped()
        # Initialize with zero velocity
        self.cmd.twist.linear.x = 0.0
        self.cmd.twist.linear.y = 0.0
        self.cmd.twist.linear.z = 0.0
        self.cmd.twist.angular.x = 0.0
        self.cmd.twist.angular.y = 0.0
        self.cmd.twist.angular.z = 0.0

        self.sub = self.create_subscription(
            TwistStamped,
            '/mission/cmd_vel',
            self.cmd_cb,
            10
        )

        self.pub = self.create_publisher(
            TwistStamped,
            '/mavros/setpoint_velocity/cmd_vel',
            10
        )

        self.timer = self.create_timer(0.05, self.publish)  # 20 Hz

        self.get_logger().info("Velocity Setpoint Publisher READY")

    def cmd_cb(self, msg):
        self.cmd = msg

    def publish(self):
        # ALWAYS publish, even if no command received yet
        # This ensures continuous setpoint stream required by MAVROS
        self.cmd.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.cmd)


def main(args=None):
    rclpy.init(args=args)
    node = VelocitySetpointPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()