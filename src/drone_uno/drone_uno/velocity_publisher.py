#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from geometry_msgs.msg import TwistStamped, PoseStamped

from rclpy.qos import QoSProfile, ReliabilityPolicy


class GuidedVelocityTakeoff(Node):

    def __init__(self):
        super().__init__('guided_velocity_takeoff')

        # ───── State ─────
        self.state = State()
        self.pose = PoseStamped()
        self.have_position = False
        self.mode_sent = False
        self.arm_sent = False


        self.cmd = TwistStamped()
        # Initialize with zero velocity
        self.cmd.twist.linear.x = 0.0
        self.cmd.twist.linear.y = 0.0
        self.cmd.twist.linear.z = 0.0
        self.cmd.twist.angular.x = 0.0
        self.cmd.twist.angular.y = 0.0
        self.cmd.twist.angular.z = 0.0

        self.phase = 'INIT'
        self.takeoff_height = 10.0      # meters
        self.climb_rate = 0.8           # m/s
        self.alt_tolerance = 0.3

        # ───── Subscribers ─────
        self.state_sub = self.create_subscription(
            State, '/mavros/state', self.state_cb, 10
        )

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self.pose_cb,
            qos
        )

        # ───── Publisher ─────
        self.vel_pub = self.create_publisher(
            TwistStamped,
            '/mavros/setpoint_velocity/cmd_vel',
            10
        )

        # ───── Services ─────
        self.arm_client = self.create_client(
            CommandBool, '/mavros/cmd/arming'
        )
        self.mode_client = self.create_client(
            SetMode, '/mavros/set_mode'
        )

        # ───── Timer ─────
        self.timer = self.create_timer(0.05, self.run)  # 20 Hz

        self.get_logger().info("GUIDED Velocity Takeoff Node READY")

    # ───────── Callbacks ─────────

    def state_cb(self, msg):
        self.state = msg

    def pose_cb(self, msg):
        self.pose = msg
        self.have_position = True

    # ───────── Helpers ─────────

    def publish_velocity(self):
        vel = TwistStamped()
        vel.header.stamp = self.get_clock().now().to_msg()
        vel.header.frame_id = "base_link"
        vel.twist.linear.x = self.cmd.twist.linear.x
        vel.twist.linear.y = self.cmd.twist.linear.y
        vel.twist.linear.z = self.cmd.twist.linear.z
        vel.twist.angular.x = self.cmd.twist.angular.x
        vel.twist.angular.y = self.cmd.twist.angular.y
        vel.twist.angular.z = self.cmd.twist.angular.z
        self.vel_pub.publish(vel)

    # ───────── Main Loop ─────────

    def run(self): 

        if not self.state.connected:
            return

        # 1️⃣ Wait for position
        if self.phase == 'INIT':
            if not self.have_position:
                self.get_logger().info(
                    "Waiting for local position...", throttle_duration_sec=2.0
                )
                return
            self.home_z = self.pose.pose.position.z
            self.phase = 'STREAM'
            self.stream_start = self.get_clock().now()
            self.get_logger().info("Position OK → starting velocity stream")

        # 2️⃣ Stream velocity before mode switch
        elif self.phase == 'STREAM':
            self.publish_velocity() 
            elapsed = (self.get_clock().now() - self.stream_start).nanoseconds / 1e9
            if elapsed > 2.0:
                self.phase = 'SET_MODE'
                self.get_logger().info("Velocity stream OK → setting GUIDED")

        # 3️⃣ Set GUIDED
        elif self.phase == 'SET_MODE':
            self.publish_velocity()
            if self.state.mode != 'GUIDED' and not self.mode_sent:
                req = SetMode.Request()
                req.custom_mode = 'GUIDED'
                self.mode_client.call_async(req)
                self.mode_sent = True
            else:
                self.phase = 'ARM'
                self.get_logger().info("GUIDED set → arming")

        # 4️⃣ Arm
        elif self.phase == 'ARM':
            self.publish_velocity() 
            if not self.state.armed and not self.arm_sent:
                req = CommandBool.Request()
                req.value = True
                self.arm_client.call_async(req)
                self.arm_sent = True
            else:
                self.phase = 'TAKEOFF'
                self.get_logger().info("ARMED → climbing")

        # 5️⃣ Takeoff (velocity climb)
        elif self.phase == 'TAKEOFF':
            self.cmd.twist.linear.z = self.climb_rate
            self.publish_velocity() 

            if self.pose.pose.position.z >= self.home_z + self.takeoff_height:
                self.phase = 'HOLD'
                self.get_logger().info("✈️ Takeoff complete → holding altitude")

        # 6️⃣ Hold altitude
        elif self.phase == 'HOLD':
            self.cmd.twist.linear.z = 0.0
            self.publish_velocity() 


def main(args=None):
    rclpy.init(args=args)
    node = GuidedVelocityTakeoff()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
