#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL

from math import sqrt
from rclpy.qos import QoSProfile, ReliabilityPolicy


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')

        # ───────── STATE ─────────
        self.state = State()
        self.pose = PoseStamped()
        self.have_position = False

        # ───────── QoS (MAVROS COMPATIBLE) ─────────
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT

        # ───────── SUBSCRIBERS ─────────
        self.create_subscription(
            State,
            '/mavros/state',
            self.state_cb,
            10
        )

        self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self.pose_cb,
            qos
        )

        # ───────── PUBLISHER ─────────
        self.setpoint_pub = self.create_publisher(
            PoseStamped,
            '/mavros/setpoint_position/local',
            10
        )

        # ───────── SERVICES ─────────
        self.arm_client = self.create_client(
            CommandBool,
            '/mavros/cmd/arming'
        )

        self.mode_client = self.create_client(
            SetMode,
            '/mavros/set_mode'
        )
        self.takeoff_client = self.create_client(
            CommandTOL, 
            '/mavros/cmd/takeoff'
        )

        # ───────── MISSION ─────────
        self.phase = 'WAIT_POS'
        self.takeoff_height = 5.0
        self.takeoff_sent = False
        self.wp_index = 0
        self.tolerance = 0.3

        self.waypoints = [
            (0.0, 5.0, self.takeoff_height),
            (5.0, 5.0, self.takeoff_height),
            (5.0, -5.0, self.takeoff_height),
            (-5.0, -5.0, self.takeoff_height),
            (-5.0, 5.0, self.takeoff_height),
            (0.0, 5.0, self.takeoff_height),
            (0.0, 0.0, self.takeoff_height)
        ]

        # ───────── SETPOINT ─────────
        self.setpoint = PoseStamped()
        self.setpoint.header.frame_id = "local_origin"
        self.setpoint.pose.orientation.w = 1.0

        # ───────── TIMER ─────────
        self.timer = self.create_timer(0.05, self.run)  # 20 Hz

        self.get_logger().info("Mission Manager READY (ArduPilot GUIDED, position control)")

    # ───────── CALLBACKS ─────────

    def state_cb(self, msg):
        self.state = msg

    def pose_cb(self, msg):
        self.pose = msg
        self.have_position = True

        # Initialize setpoint at current position
        if self.phase == 'WAIT_POS':
            self.setpoint.pose.position.x = msg.pose.position.x
            self.setpoint.pose.position.y = msg.pose.position.y
            self.setpoint.pose.position.z = msg.pose.position.z

    # ───────── HELPERS ─────────

    def publish_setpoint(self):
        self.setpoint.header.stamp = self.get_clock().now().to_msg()
        self.setpoint_pub.publish(self.setpoint)

    def set_target(self, x, y, z):
        self.setpoint.pose.position.x = x
        self.setpoint.pose.position.y = y
        self.setpoint.pose.position.z = z

    def distance_to(self, wp):
        dx = self.pose.pose.position.x - wp[0]
        dy = self.pose.pose.position.y - wp[1]
        dz = self.pose.pose.position.z - wp[2]
        return sqrt(dx*dx + dy*dy + dz*dz)

    # ───────── MAIN LOOP ─────────

    def run(self):
        if not self.state.connected:
            return

        # 1️⃣ WAIT FOR POSITION
        if self.phase == 'WAIT_POS':
            if not self.have_position:
                return

            self.phase = 'SET_MODE'
            self.get_logger().info("Position OK setting GUIDED")

        # 2️⃣ SET GUIDED MODE
        elif self.phase == 'SET_MODE':
            if self.state.mode != 'GUIDED':
                req = SetMode.Request()
                req.custom_mode = 'GUIDED'
                self.mode_client.call_async(req)
            else:
                self.phase = 'ARM'
                self.get_logger().info("GUIDED set arming")

        # 4️⃣ ARM
        elif self.phase == 'ARM':
            if not self.state.armed:
                req = CommandBool.Request()
                req.value = True
                self.arm_client.call_async(req)
            else:
                self.phase = 'NAV'
                self.get_logger().info("ARMED taking off")

        # 5️⃣ TAKEOFF+NAVIGATE (POSITION CONTROL)
        elif self.phase == 'NAV':
            if not self.takeoff_sent:
                self.get_logger().info("Sending takeoff command")
                req = CommandTOL.Request()
                req.altitude = self.takeoff_height    
                req.latitude = 0.0
                req.longitude = 0.0
                req.min_pitch = 0.0
                req.yaw = 0.0

                self.takeoff_client.call_async(req)
                self.takeoff_sent = True
                self.get_logger().info("Takeoff command sent")
            else:
                # After takeoff, start waypoint mission
                if abs(self.pose.pose.position.z - self.takeoff_height) < 0.3:
                    if self.wp_index >= len(self.waypoints):
                        self.phase = 'RTL'
                        self.get_logger().info("Mission complete")
                        return

                    wp = self.waypoints[self.wp_index]
                    self.set_target(wp[0], wp[1], wp[2])
                    self.publish_setpoint()

                    if self.distance_to(wp) < self.tolerance:
                        self.get_logger().info(f"Reached WP{self.wp_index}")
                        self.wp_index += 1

        elif self.phase == 'RTL':
            if self.state.mode != 'RTL':
                req = SetMode.Request()
                req.custom_mode = 'RTL'
                self.mode_client.call_async(req)
                self.get_logger().info("Switching to RTL")
            else:
                return

def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
