#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode

from math import sqrt
from rclpy.qos import QoSProfile, ReliabilityPolicy


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')

        # ───────── STATE ─────────
        self.state = State()
        self.pose = PoseStamped()
        self.have_position = False
        self.stream_start = None

        # ───────── SUBSCRIBERS ─────────
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_cb,
            10
        )

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.pose_sub = self.create_subscription(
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

        # ───────── MISSION PARAMS ─────────
        self.phase = 'INIT'
        self.takeoff_height = 60.0
        self.wp_index = 0
        self.tolerance = 0.3

        # ───────── SETPOINT ─────────
        self.setpoint = PoseStamped()
        self.setpoint.pose.orientation.w = 1.0

        self.waypoints = [
            (0.5, 0.0, self.takeoff_height),
            (10.0, 0.0, self.takeoff_height),
            (10.0, 30.0, self.takeoff_height),
            (0.0, 30.0, self.takeoff_height),
            (0.5, 0.0, self.takeoff_height)
        ]

        # ───────── TIMER ─────────
        self.timer = self.create_timer(0.05, self.run)  # 20 Hz

        self.get_logger().info("Mission Manager READY (ArduPilot-correct GUIDED takeoff)")

    # ───────── CALLBACKS ─────────

    def state_cb(self, msg):
        self.state = msg

    def pose_cb(self, msg):
        self.pose = msg
        self.have_position = True

        # Initialize setpoint once
        if self.phase == 'INIT':
            self.setpoint.pose.position.x = msg.pose.position.x
            self.setpoint.pose.position.y = msg.pose.position.y
            self.setpoint.pose.position.z = msg.pose.position.z

    # ───────── HELPERS ─────────

    def publish_setpoint(self):
        self.setpoint.header.stamp = self.get_clock().now().to_msg()
        self.setpoint.header.frame_id = "local_origin"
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
        # ALWAYS stream setpoints (ArduPilot requirement)
        self.publish_setpoint()

        if not self.state.connected:
            return

        # 1️⃣ WAIT FOR POSITION
        if self.phase == 'INIT':
            if not self.have_position:
                self.get_logger().info("Waiting for position estimate...", throttle_duration_sec=2.0)
                return

            self.phase = 'STREAM'
            self.stream_start = self.get_clock().now()
            self.get_logger().info("Position OK → Setting GUIDED mode")
        
        # 3️⃣ STREAM SETPOINTS (satisfy pre-arm requirement)
        elif self.phase == 'STREAM':
            self.setpoint.pose.position.z = self.takeoff_height
            elapsed = (self.get_clock().now() - self.stream_start).nanoseconds / 1e9
            if elapsed > 2.0:
                self.phase = 'SET_MODE'
                self.get_logger().info("Setpoint stream OK → Setting GUIDED mode")

        # 2️⃣ SET GUIDED MODE
        elif self.phase == 'SET_MODE':
            if self.state.mode != 'GUIDED':
                req = SetMode.Request()
                req.custom_mode = 'GUIDED'
                self.mode_client.call_async(req)
            else:
                self.phase = 'ARM'
                self.get_logger().info("GUIDED mode set → Arming drone")

        # 4️⃣ ARM
        elif self.phase == 'ARM':
            if not self.state.armed:
                req = CommandBool.Request()
                req.value = True
                self.arm_client.call_async(req)
            else:
                self.phase = 'TAKEOFF'
                self.get_logger().info("ARMED → Initiating takeoff via Z setpoint")


        # 5️⃣ TAKEOFF (Z SETPOINT CLIMB)
        elif self.phase == 'TAKEOFF':
            if self.pose.pose.position.z >= self.takeoff_height - 0.3:
                self.phase = 'MISSION'
                self.get_logger().info("✈️ Takeoff complete → Starting mission")

        # 6️⃣ WAYPOINT MISSION
        elif self.phase == 'MISSION':
            if self.wp_index >= len(self.waypoints):
                self.phase = 'COMPLETE'
                self.get_logger().info("✅ Mission completed")
                return

            wp = self.waypoints[self.wp_index]
            self.set_target(wp[0], wp[1], wp[2])

            if self.distance_to(wp) < self.tolerance:
                self.get_logger().info(f"✓ WP{self.wp_index} reached")
                self.wp_index += 1

        # 7️⃣ HOLD FINAL POSITION
        elif self.phase == 'COMPLETE':
            final_wp = self.waypoints[-1]
            self.set_target(final_wp[0], final_wp[1], final_wp[2])


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
