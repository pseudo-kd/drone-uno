#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from mavros_msgs.msg import State
from mavros_msgs.srv import CommandTOL,CommandBool, SetMode


class TakeoffNode(Node):
    def __init__(self):
        super().__init__('takeoff_node')

        self.state = State()
        self.takeoff_sent = False
        self.phase = 'SET_MODE'

        # --- Subscriber ---
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_callback,
            10
        )

        # --- Service client ---
        self.takeoff_client = self.create_client(
            CommandTOL, 
            '/mavros/cmd/takeoff'
        )
        self.arm_client = self.create_client(
            CommandBool,
            '/mavros/cmd/arming'
        )

        self.mode_client = self.create_client(
            SetMode,
            '/mavros/set_mode'
        )

        # --- Timer ---
        self.timer = self.create_timer(1.0, self.control_loop)

        self.get_logger().info("🛫 Takeoff node started")

    def state_callback(self, msg):
        self.state = msg

    def control_loop(self):
        if not self.state.connected:
            return

        # 2️⃣ SET GUIDED MODE
        elif self.phase == 'SET_MODE':
            if self.state.mode != 'GUIDED':
                req = SetMode.Request()
                req.custom_mode = 'GUIDED'
                self.mode_client.call_async(req)
            else:
                self.phase = 'ARM'
                self.stream_start = self.get_clock().now()
                self.get_logger().info("🧭 GUIDED set → streaming setpoints")
        
        # 3️⃣ ARM
        elif self.phase == 'ARM':
            if not self.state.armed:
                req = CommandBool.Request()
                req.value = True
                self.arm_client.call_async(req)
            else:
                if not self.takeoff_sent:
                    self.phase = 'TAKEOFF'
                    self.get_logger().info("🔓 Arming complete → taking off")


        #  Send takeoff command
        elif self.phase == 'TAKEOFF':
            
            if not self.takeoff_sent:
                self.get_logger().info("🚀 Sending takeoff command")
                req = CommandTOL.Request()
                req.altitude = 5.0      
                req.latitude = 0.0
                req.longitude = 0.0
                req.min_pitch = 0.0
                req.yaw = 0.0

                self.takeoff_client.call_async(req)
                self.takeoff_sent = True
                self.get_logger().info("✅ Takeoff command sent")

        # # 5️⃣ TAKEOFF (PURE POSITION CONTROL)
        # elif self.phase == 'TAKEOFF':
        #     self.setpoint.pose.position.z = self.takeoff_height

        #     if self.pose.pose.position.z >= self.takeoff_height - 0.3:
        #         self.phase = 'MISSION'
        #         self.get_logger().info("✈️ Takeoff complete → mission start")

        # # 6️⃣ WAYPOINT MISSION
        # elif self.phase == 'MISSION':
        #     if self.wp_index >= len(self.waypoints):
        #         self.phase = 'HOLD'
        #         self.get_logger().info("✅ Mission complete")
        #         return

        #     wp = self.waypoints[self.wp_index]
        #     self.set_target(wp[0], wp[1], wp[2])

        #     if self.distance_to(wp) < self.tolerance:
        #         self.get_logger().info(f"✓ Reached WP{self.wp_index}")
        #         self.wp_index += 1

        # # 7️⃣ HOLD FINAL POSITION
        # elif self.phase == 'HOLD':
        #     wp = self.waypoints[-1]
        #     self.set_target(wp[0], wp[1], wp[2])
def main(args=None):
    rclpy.init(args=args)
    node = TakeoffNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
