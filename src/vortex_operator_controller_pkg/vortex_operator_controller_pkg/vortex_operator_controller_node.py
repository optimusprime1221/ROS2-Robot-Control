#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse

from geometry_msgs.msg import Twist, PoseStamped
from tf2_msgs.msg import TFMessage

from sfr_coursework2_interface_package.action import DroneControl # pyright: ignore[reportMissingImports]


class VortexOperatorController(Node):

    def __init__(self):
        super().__init__('vortex_operator_controller_node')

        self.cmd_pub = self.create_publisher(
            Twist,
            '/model/box/cmd_vel',
            10
        )

        self.pose_sub = self.create_subscription(
            TFMessage,
            '/model/box/pose',
            self.pose_callback,
            10
        )

        self.current_pose = None

        self.action_server = ActionServer(
            self,
            DroneControl,
            'vortex_operator/set_pose',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback
        )

        self.get_logger().info('vortex_operator_controller_node ready')

    # -----------------------------------------------------

    def pose_callback(self, msg: TFMessage):
        if not msg.transforms:
            return

        t = msg.transforms[0]

        ps = PoseStamped()
        ps.header = t.header
        ps.pose.position.x = t.transform.translation.x
        ps.pose.position.y = t.transform.translation.y
        ps.pose.position.z = t.transform.translation.z
        ps.pose.orientation = t.transform.rotation

        self.current_pose = ps

    # -----------------------------------------------------

    def goal_callback(self, goal_request):
        self.get_logger().info('Goal accepted')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel request accepted')
        self.stop_box()
        return CancelResponse.ACCEPT

    # -----------------------------------------------------

    def distance(self, a: PoseStamped, b: PoseStamped):
        dx = a.pose.position.x - b.pose.position.x
        dy = a.pose.position.y - b.pose.position.y
        dz = a.pose.position.z - b.pose.position.z
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    # -----------------------------------------------------

    def stop_box(self):
        self.cmd_pub.publish(Twist())

    # -----------------------------------------------------

    def execute_callback(self, goal_handle):
        self.get_logger().info('Executing goal')

        target = goal_handle.request.desired_pose
        feedback = DroneControl.Feedback()
        result = DroneControl.Result()

        # Wait a short time for first pose
        start_wait = time.time()
        while self.current_pose is None:
            if time.time() - start_wait > 1.0:
                self.get_logger().error('No pose received from Gazebo')
                result.success = False
                goal_handle.abort()
                return result
            time.sleep(0.01)

        Kp = 1.2
        vmax = 1.0
        tolerance = 0.1
        timeout = 5.0

        start_time = time.time()

        while time.time() - start_time < timeout:
            curr = self.current_pose

            if curr is None:
                time.sleep(0.01)
                continue

            dx = target.pose.position.x - curr.pose.position.x
            dy = target.pose.position.y - curr.pose.position.y
            dz = target.pose.position.z - curr.pose.position.z

            dist = math.sqrt(dx * dx + dy * dy + dz * dz)

            feedback.current_pose = curr
            goal_handle.publish_feedback(feedback)

            if dist <= tolerance:
                self.stop_box()
                result.success = True
                goal_handle.succeed()
                self.get_logger().info('Target reached within 0.1 m')
                return result

            cmd = Twist()
            cmd.linear.x = max(-vmax, min(vmax, Kp * dx))
            cmd.linear.y = max(-vmax, min(vmax, Kp * dy))
            cmd.linear.z = max(-vmax, min(vmax, Kp * dz))

            self.cmd_pub.publish(cmd)

            time.sleep(0.02)

        self.stop_box()
        self.get_logger().info('Timeout — goal aborted')
        result.success = False
        goal_handle.abort()
        return result


def main(args=None):
    try:
        rclpy.init(args=args)
        node = VortexOperatorController()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(e)


if __name__ == '__main__':
    main()