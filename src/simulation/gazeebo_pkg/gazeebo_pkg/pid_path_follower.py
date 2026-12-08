#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class PidPathFollower(Node):
    def __init__(self):
        super().__init__('pid_path_follower')

        self.declare_parameter('target_x', 2.0)
        self.declare_parameter('target_y', 1.5)
        self.declare_parameter('lookahead_dist', 0.5)
        self.declare_parameter('kp', 1.8)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.25)
        self.declare_parameter('kp_lin', 0.8)
        self.declare_parameter('max_lin_vel', 0.4)
        self.declare_parameter('max_ang_vel', 1.5)
        self.declare_parameter('goal_tolerance', 0.10)
        self.add_on_set_parameters_callback(self.on_param_change)

        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(Path, '/plan', self.plan_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.odom_received = False
        self.current_plan = []

        self.prev_e_theta = 0.0
        self.integral_e_theta = 0.0
        self.last_target = (None, None)
        self.last_time = self.get_clock().now()

        self.create_timer(0.05, self.control_loop)

    def odom_callback(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.theta = yaw_from_quaternion(msg.pose.pose.orientation)
        self.odom_received = True

    def plan_callback(self, msg: Path):
        self.current_plan = msg.poses
        self.integral_e_theta = 0.0
        self.prev_e_theta = 0.0


    def on_param_change(self, params):
        for p in params:
            if p.name in ('target_x', 'target_y'):
                self.current_plan = []
                self.integral_e_theta = 0.0
                self.prev_e_theta = 0.0
                self.last_target = None
        return SetParametersResult(successful=True)

    def get_goal_point(self, lookahead: float):
        if self.current_plan:
            for pose_stamped in self.current_plan:
                wx = pose_stamped.pose.position.x
                wy = pose_stamped.pose.position.y
                if math.hypot(wx - self.x, wy - self.y) >= lookahead:
                    return wx, wy
            end = self.current_plan[-1].pose.position
            return end.x, end.y

        return (
            float(self.get_parameter('target_x').value),
            float(self.get_parameter('target_y').value),
        )

    def control_loop(self):
        if not self.odom_received:
            return

        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0.0:
            return

        lookahead = float(self.get_parameter('lookahead_dist').value)
        kp = float(self.get_parameter('kp').value)
        ki = float(self.get_parameter('ki').value)
        kd = float(self.get_parameter('kd').value)
        kp_lin = float(self.get_parameter('kp_lin').value)
        max_v = float(self.get_parameter('max_lin_vel').value)
        max_w = float(self.get_parameter('max_ang_vel').value)
        tol = float(self.get_parameter('goal_tolerance').value)

        gx, gy = self.get_goal_point(lookahead)

        if not self.current_plan and (gx, gy) != self.last_target:
            self.integral_e_theta = 0.0
            self.prev_e_theta = 0.0
            self.last_target = (gx, gy)

        if self.current_plan:
            final_p = self.current_plan[-1].pose.position
            dist_to_goal = math.hypot(final_p.x - self.x, final_p.y - self.y)
        else:
            dist_to_goal = math.hypot(gx - self.x, gy - self.y)

        cmd = Twist()
        if dist_to_goal <= tol:
            self.integral_e_theta = 0.0
            self.cmd_pub.publish(cmd)
            return

        dx = gx - self.x
        dy = gy - self.y
        e_d = math.hypot(dx, dy)
        desired_yaw = math.atan2(dy, dx)
        e_theta = math.atan2(
            math.sin(desired_yaw - self.theta),
            math.cos(desired_yaw - self.theta),
        )

        self.integral_e_theta = max(-1.0, min(1.0, self.integral_e_theta + e_theta * dt))
        d_theta = (e_theta - self.prev_e_theta) / dt
        self.prev_e_theta = e_theta

        omega = kp * e_theta + ki * self.integral_e_theta + kd * d_theta
        omega = max(-max_w, min(max_w, omega))

        v = kp_lin * e_d * max(0.0, math.cos(e_theta))
        v = max(0.0, min(max_v, v))

        cmd.linear.x = v
        cmd.angular.z = omega
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PidPathFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
