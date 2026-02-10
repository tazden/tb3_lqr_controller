from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from .utils import wrap_to_pi, quat_to_yaw, dlqr, clamp


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


class LQRTb3Controller(Node):
    def __init__(self) -> None:
        super().__init__("tb3_lqr_controller")

        # Parameters
        self.declare_parameter("goal_x", 2.0)
        self.declare_parameter("goal_y", 0.0)
        self.declare_parameter("goal_yaw", 0.0)
        self.declare_parameter("use_goal_yaw", True)

        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")

        self.declare_parameter("control_rate_hz", 20.0)

        self.declare_parameter("v_max", 0.22)
        self.declare_parameter("w_max", 2.84)

        self.declare_parameter("v_ref_max", 0.18)
        self.declare_parameter("k_ref", 0.8)
        self.declare_parameter("slowdown_dist", 0.35)

        self.declare_parameter("pos_tolerance", 0.06)
        self.declare_parameter("yaw_tolerance", 0.10)

        self.declare_parameter("Q_diag", [10.0, 10.0, 3.0])
        self.declare_parameter("R_diag", [0.8, 1.2])

        self.declare_parameter("k_yaw", 2.5)

        self.goal = Pose2D(
            float(self.get_parameter("goal_x").value),
            float(self.get_parameter("goal_y").value),
            float(self.get_parameter("goal_yaw").value),
        )
        self.use_goal_yaw = bool(self.get_parameter("use_goal_yaw").value)

        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)

        self.v_max = float(self.get_parameter("v_max").value)
        self.w_max = float(self.get_parameter("w_max").value)

        self.v_ref_max = float(self.get_parameter("v_ref_max").value)
        self.k_ref = float(self.get_parameter("k_ref").value)
        self.slowdown_dist = float(self.get_parameter("slowdown_dist").value)

        self.pos_tol = float(self.get_parameter("pos_tolerance").value)
        self.yaw_tol = float(self.get_parameter("yaw_tolerance").value)

        Q_diag = np.array(self.get_parameter("Q_diag").value, dtype=float)
        R_diag = np.array(self.get_parameter("R_diag").value, dtype=float)
        self.Q = np.diag(Q_diag)
        self.R = np.diag(R_diag)

        self.k_yaw = float(self.get_parameter("k_yaw").value)

        rate_hz = float(self.get_parameter("control_rate_hz").value)
        self.dt = 1.0 / max(1e-6, rate_hz)

        # State
        self.pose: Optional[Pose2D] = None
        self.start_pose: Optional[Pose2D] = None

        # Reference point along straight line to goal
        self.ref_x: Optional[float] = None
        self.ref_y: Optional[float] = None
        self.ref_yaw: Optional[float] = None
        self.line_yaw: Optional[float] = None

        # ROS I/O
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.odom_sub = self.create_subscription(Odometry, self.odom_topic, self._on_odom, 10)

        self.timer = self.create_timer(self.dt, self._on_timer)

        self.get_logger().info(
            f"LQR controller started. odom='{self.odom_topic}', cmd_vel='{self.cmd_vel_topic}', goal=({self.goal.x:.2f}, {self.goal.y:.2f}, {self.goal.yaw:.2f})"
        )

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        self.pose = Pose2D(float(p.x), float(p.y), float(yaw))

        if self.start_pose is None:
            self.start_pose = Pose2D(self.pose.x, self.pose.y, self.pose.yaw)
            dx = self.goal.x - self.start_pose.x
            dy = self.goal.y - self.start_pose.y
            self.line_yaw = math.atan2(dy, dx) if (abs(dx) + abs(dy)) > 1e-9 else self.goal.yaw
            self.ref_x = self.start_pose.x
            self.ref_y = self.start_pose.y
            self.ref_yaw = self.line_yaw
            self.get_logger().info(
                f"Start pose latched at ({self.start_pose.x:.2f}, {self.start_pose.y:.2f}, {self.start_pose.yaw:.2f}). Line yaw={self.line_yaw:.2f} rad"
            )

    def _publish_cmd(self, v: float, w: float) -> None:
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.cmd_pub.publish(t)

    def _stop(self) -> None:
        self._publish_cmd(0.0, 0.0)

    def _on_timer(self) -> None:
        if self.pose is None or self.start_pose is None or self.ref_x is None or self.ref_y is None or self.ref_yaw is None:
            return

        # Compute distance to goal
        dxg = self.goal.x - self.pose.x
        dyg = self.goal.y - self.pose.y
        dist_to_goal = math.hypot(dxg, dyg)

        # Finish criteria: position reached
        if dist_to_goal <= self.pos_tol:
            if not self.use_goal_yaw:
                self._stop()
                return

            yaw_err = wrap_to_pi(self.goal.yaw - self.pose.yaw)
            if abs(yaw_err) <= self.yaw_tol:
                self._stop()
                return

            # Rotate in place to reach goal yaw
            w = clamp(self.k_yaw * yaw_err, -self.w_max, self.w_max)
            self._publish_cmd(0.0, w)
            return

        # Update reference point along line
        assert self.line_yaw is not None

        # distance from reference to goal
        drx = self.goal.x - self.ref_x
        dry = self.goal.y - self.ref_y
        dist_ref_to_goal = math.hypot(drx, dry)

        # Reference forward speed profile
        v_ref = min(self.v_ref_max, self.k_ref * dist_ref_to_goal)
        # slowdown near goal using current robot distance (more robust)
        if dist_to_goal < self.slowdown_dist:
            v_ref *= max(0.1, dist_to_goal / self.slowdown_dist)

        step = v_ref * self.dt
        if step > dist_ref_to_goal:
            step = dist_ref_to_goal

        self.ref_x += step * math.cos(self.line_yaw)
        self.ref_y += step * math.sin(self.line_yaw)
        self.ref_yaw = self.line_yaw

        # Build linearized model around reference (world frame)
        # State e = [x - x_ref, y - y_ref, yaw - yaw_ref]
        theta = self.ref_yaw

        A = np.array(
            [
                [0.0, 0.0, -v_ref * math.sin(theta)],
                [0.0, 0.0,  v_ref * math.cos(theta)],
                [0.0, 0.0, 0.0],
            ],
            dtype=float,
        )
        B = np.array(
            [
                [math.cos(theta), 0.0],
                [math.sin(theta), 0.0],
                [0.0,            1.0],
            ],
            dtype=float,
        )

        # Discretize (Euler)
        Ad = np.eye(3) + A * self.dt
        Bd = B * self.dt

        # LQR gain
        K, _ = dlqr(Ad, Bd, self.Q, self.R)

        # Error state
        ex = self.pose.x - self.ref_x
        ey = self.pose.y - self.ref_y
        et = wrap_to_pi(self.pose.yaw - self.ref_yaw)
        e = np.array([[ex], [ey], [et]], dtype=float)

        # Control = u_ref - K e
        # u_ref = [v_ref, w_ref] with w_ref=0 for straight line
        u_err = -(K @ e)  # 2x1
        v = v_ref + float(u_err[0, 0])
        w = 0.0 + float(u_err[1, 0])

        # Clamp
        v = clamp(v, -self.v_max, self.v_max)
        w = clamp(w, -self.w_max, self.w_max)

        self._publish_cmd(v, w)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LQRTb3Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
