#!/usr/bin/env python3
"""FLS path follower — tracks the A* path on /plan.

Sign conventions (important for rules to make sense):
  dist_to_line  > 0  →  robot is LEFT  of path  → needs right turn (angular < 0)
  dist_to_line  < 0  →  robot is RIGHT of path  → needs left  turn (angular > 0)
  angle_with_line > 0  →  robot heading is LEFT  of path direction (frontLeft/left)
  angle_with_line < 0  →  robot heading is RIGHT of path direction (frontRight/right)
  angular output  > 0  →  left  turn (ROS convention: +z = CCW)
  angular output  < 0  →  right turn

Subscribes: /plan (nav_msgs/Path), /odom (nav_msgs/Odometry)
Publishes:  /cmd_vel (geometry_msgs/Twist)
"""
import math

import numpy as np
import skfuzzy as fuzz
from skfuzzy import control as ctrl

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path


# ---------------------------------------------------------------------------
# FLS definition
# ---------------------------------------------------------------------------

def _build_fls():
    u_dist  = np.arange(-10.0, 10.01, 0.05)
    u_angle = np.arange(-math.pi, math.pi + 0.001, 0.01)
    u_out   = np.arange(-1.0, 1.01, 0.01)

    dist_to_line    = ctrl.Antecedent(u_dist,  'dist_to_line')
    angle_with_line = ctrl.Antecedent(u_angle, 'angle_with_line')
    angular         = ctrl.Consequent(u_out,   'angular')

    # ---- dist_to_line MFs -------------------------------------------------
    dist_to_line['negativeHigh'] = fuzz.trimf(u_dist, [-10.0, -10.0,  -3.0])
    dist_to_line['negativeLow']  = fuzz.trimf(u_dist, [ -4.0,  -1.5,   0.0])
    dist_to_line['positiveLow']  = fuzz.trimf(u_dist, [  0.0,   1.5,   4.0])
    dist_to_line['positiveHigh'] = fuzz.trimf(u_dist, [  3.0,  10.0,  10.0])

    # ---- angle_with_line MFs ----------------------------------------------
    pi = math.pi
    angle_with_line['right']      = fuzz.trimf(u_angle, [ -pi,  -pi,  -0.5])
    angle_with_line['frontRight'] = fuzz.trimf(u_angle, [-1.2,  -0.5,  0.0])
    angle_with_line['front']      = fuzz.trimf(u_angle, [-0.4,   0.0,  0.4])
    angle_with_line['frontLeft']  = fuzz.trimf(u_angle, [  0.0,  0.5,  1.2])
    angle_with_line['left']       = fuzz.trimf(u_angle, [  0.5,  pi,   pi])

    # ---- angular output MFs -----------------------------------------------
    # positive = left turn, negative = right turn (standard ROS angular.z)
    angular['hardLeft']  = fuzz.trimf(u_out, [ 0.6,  1.0,  1.0])
    angular['left']      = fuzz.trimf(u_out, [ 0.1,  0.4,  0.7])
    angular['straight']  = fuzz.trimf(u_out, [-0.2,  0.0,  0.2])
    angular['right']     = fuzz.trimf(u_out, [-0.7, -0.4, -0.1])
    angular['hardRight'] = fuzz.trimf(u_out, [-1.0, -1.0, -0.6])

    # ---- Rule base --------------------------------------------------------
    # OR antecedents split into separate rules (scikit-fuzzy evaluates each
    # rule independently and aggregates the outputs).
    #
    # Rule I:   far LEFT of path AND heading away (left/frontLeft) → hard right
    # Rule II:  far RIGHT of path AND heading away (right/frontRight) → hard left
    # Rule III: slightly LEFT AND facing forward → gentle right
    # Rule IV:  slightly LEFT AND already correcting right → hold straight
    # Rule V:   slightly RIGHT AND facing forward → gentle left
    # Rule VI:  slightly RIGHT AND already correcting left → hold straight
    d  = dist_to_line
    aw = angle_with_line
    rules = [
        ctrl.Rule(d['positiveHigh'] & aw['frontLeft'],  angular['hardRight']),  # I a
        ctrl.Rule(d['positiveHigh'] & aw['left'],        angular['hardRight']),  # I b
        ctrl.Rule(d['negativeHigh'] & aw['frontRight'], angular['hardLeft']),   # II a
        ctrl.Rule(d['negativeHigh'] & aw['right'],       angular['hardLeft']),   # II b
        ctrl.Rule(d['positiveLow']  & aw['front'],       angular['right']),      # III
        ctrl.Rule(d['positiveLow']  & aw['frontRight'],  angular['straight']),   # IV
        ctrl.Rule(d['negativeLow']  & aw['front'],       angular['left']),       # V
        ctrl.Rule(d['negativeLow']  & aw['frontLeft'],   angular['straight']),   # VI
    ]

    system = ctrl.ControlSystem(rules)
    return ctrl.ControlSystemSimulation(system)


_FLS = _build_fls()


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _compute_errors(rx, ry, ryaw, path_poses):
    """Return (cross_track_error, heading_error) for the nearest path segment.

    cross_track_error > 0  →  robot LEFT  of path
    heading_error     > 0  →  robot facing LEFT of path direction
    """
    min_dist = float('inf')
    cte = 0.0
    heading_err = 0.0

    for i in range(len(path_poses) - 1):
        ax = path_poses[i].pose.position.x
        ay = path_poses[i].pose.position.y
        bx = path_poses[i + 1].pose.position.x
        by = path_poses[i + 1].pose.position.y

        dx, dy = bx - ax, by - ay
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-6:
            continue

        # Project robot onto segment [0, 1]
        t = ((rx - ax) * dx + (ry - ay) * dy) / (seg_len ** 2)
        t = max(0.0, min(1.0, t))
        nx, ny = ax + t * dx, ay + t * dy
        dist = math.hypot(rx - nx, ry - ny)

        if dist < min_dist:
            min_dist = dist
            # Signed CTE: cross product (b-a) × (robot-a), normalized
            cte = (dx * (ry - ay) - dy * (rx - ax)) / seg_len
            heading_err = _wrap(ryaw - math.atan2(dy, dx))

    return cte, heading_err


# ---------------------------------------------------------------------------
# ROS 2 node
# ---------------------------------------------------------------------------

class PathFollowerFLS(Node):
    def __init__(self):
        super().__init__('path_follower_fls')

        self.declare_parameter('linear_speed',   0.25)   # m/s — constant for exp1
        self.declare_parameter('goal_tolerance', 0.4)    # m
        self.declare_parameter('control_rate',   20.0)   # Hz
        # Fallback P-gains used when no FLS rule fires for the current input combo.
        self.declare_parameter('k_cte',          0.3)
        self.declare_parameter('k_heading',      0.5)

        g = self.get_parameter
        self.linear_speed   = g('linear_speed').value
        self.goal_tolerance = g('goal_tolerance').value
        self.k_cte          = g('k_cte').value
        self.k_heading      = g('k_heading').value

        self.robot_x   = None
        self.robot_y   = None
        self.robot_yaw = 0.0
        self.path      = []
        self._goal_reached = False

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self._odom_cb, 10)
        self.create_subscription(Path,     'plan', self._plan_cb, 10)
        self.create_timer(1.0 / g('control_rate').value, self._tick)

        self.get_logger().info(
            f'path_follower_fls ready  v={self.linear_speed} m/s  '
            f'goal_tol={self.goal_tolerance} m'
        )

    def _odom_cb(self, msg):
        self.robot_x   = msg.pose.pose.position.x
        self.robot_y   = msg.pose.pose.position.y
        self.robot_yaw = _yaw_from_quaternion(msg.pose.pose.orientation)

    def _plan_cb(self, msg):
        self.path = msg.poses
        self._goal_reached = False
        n = len(self.path)
        self.get_logger().info(f'New path received ({n} waypoints) — following.')

    def _tick(self):
        if self.robot_x is None or len(self.path) < 2:
            return

        twist = Twist()

        # Goal-reached check
        goal = self.path[-1].pose.position
        if math.hypot(goal.x - self.robot_x, goal.y - self.robot_y) < self.goal_tolerance:
            if not self._goal_reached:
                self.get_logger().info('Goal reached — stopping.')
                self._goal_reached = True
            self.cmd_pub.publish(twist)
            return
        self._goal_reached = False

        cte, heading_err = _compute_errors(
            self.robot_x, self.robot_y, self.robot_yaw, self.path
        )

        cte_in    = float(np.clip(cte,         -10.0,    10.0))
        angle_in  = float(np.clip(heading_err, -math.pi, math.pi))

        try:
            _FLS.input['dist_to_line']    = cte_in
            _FLS.input['angle_with_line'] = angle_in
            _FLS.compute()
            angular_out = float(_FLS.output['angular'])
        except Exception:
            # No rule fired for this input combination — P-controller fallback.
            # Negative signs: positive cte (left of path) → negative angular (right turn).
            angular_out = float(np.clip(
                -self.k_cte * cte_in - self.k_heading * angle_in, -1.0, 1.0
            ))
            self.get_logger().debug(
                f'FLS fallback  cte={cte_in:.2f}  angle={math.degrees(angle_in):.1f}°',
                throttle_duration_sec=1.0,
            )

        twist.linear.x  = self.linear_speed
        twist.angular.z = float(np.clip(angular_out, -1.0, 1.0))
        self.cmd_pub.publish(twist)

        self.get_logger().debug(
            f'cte={cte:.3f} m  hdg={math.degrees(heading_err):.1f}°  '
            f'w={angular_out:.3f} rad/s',
            throttle_duration_sec=0.5,
        )


def main():
    rclpy.init()
    node = PathFollowerFLS()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
