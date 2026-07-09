#!/usr/bin/env python3
"""Blended FLS: path following + human avoidance (Option 1 — output blending).

Two independent FLS systems run every tick:
  - PATH FLS   → (path_angular)        from cross-track + heading error
  - HUMAN FLS  → (human_linear, human_angular)  from dist/angle to nearest human

Alpha blending weight (0 = pure path, 1 = pure avoidance):
  alpha = clip((influence_range - dist_human) / influence_range, 0, 1)

Final commands:
  linear.x  = (1-alpha) * linear_speed  +  alpha * human_linear
  angular.z = (1-alpha) * path_angular  +  alpha * human_angular

Subscribes: /plan (Path), /odom (Odometry), /people (People)
Publishes:  /cmd_vel (Twist)
"""
import math

import numpy as np
import skfuzzy as fuzz
from skfuzzy import control as ctrl

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from people_msgs.msg import People


# ---------------------------------------------------------------------------
# PATH FOLLOWING FLS  (cross-track error + heading error → angular)
# ---------------------------------------------------------------------------

def _build_path_fls():
    u_dist  = np.arange(-10.0, 10.01, 0.05)
    u_angle = np.arange(-math.pi, math.pi + 0.001, 0.01)
    u_out   = np.arange(-1.0, 1.01, 0.01)

    d  = ctrl.Antecedent(u_dist,  'dist_to_line')
    aw = ctrl.Antecedent(u_angle, 'angle_with_line')
    ag = ctrl.Consequent(u_out,   'path_angular')

    d['negativeHigh'] = fuzz.trimf(u_dist, [-10.0, -10.0,  -3.0])
    d['negativeLow']  = fuzz.trimf(u_dist, [ -4.0,  -1.5,   0.0])
    d['positiveLow']  = fuzz.trimf(u_dist, [  0.0,   1.5,   4.0])
    d['positiveHigh'] = fuzz.trimf(u_dist, [  3.0,  10.0,  10.0])

    pi = math.pi
    aw['right']      = fuzz.trimf(u_angle, [ -pi,  -pi,  -0.5])
    aw['frontRight'] = fuzz.trimf(u_angle, [-1.2,  -0.5,  0.0])
    aw['front']      = fuzz.trimf(u_angle, [-0.4,   0.0,  0.4])
    aw['frontLeft']  = fuzz.trimf(u_angle, [  0.0,  0.5,  1.2])
    aw['left']       = fuzz.trimf(u_angle, [  0.5,  pi,   pi])

    ag['hardLeft']  = fuzz.trimf(u_out, [ 0.6,  1.0,  1.0])
    ag['left']      = fuzz.trimf(u_out, [ 0.1,  0.4,  0.7])
    ag['straight']  = fuzz.trimf(u_out, [-0.2,  0.0,  0.2])
    ag['right']     = fuzz.trimf(u_out, [-0.7, -0.4, -0.1])
    ag['hardRight'] = fuzz.trimf(u_out, [-1.0, -1.0, -0.6])

    rules = [
        ctrl.Rule(d['positiveHigh'] & aw['frontLeft'],  ag['hardRight']),
        ctrl.Rule(d['positiveHigh'] & aw['left'],        ag['hardRight']),
        ctrl.Rule(d['negativeHigh'] & aw['frontRight'], ag['hardLeft']),
        ctrl.Rule(d['negativeHigh'] & aw['right'],       ag['hardLeft']),
        ctrl.Rule(d['positiveLow']  & aw['front'],       ag['right']),
        ctrl.Rule(d['positiveLow']  & aw['frontRight'],  ag['straight']),
        ctrl.Rule(d['negativeLow']  & aw['front'],       ag['left']),
        ctrl.Rule(d['negativeLow']  & aw['frontLeft'],   ag['straight']),
    ]
    return ctrl.ControlSystemSimulation(ctrl.ControlSystem(rules))


# ---------------------------------------------------------------------------
# HUMAN AVOIDANCE FLS  (dist_human + angle_human → linear_speed, social_angular)
# ---------------------------------------------------------------------------

def _build_human_fls():
    u_dist_h  = np.arange(0.0,  5.01, 0.01)
    u_angle_h = np.arange(-math.pi, math.pi + 0.001, 0.01)
    u_linear  = np.arange(0.0,  0.61, 0.01)
    u_angular = np.arange(-1.0, 1.01, 0.01)

    dh = ctrl.Antecedent(u_dist_h,  'dist_human')
    ah = ctrl.Antecedent(u_angle_h, 'angle_human')
    lv = ctrl.Consequent(u_linear,  'human_linear')
    av = ctrl.Consequent(u_angular, 'human_angular')

    dh['very_close'] = fuzz.trimf(u_dist_h, [0.0, 0.0, 0.7])
    dh['close']      = fuzz.trimf(u_dist_h, [0.5, 1.2, 2.0])
    dh['medium']     = fuzz.trimf(u_dist_h, [1.5, 2.5, 3.5])
    dh['far']        = fuzz.trimf(u_dist_h, [3.0, 5.0, 5.0])

    pi = math.pi
    ah['left']        = fuzz.trimf(u_angle_h, [0.3,   pi,   pi])
    ah['front_left']  = fuzz.trimf(u_angle_h, [0.0,  0.5,  1.0])
    ah['front']       = fuzz.trimf(u_angle_h, [-0.4,  0.0,  0.4])
    ah['front_right'] = fuzz.trimf(u_angle_h, [-1.0, -0.5,  0.0])
    ah['right']       = fuzz.trimf(u_angle_h, [ -pi,  -pi, -0.3])

    lv['stop']   = fuzz.trimf(u_linear, [0.0,  0.0,  0.05])
    lv['slow']   = fuzz.trimf(u_linear, [0.0,  0.15, 0.30])
    lv['medium'] = fuzz.trimf(u_linear, [0.2,  0.35, 0.50])
    lv['fast']   = fuzz.trimf(u_linear, [0.4,  0.60, 0.60])

    # positive angular.z = LEFT turn, negative = RIGHT turn (ROS convention)
    av['hard_left']  = fuzz.trimf(u_angular, [ 0.5,  1.0,  1.0])
    av['left']       = fuzz.trimf(u_angular, [ 0.0,  0.4,  0.8])
    av['straight']   = fuzz.trimf(u_angular, [-0.2,  0.0,  0.2])
    av['right']      = fuzz.trimf(u_angular, [-0.8, -0.4,  0.0])
    av['hard_right'] = fuzz.trimf(u_angular, [-1.0, -1.0, -0.5])

    rules = [
        ctrl.Rule(dh['very_close'],
                  (lv['stop'], av['straight'])),
        ctrl.Rule(dh['close'] & ah['front'],
                  (lv['slow'], av['right'])),
        ctrl.Rule(dh['close'] & ah['front_left'],
                  (lv['slow'], av['right'])),
        ctrl.Rule(dh['close'] & ah['front_right'],
                  (lv['slow'], av['left'])),
        ctrl.Rule(dh['close'] & ah['left'],
                  (lv['medium'], av['right'])),
        ctrl.Rule(dh['close'] & ah['right'],
                  (lv['medium'], av['left'])),
        ctrl.Rule(dh['medium'],
                  (lv['medium'], av['straight'])),
        ctrl.Rule(dh['far'],
                  (lv['fast'], av['straight'])),
    ]
    return ctrl.ControlSystemSimulation(ctrl.ControlSystem(rules))


_PATH_FLS  = _build_path_fls()
_HUMAN_FLS = _build_human_fls()


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _path_errors(rx, ry, ryaw, path_poses):
    """Signed cross-track error and heading error to nearest path segment."""
    min_dist = float('inf')
    cte = heading_err = 0.0
    for i in range(len(path_poses) - 1):
        ax = path_poses[i].pose.position.x
        ay = path_poses[i].pose.position.y
        bx = path_poses[i + 1].pose.position.x
        by = path_poses[i + 1].pose.position.y
        dx, dy = bx - ax, by - ay
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-6:
            continue
        t = max(0.0, min(1.0, ((rx - ax) * dx + (ry - ay) * dy) / seg_len ** 2))
        nx, ny = ax + t * dx, ay + t * dy
        dist = math.hypot(rx - nx, ry - ny)
        if dist < min_dist:
            min_dist = dist
            cte = (dx * (ry - ay) - dy * (rx - ax)) / seg_len
            heading_err = _wrap(ryaw - math.atan2(dy, dx))
    return cte, heading_err


# ---------------------------------------------------------------------------
# ROS 2 node
# ---------------------------------------------------------------------------

class SocialPathFollower(Node):
    def __init__(self):
        super().__init__('social_path_follower')

        self.declare_parameter('linear_speed',       0.4)
        self.declare_parameter('goal_tolerance',     0.4)
        self.declare_parameter('control_rate',       20.0)
        self.declare_parameter('human_influence_range', 5.0)
        self.declare_parameter('k_cte',              0.3)
        self.declare_parameter('k_heading',          0.5)

        g = self.get_parameter
        self.linear_speed        = g('linear_speed').value
        self.goal_tolerance      = g('goal_tolerance').value
        self.human_influence_range = g('human_influence_range').value
        self.k_cte               = g('k_cte').value
        self.k_heading           = g('k_heading').value

        self.robot_x   = None
        self.robot_y   = None
        self.robot_yaw = 0.0
        self.path      = []
        self.people    = []
        self._goal_reached = False

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom',   self._odom_cb,   10)
        self.create_subscription(Path,     'plan',   self._plan_cb,   10)
        self.create_subscription(People,   'people', self._people_cb, 10)
        self.create_timer(1.0 / g('control_rate').value, self._tick)

        self.get_logger().info(
            f'social_path_follower ready  '
            f'v={self.linear_speed} m/s  influence_range={self.human_influence_range} m'
        )

    def _odom_cb(self, msg):
        self.robot_x   = msg.pose.pose.position.x
        self.robot_y   = msg.pose.pose.position.y
        self.robot_yaw = _yaw_from_quaternion(msg.pose.pose.orientation)

    def _plan_cb(self, msg):
        self.path = msg.poses
        self._goal_reached = False
        self.get_logger().info(f'New path received ({len(self.path)} waypoints).')

    def _people_cb(self, msg):
        self.people = msg.people

    # ------------------------------------------------------------------

    def _tick(self):
        if self.robot_x is None or len(self.path) < 2:
            return

        twist = Twist()

        # Goal-reached check
        goal = self.path[-1].pose.position
        if math.hypot(goal.x - self.robot_x, goal.y - self.robot_y) < self.goal_tolerance:
            if not self._goal_reached:
                self.get_logger().info('Goal reached.')
                self._goal_reached = True
            self.cmd_pub.publish(twist)
            return
        self._goal_reached = False

        # ---- PATH FLS ------------------------------------------------
        cte, heading_err = _path_errors(
            self.robot_x, self.robot_y, self.robot_yaw, self.path
        )
        try:
            _PATH_FLS.input['dist_to_line']    = float(np.clip(cte, -10.0, 10.0))
            _PATH_FLS.input['angle_with_line'] = float(np.clip(heading_err, -math.pi, math.pi))
            _PATH_FLS.compute()
            path_angular = float(_PATH_FLS.output['path_angular'])
        except Exception:
            path_angular = float(np.clip(
                -self.k_cte * cte - self.k_heading * heading_err, -1.0, 1.0
            ))

        # ---- HUMAN FLS -----------------------------------------------
        nearest_dist  = self.human_influence_range
        nearest_angle = 0.0
        for person in self.people:
            dx   = person.position.x - self.robot_x
            dy   = person.position.y - self.robot_y
            dist = math.hypot(dx, dy)
            if dist < nearest_dist:
                nearest_dist  = dist
                nearest_angle = _wrap(math.atan2(dy, dx) - self.robot_yaw)

        try:
            _HUMAN_FLS.input['dist_human']  = float(np.clip(nearest_dist, 0.0, 5.0))
            _HUMAN_FLS.input['angle_human'] = float(np.clip(nearest_angle, -math.pi, math.pi))
            _HUMAN_FLS.compute()
            human_linear  = float(_HUMAN_FLS.output['human_linear'])
            human_angular = float(_HUMAN_FLS.output['human_angular'])
        except Exception as exc:
            self.get_logger().warn(
                f'Human FLS failed ({exc})', throttle_duration_sec=2.0
            )
            human_linear  = self.linear_speed
            human_angular = 0.0

        # ---- ALPHA BLEND ---------------------------------------------
        # alpha=0 → pure path following; alpha=1 → pure human avoidance
        alpha = float(np.clip(
            1.0 - nearest_dist / self.human_influence_range, 0.0, 1.0
        ))

        final_linear  = (1.0 - alpha) * self.linear_speed + alpha * human_linear
        final_angular = (1.0 - alpha) * path_angular      + alpha * human_angular

        twist.linear.x  = float(np.clip(final_linear,  0.0,  self.linear_speed))
        twist.angular.z = float(np.clip(final_angular, -1.0,  1.0))
        self.cmd_pub.publish(twist)

        self.get_logger().debug(
            f'cte={cte:.2f} hdg={math.degrees(heading_err):.1f}° '
            f'α={alpha:.2f} dh={nearest_dist:.2f}  '
            f'lin={twist.linear.x:.2f} ang={twist.angular.z:.2f}',
            throttle_duration_sec=0.5,
        )


def main():
    rclpy.init()
    node = SocialPathFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
