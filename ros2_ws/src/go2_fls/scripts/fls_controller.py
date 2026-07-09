#!/usr/bin/env python3
"""Type-1 Fuzzy Logic System (T1-FLS) social navigation controller for the Go2.

Interface — identical permanent contract as stub_brain.py:
  IN   /people   people_msgs/People   ground-truth human positions (frame: map)
                                      position.z holds yaw; velocity is also set.
  IN   /odom     nav_msgs/Odometry    robot pose (odom frame == map frame here —
                                      the launch publishes a static identity TF).
  OUT  /cmd_vel  geometry_msgs/Twist  body-frame velocity command @ 20 Hz.

FLS architecture (T1, using scikit-fuzzy):
  Inputs
    dist_human  [0, 5] m      — distance to the nearest human in influence range
    angle_human [-π, π] rad   — bearing to that human in the robot body frame
                                 positive = human is to the LEFT of the robot
    dist_goal   [0, 10] m     — remaining distance to the goal
  Outputs
    linear_speed  [0, 0.6] m/s   — forward speed command (social component)
    social_angular [-1, 1] rad/s  — avoidance turn command (social component)

  The total angular command blends the FLS social term with a P-controller that
  steers the heading toward the goal:
    angular_total = social_angular + k_heading * heading_error
  clamped to max_angular_speed.

To evolve to IT2-FLS: replace _build_fls() with a pyit2fls system and widen
the membership functions into interval type-2 sets (upper/lower MFs). The ROS
node, safety floor, and goal-heading blending remain unchanged.
"""
import math

import numpy as np
import skfuzzy as fuzz
from skfuzzy import control as ctrl

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from people_msgs.msg import People


# ---------------------------------------------------------------------------
# FLS definition — built once at module load, reused every control tick.
# ---------------------------------------------------------------------------

def _build_fls():
    """Define universes, membership functions, rules, and compile the FLS."""

    # ---- Universes of discourse -------------------------------------------
    u_dist_human  = np.arange(0.0,  5.01, 0.01)
    u_angle_human = np.arange(-math.pi, math.pi + 0.001, 0.01)
    u_dist_goal   = np.arange(0.0, 10.01, 0.01)
    u_linear      = np.arange(0.0,  1.01, 0.01)
    u_angular     = np.arange(-1.0, 1.01, 0.01)

    # ---- Antecedents (inputs) ---------------------------------------------
    dist_human  = ctrl.Antecedent(u_dist_human,  'dist_human')
    angle_human = ctrl.Antecedent(u_angle_human, 'angle_human')
    dist_goal   = ctrl.Antecedent(u_dist_goal,   'dist_goal')

    # ---- Consequents (outputs) --------------------------------------------
    linear_speed   = ctrl.Consequent(u_linear,  'linear_speed')
    social_angular = ctrl.Consequent(u_angular, 'social_angular')

    # ---- Membership functions ---------------------------------------------
    # dist_human — how close is the nearest human?
    dist_human['very_close'] = fuzz.trimf(u_dist_human, [0.0, 0.0, 0.7])
    dist_human['close']      = fuzz.trimf(u_dist_human, [0.5, 1.2, 2.0])
    dist_human['medium']     = fuzz.trimf(u_dist_human, [1.5, 2.5, 3.5])
    dist_human['far']        = fuzz.trimf(u_dist_human, [3.0, 5.0, 5.0])

    # angle_human — where is the human relative to the robot's heading?
    #   Positive angle = human is to the LEFT; negative = to the RIGHT.
    pi = math.pi
    angle_human['left']        = fuzz.trimf(u_angle_human, [0.3,   pi,   pi])
    angle_human['front_left']  = fuzz.trimf(u_angle_human, [0.0,   0.5,  1.0])
    angle_human['front']       = fuzz.trimf(u_angle_human, [-0.4,  0.0,  0.4])
    angle_human['front_right'] = fuzz.trimf(u_angle_human, [-1.0, -0.5,  0.0])
    angle_human['right']       = fuzz.trimf(u_angle_human, [ -pi,  -pi, -0.3])

    # dist_goal — how far is the goal?
    dist_goal['near']   = fuzz.trimf(u_dist_goal, [0.0, 0.0, 2.0])
    dist_goal['medium'] = fuzz.trimf(u_dist_goal, [1.0, 3.5, 6.0])
    dist_goal['far']    = fuzz.trimf(u_dist_goal, [4.0, 10.0, 10.0])

    # linear_speed — how fast should the robot move forward?
    linear_speed['stop']   = fuzz.trimf(u_linear, [0.0,  0.0,  0.05])
    linear_speed['slow']   = fuzz.trimf(u_linear, [0.0,  0.15, 0.30])
    linear_speed['medium'] = fuzz.trimf(u_linear, [0.2,  0.35, 0.50])
    linear_speed['fast']   = fuzz.trimf(u_linear, [0.6,  1.0, 1.0])

    # social_angular — avoidance turn (positive = turn LEFT, away from right-side human)
    social_angular['hard_left']  = fuzz.trimf(u_angular, [-1.0, -1.0, -0.5])
    social_angular['left']       = fuzz.trimf(u_angular, [-0.8, -0.4,  0.0])
    social_angular['straight']   = fuzz.trimf(u_angular, [-0.2,  0.0,  0.2])
    social_angular['right']      = fuzz.trimf(u_angular, [ 0.0,  0.4,  0.8])
    social_angular['hard_right'] = fuzz.trimf(u_angular, [ 0.5,  1.0,  1.0])

    # ---- Rule base --------------------------------------------------------
    # Convention for angular output:
    #   positive social_angular = turn LEFT  (CCW, away from right-side obstacle)
    #   negative social_angular = turn RIGHT (CW,  away from left-side obstacle)
    #
    # TODO: this starter rule base encodes reasonable social proxemics.
    # Extend, remove, or retune rules as your research requires.
    rules = [
        # --- Safety: very close human, stop regardless of direction ----------
        ctrl.Rule(dist_human['very_close'],
                  (linear_speed['stop'], social_angular['straight'])),

        # --- Human directly ahead -------------------------------------------
        ctrl.Rule(dist_human['close'] & angle_human['front'],
                  (linear_speed['slow'], social_angular['right'])),

        # --- Human ahead and slightly left → slow, yield right --------------
        ctrl.Rule(dist_human['close'] & angle_human['front_left'],
                  (linear_speed['slow'], social_angular['right'])),

        # --- Human ahead and slightly right → slow, yield left --------------
        ctrl.Rule(dist_human['close'] & angle_human['front_right'],
                  (linear_speed['slow'], social_angular['left'])),

        # --- Human to the side (not in path) → keep speed, nudge away ------
        ctrl.Rule(dist_human['close'] & angle_human['left'],
                  (linear_speed['medium'], social_angular['right'])),
        ctrl.Rule(dist_human['close'] & angle_human['right'],
                  (linear_speed['medium'], social_angular['left'])),

        # --- Medium distance — cruise at moderate speed ---------------------
        ctrl.Rule(dist_human['medium'] & dist_goal['far'],
                  (linear_speed['medium'], social_angular['straight'])),
        ctrl.Rule(dist_human['medium'] & dist_goal['medium'],
                  (linear_speed['medium'], social_angular['straight'])),
        ctrl.Rule(dist_human['medium'] & dist_goal['near'],
                  (linear_speed['slow'],   social_angular['straight'])),

        # --- Human far away — goal distance drives speed --------------------
        ctrl.Rule(dist_human['far'] & dist_goal['far'],
                  (linear_speed['fast'],   social_angular['straight'])),
        ctrl.Rule(dist_human['far'] & dist_goal['medium'],
                  (linear_speed['medium'], social_angular['straight'])),
        ctrl.Rule(dist_human['far'] & dist_goal['near'],
                  (linear_speed['slow'],   social_angular['straight'])),
    ]

    system = ctrl.ControlSystem(rules)
    return ctrl.ControlSystemSimulation(system)


# Build once at import time — this takes ~1 s and is not repeated per tick.
_FLS = _build_fls()


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _clamp(value, limit):
    return max(-limit, min(limit, value))


def _wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------
# ROS 2 node
# ---------------------------------------------------------------------------

class FLSController(Node):
    def __init__(self):
        super().__init__('fls_controller')

        self.declare_parameter('goal_x',               4.0)
        self.declare_parameter('goal_y',               10.0)
        self.declare_parameter('goal_tolerance',       0.5)
        self.declare_parameter('control_rate',        20.0)
        self.declare_parameter('max_linear_speed',     1.0)
        self.declare_parameter('max_angular_speed',    1.0)
        self.declare_parameter('stop_distance',        0.5)
        self.declare_parameter('human_influence_range', 5.0)
        self.declare_parameter('k_heading',            1.2)

        g = self.get_parameter
        self.goal_x                = g('goal_x').value
        self.goal_y                = g('goal_y').value
        self.goal_tolerance        = g('goal_tolerance').value
        self.control_rate          = g('control_rate').value
        self.max_linear_speed      = g('max_linear_speed').value
        self.max_angular_speed     = g('max_angular_speed').value
        self.stop_distance         = g('stop_distance').value
        self.human_influence_range = g('human_influence_range').value
        self.k_heading             = g('k_heading').value

        self.robot_x   = None
        self.robot_y   = None
        self.robot_yaw = 0.0
        self.people    = []

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom',   self._odom_cb,   10)
        self.create_subscription(People,   'people', self._people_cb, 10)
        self.create_timer(1.0 / self.control_rate, self._control_tick)
        self._goal_reached_logged = False

        self.get_logger().info(
            f'fls_controller ready  goal=({self.goal_x:.2f}, {self.goal_y:.2f})  '
            f'{self.control_rate:.0f} Hz  v_max={self.max_linear_speed} m/s  '
            f'stop_dist={self.stop_distance} m'
        )

    # ---- Callbacks: just cache the latest message -------------------------

    def _odom_cb(self, msg):
        self.robot_x   = msg.pose.pose.position.x
        self.robot_y   = msg.pose.pose.position.y
        self.robot_yaw = _yaw_from_quaternion(msg.pose.pose.orientation)

    def _people_cb(self, msg):
        self.people = msg.people

    # ---- Control loop @ 20 Hz ---------------------------------------------

    def _control_tick(self):
        if self.robot_x is None:
            return

        twist = Twist()

        # Distance and direction to goal.
        to_goal_x   = self.goal_x - self.robot_x
        to_goal_y   = self.goal_y - self.robot_y
        dist_to_goal = math.hypot(to_goal_x, to_goal_y)

        if dist_to_goal < self.goal_tolerance:
            if not self._goal_reached_logged:
                self.get_logger().info('Goal reached — holding position.')
                self._goal_reached_logged = True
            self.cmd_pub.publish(twist)   # all-zero Twist
            return
        self._goal_reached_logged = False

        # ---- Find nearest human within influence range --------------------
        nearest_dist  = self.human_influence_range  # default: no human nearby
        nearest_angle = 0.0                          # default: straight ahead
        nearest_dx, nearest_dy = 0.0, 0.0

        for person in self.people:
            dx   = person.position.x - self.robot_x
            dy   = person.position.y - self.robot_y
            dist = math.hypot(dx, dy)
            if dist < nearest_dist:
                nearest_dist  = dist
                bearing_world = math.atan2(dy, dx)
                nearest_angle = _wrap_angle(bearing_world - self.robot_yaw)
                nearest_dx, nearest_dy = dx, dy

        # ---- Clamp inputs to their universe bounds ------------------------
        fls_dist_human  = min(nearest_dist, 5.0)
        fls_angle_human = max(-math.pi, min(math.pi, nearest_angle))
        fls_dist_goal   = min(dist_to_goal, 10.0)

        # ---- Run FLS inference --------------------------------------------
        try:
            _FLS.input['dist_human']  = fls_dist_human
            _FLS.input['angle_human'] = fls_angle_human
            _FLS.input['dist_goal']   = fls_dist_goal
            _FLS.compute()
            v_linear       = float(_FLS.output['linear_speed'])
            v_social_turn  = float(_FLS.output['social_angular'])
        except Exception as exc:
            self.get_logger().warn(
                f'FLS inference failed ({exc}) — publishing stop.',
                throttle_duration_sec=2.0,
            )
            self.cmd_pub.publish(twist)
            return

        # ---- Blend: FLS avoidance turn + goal-heading P-correction --------
        goal_bearing   = math.atan2(to_goal_y, to_goal_x)
        heading_error  = _wrap_angle(goal_bearing - self.robot_yaw)
        v_angular_total = v_social_turn + self.k_heading * heading_error

        # ---- Safety floor (independent of FLS output) ---------------------
        # Hard stop: if any human is within stop_distance, zero all translation
        # and rotate away from them. This fires regardless of what the FLS says.
        if nearest_dist < self.stop_distance:
            v_linear = 0.0
            away_bearing   = math.atan2(nearest_dy, nearest_dx)
            away_heading   = _wrap_angle(away_bearing - self.robot_yaw + math.pi)
            v_angular_total = _clamp(self.k_heading * away_heading, self.max_angular_speed)
            self.get_logger().warn(
                f'Human at {nearest_dist:.2f} m — translation stopped.',
                throttle_duration_sec=1.0,
            )

        # ---- Final clamp and publish ---------------------------------------
        twist.linear.x  = _clamp(v_linear,        self.max_linear_speed)
        twist.angular.z = _clamp(v_angular_total,  self.max_angular_speed)
        self.cmd_pub.publish(twist)


def main():
    rclpy.init()
    node = FLSController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
