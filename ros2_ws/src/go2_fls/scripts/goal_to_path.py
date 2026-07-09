#!/usr/bin/env python3
"""Bridge between RViz '2D Nav Goal' clicks and Nav2's A* planner.

Flow:
  RViz publishes /goal_pose (PoseStamped) when you click the Nav2 goal tool.
  This node calls the ComputePathToPose action on planner_server.
  planner_server computes the A* path and publishes it on /plan.
  RViz Path display on /plan shows the line.

No controller or FLS is involved — this is path generation only.
"""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose


class GoalToPath(Node):
    def __init__(self):
        super().__init__('goal_to_path')
        self._client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.create_subscription(PoseStamped, 'goal_pose', self._goal_cb, 10)
        self._pending = False
        self.get_logger().info(
            'goal_to_path ready — click "2D Nav Goal" in RViz to generate a path'
        )

    def _goal_cb(self, msg: PoseStamped):
        if self._pending:
            self.get_logger().warn('Previous path request still in flight — ignoring.')
            return
        if not self._client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('planner_server not available')
            return

        req = ComputePathToPose.Goal()
        req.goal      = msg
        req.use_start = False   # let planner_server look up current pose from TF
        req.planner_id = 'GridBased'

        gx = msg.pose.position.x
        gy = msg.pose.position.y
        self.get_logger().info(f'Requesting A* path to ({gx:.2f}, {gy:.2f})')
        self._pending = True
        future = self._client.send_goal_async(req)
        future.add_done_callback(self._on_goal_accepted)

    def _on_goal_accepted(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('planner_server rejected the goal')
            self._pending = False
            return
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        self._pending = False
        result = future.result().result
        n = len(result.path.poses)
        if n == 0:
            self.get_logger().warn('A* returned an empty path — goal may be in obstacle')
        else:
            self.get_logger().info(f'Path computed: {n} waypoints  (check /plan in RViz)')


def main():
    rclpy.init()
    node = GoalToPath()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
