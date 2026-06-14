#!/usr/bin/env python3
"""
============================================================
Deliverable 3: Dynamic Obstacle Avoidance Node
DecodeLabs Robotics & Automation Internship — Project 3
============================================================

This ROS2 node:
  - Subscribes to /local_costmap/costmap  (nav_msgs/OccupancyGrid)
    A rolling window centered on the robot — captures dynamic,
    unmapped anomalies fed instantly by LiDAR.
  - Subscribes to /global_path            (nav_msgs/Path)
    The planned route from the A* node (Deliverable 2).
  - Publishes velocity commands to /cmd_vel (geometry_msgs/Twist)

Logic (from project slides, page 21 — Reflex-Level Safety):
  error = distance_to_obstacle - safe_distance
  if error < threshold:
      twist.linear.x = max_speed * tanh(error)

The tanh function provides smooth, graceful deceleration:
  - When far from obstacles  → tanh(large) ≈ 1.0 → full speed
  - As robot closes in       → tanh(small) → speed decreases
  - When error ≤ 0 (too close/touching) → tanh(≤0) ≤ 0 → full stop
"""

import rclpy
from rclpy.node import Node
import math

from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import Twist


# ── Tuning Parameters ───────────────────────────────────────
MAX_SPEED       = 0.3    # m/s  — maximum forward velocity
SAFE_DISTANCE   = 0.5    # metres — desired clearance from any obstacle
STOP_THRESHOLD  = 0.0    # when error < this, robot halts (error = dist - safe)
ANGULAR_SPEED   = 0.4    # rad/s — turning speed during re-route
OBSTACLE_THRESH = 50     # local costmap cell value above this = blocked
CONTROL_RATE_HZ = 10     # Hz — how often we publish cmd_vel


class ObstacleAvoidanceNode(Node):
    """
    ROS2 node that monitors the local costmap for dynamic obstacles
    and publishes safe velocity commands using smooth tanh deceleration.
    """

    def __init__(self):
        super().__init__('obstacle_avoidance_node')

        # ── State ──────────────────────────────────────────────
        self.local_costmap   = None    # Rolling local occupancy grid
        self.global_path     = None    # Waypoints from A* planner
        self.current_wp_idx  = 0       # Index into global_path.poses
        self.is_navigating   = False

        # ── Subscribers ────────────────────────────────────────
        self.costmap_sub = self.create_subscription(
            OccupancyGrid,
            '/local_costmap/costmap',
            self.costmap_callback,
            10
        )

        self.path_sub = self.create_subscription(
            Path,
            '/global_path',
            self.path_callback,
            10
        )

        # ── Publisher ──────────────────────────────────────────
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # ── Control Loop Timer ─────────────────────────────────
        self.timer = self.create_timer(
            1.0 / CONTROL_RATE_HZ,
            self.control_loop
        )

        self.get_logger().info(
            'Obstacle Avoidance node started. '
            f'Safe distance: {SAFE_DISTANCE} m, Max speed: {MAX_SPEED} m/s'
        )

    # ── Callbacks ──────────────────────────────────────────────

    def costmap_callback(self, msg: OccupancyGrid):
        """Store the latest local costmap from Nav2."""
        self.local_costmap = msg

    def path_callback(self, msg: Path):
        """Receive a new global path from the A* planner and begin navigation."""
        if len(msg.poses) == 0:
            self.get_logger().warn('Received empty path. Stopping.')
            self.is_navigating = False
            return

        self.global_path    = msg
        self.current_wp_idx = 0
        self.is_navigating  = True
        self.get_logger().info(
            f'New path received: {len(msg.poses)} waypoints. Starting navigation.'
        )

    # ── Distance to Nearest Obstacle ───────────────────────────

    def get_min_obstacle_distance(self) -> float:
        """
        Scan the local costmap to find the nearest occupied cell.

        The local costmap is a rolling window centred on the robot.
        Its origin in world coordinates is stored in msg.info.origin.
        The robot is always at the centre of this window.

        Returns distance in metres to the nearest obstacle cell,
        or a large value (999.0) when the costmap is clear.
        """
        if self.local_costmap is None:
            return 999.0

        info       = self.local_costmap.info
        data       = self.local_costmap.data
        width      = info.width
        height     = info.height
        resolution = info.resolution

        # Robot sits at the centre of the local costmap
        robot_row = height // 2
        robot_col = width  // 2

        min_dist = 999.0

        for row in range(height):
            for col in range(width):
                idx = row * width + col
                cell_val = data[idx]

                if cell_val >= OBSTACLE_THRESH or cell_val == -1:
                    # Euclidean distance from robot centre to this cell
                    dr   = row - robot_row
                    dc   = col - robot_col
                    dist = math.sqrt(dr**2 + dc**2) * resolution

                    if dist < min_dist:
                        min_dist = dist

        return min_dist

    # ── Smooth Deceleration (tanh) ─────────────────────────────

    def compute_safe_speed(self, distance_to_obstacle: float) -> float:
        """
        Compute forward speed using the tanh deceleration function.

        From project slides (page 21):
          error = distance_to_obstacle - safe_distance
          twist.linear.x = max_speed * tanh(error)

        Behaviour:
          • Far away  (error >> 0) → tanh ≈ 1.0 → full speed
          • Approaching (error → 0) → tanh → 0   → slowing down
          • Too close  (error < 0) → tanh < 0   → motor stop / reverse
                                                   (we clamp to 0 here)
        """
        error = distance_to_obstacle - SAFE_DISTANCE

        if error <= STOP_THRESHOLD:
            # Obstacle within or past safe margin — full stop
            return 0.0

        speed = MAX_SPEED * math.tanh(error)
        # Clamp to valid range [0, MAX_SPEED]
        return max(0.0, min(speed, MAX_SPEED))

    # ── Main Control Loop ──────────────────────────────────────

    def control_loop(self):
        """
        Called at CONTROL_RATE_HZ. Implements the Perception-Planning-
        Control loop synthesis shown in project slides (page 22):

          Perception  → get distance from local costmap
          Planning    → compute safe speed via tanh
          Control     → publish Twist to /cmd_vel
        """
        twist = Twist()   # Default: zero velocity (safe state)

        if not self.is_navigating or self.global_path is None:
            self.cmd_vel_pub.publish(twist)
            return

        # ── Check if goal is reached ───────────────────────────
        if self.current_wp_idx >= len(self.global_path.poses):
            self.get_logger().info('Goal reached! Stopping robot.')
            self.is_navigating = False
            self.cmd_vel_pub.publish(twist)
            return

        # ── Perception: how close is the nearest obstacle? ─────
        dist_to_obs = self.get_min_obstacle_distance()

        # ── Planning: compute safe forward speed ───────────────
        safe_speed = self.compute_safe_speed(dist_to_obs)

        if safe_speed <= 0.0:
            # DYNAMIC OBSTACLE DETECTED — full stop and log
            self.get_logger().warn(
                f'OBSTACLE DETECTED at {dist_to_obs:.2f} m '
                f'(safe margin: {SAFE_DISTANCE} m). Robot stopped.'
            )
            # Publish zero twist to halt the robot immediately
            self.cmd_vel_pub.publish(twist)
            return

        # ── Control: move toward current waypoint ──────────────
        # Simple proportional steering toward the next waypoint.
        # In a full Nav2 stack this is replaced by DWB local planner,
        # but this demonstrates the core reflex-level logic.
        twist.linear.x = safe_speed

        # Heading correction — turn toward the next waypoint
        wp = self.global_path.poses[self.current_wp_idx]
        wp_x = wp.pose.position.x
        wp_y = wp.pose.position.y

        # Angle to waypoint from robot's current forward direction
        # (simplified — assumes robot frame aligned with odom)
        angle_to_wp = math.atan2(wp_y, wp_x)

        # Proportional angular control
        twist.angular.z = max(
            -ANGULAR_SPEED,
            min(ANGULAR_SPEED, angle_to_wp * 1.5)
        )

        # Advance waypoint index when close enough
        dist_to_wp = math.sqrt(wp_x**2 + wp_y**2)
        if dist_to_wp < 0.2:   # within 20 cm of waypoint
            self.current_wp_idx += 1
            self.get_logger().info(
                f'Waypoint {self.current_wp_idx} reached. '
                f'Next: {self.current_wp_idx + 1}/{len(self.global_path.poses)}'
            )

        # Publish the command
        self.cmd_vel_pub.publish(twist)

        self.get_logger().debug(
            f'CMD_VEL → linear.x={twist.linear.x:.3f} m/s, '
            f'angular.z={twist.angular.z:.3f} rad/s | '
            f'Obstacle dist={dist_to_obs:.2f} m'
        )


# ── Entry Point ────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
