#!/usr/bin/env python3
"""
============================================================
Deliverable 2: A* Pathfinding on a 2D Occupancy Grid
DecodeLabs Robotics & Automation Internship — Project 3
============================================================

This ROS2 node:
  - Subscribes to /map  (nav_msgs/OccupancyGrid from Gmapping)
  - Subscribes to /odometry/filtered  (robot's current pose from EKF)
  - Receives a goal pose from /goal_pose  (geometry_msgs/PoseStamped)
  - Runs A* with Manhattan heuristic on the occupancy grid
  - Publishes the computed path to /global_path  (nav_msgs/Path)

Occupancy Grid Convention (as shown in project slides):
   0   = Free space (safe to traverse)
   100 = Occupied / obstacle (impassable)
  -1   = Unknown territory (treated as obstacle)
"""

import rclpy
from rclpy.node import Node
import heapq
import math

from nav_msgs.msg import OccupancyGrid, Path, Odometry
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped


# ── Occupancy Grid Cell Values ──────────────────────────────
FREE       = 0      # Safe to traverse
OBSTACLE   = 100    # Wall / barrier — impassable
UNKNOWN    = -1     # Unexplored — treated as obstacle

# Safety margin: cells with cost above this threshold are blocked.
# This implements the "Inflation Layer" concept from the project slides:
# cells adjacent to walls are made expensive, forcing paths to the safe
# center of corridors.
OBSTACLE_THRESHOLD = 50   # Any cell with value >= this is blocked


class AStarPathfinder(Node):
    """
    ROS2 node that runs A* global path planning on a 2D occupancy grid.
    """

    def __init__(self):
        super().__init__('astar_pathfinder')

        # ── State ──────────────────────────────────────────────
        self.occupancy_grid = None    # nav_msgs/OccupancyGrid
        self.robot_pose     = None    # Current (x, y) in world coords
        self.goal_pose      = None    # Target (x, y) in world coords

        # ── Subscribers ────────────────────────────────────────
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odometry/filtered',   # Smooth EKF output from Deliverable 1
            self.odom_callback,
            10
        )

        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            10
        )

        # ── Publisher ──────────────────────────────────────────
        self.path_pub = self.create_publisher(Path, '/global_path', 10)

        self.get_logger().info('A* Pathfinder node started. Waiting for map...')


    # ── Callbacks ──────────────────────────────────────────────

    def map_callback(self, msg: OccupancyGrid):
        """Store the latest occupancy grid from SLAM (Gmapping)."""
        self.occupancy_grid = msg
        self.get_logger().info(
            f'Map received: {msg.info.width}x{msg.info.height} cells, '
            f'resolution={msg.info.resolution:.3f} m/cell'
        )

    def odom_callback(self, msg: Odometry):
        """Store the robot's current world-frame position from EKF."""
        self.robot_pose = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y
        )

    def goal_callback(self, msg: PoseStamped):
        """Receive a new navigation goal and trigger A* planning."""
        self.goal_pose = (msg.pose.position.x, msg.pose.position.y)
        self.get_logger().info(
            f'New goal received: ({self.goal_pose[0]:.2f}, {self.goal_pose[1]:.2f})'
        )
        self._plan_path()


    # ── Coordinate Conversion ──────────────────────────────────

    def world_to_grid(self, wx: float, wy: float):
        """
        Convert continuous world coordinates (metres) to discrete grid
        indices [row, col].

        As shown in slide: "Continuous world coordinates (X, Y) must be
        translated into discrete matrix indices [row, col] for
        algorithmic planning."
        """
        info = self.occupancy_grid.info
        col = int((wx - info.origin.position.x) / info.resolution)
        row = int((wy - info.origin.position.y) / info.resolution)
        return row, col

    def grid_to_world(self, row: int, col: int):
        """Convert grid indices back to world-frame coordinates."""
        info = self.occupancy_grid.info
        wx = col * info.resolution + info.origin.position.x + info.resolution / 2.0
        wy = row * info.resolution + info.origin.position.y + info.resolution / 2.0
        return wx, wy

    def get_cell_value(self, row: int, col: int) -> int:
        """Retrieve the occupancy value at grid position [row, col]."""
        info = self.occupancy_grid.info
        if row < 0 or row >= info.height or col < 0 or col >= info.width:
            return OBSTACLE   # Out of bounds → treat as wall
        idx = row * info.width + col
        return self.occupancy_grid.data[idx]

    def is_free(self, row: int, col: int) -> bool:
        """
        Return True if a cell is safe to traverse.
        Cells with value >= OBSTACLE_THRESHOLD are blocked (this
        naturally handles both raw obstacles and the inflation layer).
        """
        val = self.get_cell_value(row, col)
        return val != UNKNOWN and val < OBSTACLE_THRESHOLD


    # ── A* Core ────────────────────────────────────────────────

    def manhattan_heuristic(self, row_a: int, col_a: int,
                             row_b: int, col_b: int) -> int:
        """
        Manhattan distance heuristic h(n).

        From the project slides: "Manhattan Distance — The sum of
        absolute differences between X and Y coordinates. Perfectly
        matches the robot's discrete grid-based reality."

        We use Manhattan (not Euclidean) because the robot moves in
        4 cardinal directions on a discrete grid. Euclidean would
        underestimate the true travel distance and break admissibility.
        """
        return abs(row_a - row_b) + abs(col_a - col_b)

    def astar(self, start_row: int, start_col: int,
              goal_row:  int, goal_col:  int):
        """
        A* search on the 2D occupancy grid.

        Data structures:
          open_list   — min-heap (priority queue) keyed by f(n)
          came_from   — dict storing the best parent of each cell
          g_cost      — dict storing accumulated g(n) for each cell
          closed_set  — set of already-expanded cells

        Algorithm loop (from project slides, page 17):
          1. Initialize — push start node into Open List.
          2. Evaluate   — pop node 'n' with minimum f(n); add to Closed List.
          3. Check Goal — if n == goal, reconstruct path.
          4. Expand     — for each valid unvisited neighbor, compute
                          g(neighbor) = g(n) + movement_cost,
                          f(neighbor) = g(neighbor) + h(neighbor),
                          push to Open List.
        """

        # ── Step 1: Initialize ────────────────────────────────
        # Priority queue entries: (f_cost, g_cost, row, col)
        open_list = []
        heapq.heappush(open_list, (0, 0, start_row, start_col))

        came_from = {}                         # cell -> parent cell
        g_cost    = {(start_row, start_col): 0}
        closed_set = set()

        # 4-directional movement (up, down, left, right)
        # Diagonal movement is NOT used — consistent with Manhattan heuristic
        neighbors = [(-1, 0), (1, 0), (0, -1), (0, 1)]

        self.get_logger().info(
            f'A* search started. Start: ({start_row},{start_col}), '
            f'Goal: ({goal_row},{goal_col})'
        )

        while open_list:

            # ── Step 2: Evaluate ──────────────────────────────
            f_n, g_n, row, col = heapq.heappop(open_list)
            current = (row, col)

            if current in closed_set:
                continue
            closed_set.add(current)

            # ── Step 3: Check Goal ────────────────────────────
            if row == goal_row and col == goal_col:
                self.get_logger().info(
                    f'Path found! Cells explored: {len(closed_set)}'
                )
                return self._reconstruct_path(came_from, current)

            # ── Step 4: Expand Neighbors ──────────────────────
            for dr, dc in neighbors:
                nr, nc = row + dr, col + dc
                neighbor = (nr, nc)

                if neighbor in closed_set:
                    continue

                if not self.is_free(nr, nc):
                    continue   # Wall or unknown — skip

                movement_cost = 1   # Uniform cost per grid step
                tentative_g = g_n + movement_cost

                if tentative_g < g_cost.get(neighbor, math.inf):
                    came_from[neighbor] = current
                    g_cost[neighbor]    = tentative_g
                    h = self.manhattan_heuristic(nr, nc, goal_row, goal_col)
                    f = tentative_g + h
                    heapq.heappush(open_list, (f, tentative_g, nr, nc))

        self.get_logger().warn('A* failed: no path found to the goal.')
        return None   # No path exists

    def _reconstruct_path(self, came_from: dict, current: tuple):
        """Walk the came_from chain backwards to recover the optimal path."""
        path = []
        while current in came_from:
            path.append(current)
            current = came_from[current]
        path.append(current)   # Include start node
        path.reverse()
        return path


    # ── Path Planning Trigger ──────────────────────────────────

    def _plan_path(self):
        """
        Convert poses → grid indices → run A* → convert back → publish.
        """
        if self.occupancy_grid is None:
            self.get_logger().warn('No map available yet. Cannot plan.')
            return
        if self.robot_pose is None:
            self.get_logger().warn('No robot pose available yet. Cannot plan.')
            return

        # Convert world coordinates to grid indices
        start_r, start_c = self.world_to_grid(*self.robot_pose)
        goal_r,  goal_c  = self.world_to_grid(*self.goal_pose)

        # Validate start/goal are within the free space
        if not self.is_free(start_r, start_c):
            self.get_logger().error(
                f'Start cell ({start_r},{start_c}) is inside an obstacle!'
            )
            return
        if not self.is_free(goal_r, goal_c):
            self.get_logger().error(
                f'Goal cell ({goal_r},{goal_c}) is inside an obstacle!'
            )
            return

        # Run A*
        grid_path = self.astar(start_r, start_c, goal_r, goal_c)

        if grid_path is None:
            return

        # Build and publish a nav_msgs/Path message
        path_msg = Path()
        path_msg.header.stamp    = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'

        for (r, c) in grid_path:
            wx, wy = self.grid_to_world(r, c)
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = wx
            pose.pose.position.y = wy
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0   # Facing forward
            path_msg.poses.append(pose)

        self.path_pub.publish(path_msg)
        self.get_logger().info(
            f'Path published: {len(path_msg.poses)} waypoints.'
        )


# ── Entry Point ────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = AStarPathfinder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
