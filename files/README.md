# Project 3: Autonomous Mobile Robot (AMR) Navigation
### DecodeLabs Robotics & Automation Internship — Batch 2026
**Author:** Fakhir Khan (2023-MC-29) | UET Lahore, Mechatronics & Control Engineering

---

## What This Project Does

This project programs a simulated wheeled robot (in Gazebo via ROS2) to:
1. **Know where it is** — fuse noisy sensors into a reliable position estimate
2. **Find the shortest route** — plan a path through a maze using A*
3. **Survive unexpected obstacles** — stop gracefully when something blocks its way

---

## Project Structure

```
amr_project/
├── config/
│   └── ekf_localization.yaml      ← Deliverable 1: EKF config
└── amr_nav/
    ├── amr_nav/
    │   ├── astar_pathfinder.py    ← Deliverable 2: A* algorithm
    │   └── obstacle_avoidance.py  ← Deliverable 3: Dynamic avoidance
    ├── launch/
    │   └── amr_navigation.launch.py  ← Starts everything together
    ├── package.xml
    └── setup.py
```

---

## The Three Deliverables Explained

### Deliverable 1 — EKF State Estimation (`ekf_localization.yaml`)

**Problem:** Wheel odometry alone drifts over time (small errors compound into large position errors). IMU alone is noisy.

**Solution:** The Extended Kalman Filter (EKF) fuses both sensors:
- Input 1: `/odom` — wheel encoder ticks (drifting but continuous)
- Input 2: `/imu/data` — angular acceleration (noisy but fast)
- Output: `/odometry/filtered` — smooth, reliable robot pose

**How the EKF works:** It predicts where the robot should be based on a motion model, then corrects that prediction using actual sensor measurements. The result is far more accurate than either sensor alone.

**Key config choices:**
- `two_d_mode: true` — ground robot, ignore Z/roll/pitch
- `frequency: 30.0` — runs at 30 Hz for smooth output
- `odom0_differential: false` — use absolute pose from odometry

---

### Deliverable 2 — A* Pathfinder (`astar_pathfinder.py`)

**Problem:** Given a 2D map of the environment, find the shortest safe path from the robot's current position to a goal.

**Solution:** A* search algorithm on the occupancy grid.

**The occupancy grid:**
- `0` = free space (safe to traverse)
- `100` = obstacle/wall (impassable)
- `-1` = unknown territory (treated as obstacle)

**Why A* and not Dijkstra or Greedy?**
| Algorithm | Problem |
|-----------|---------|
| Dijkstra | Explores in all directions equally — wastes time |
| Greedy Best-First | Fast but can get trapped by concave obstacles |
| **A*** | Perfect hybrid — guides search toward goal AND guarantees shortest path |

**The A* equation:** `f(n) = g(n) + h(n)`
- `g(n)` = exact cost from start to current cell
- `h(n)` = estimated cost from current cell to goal (heuristic)
- `f(n)` = total priority — always expand the cell with lowest f

**Why Manhattan heuristic?** The robot moves in 4 cardinal directions on a discrete grid. Manhattan distance (`|Δrow| + |Δcol|`) perfectly matches this reality. Euclidean distance would underestimate and break the algorithm's optimality guarantee.

**Output:** Publishes a `nav_msgs/Path` of world-coordinate waypoints to `/global_path`.

---

### Deliverable 3 — Dynamic Obstacle Avoidance (`obstacle_avoidance.py`)

**Problem:** The global A* path was planned on a static map. What if a person/box suddenly appears in the corridor?

**Solution:** A local costmap monitoring node with reflex-level safety overrides.

**Two layers of spatial awareness (from project slides):**
- **Global costmap** — the full static map, used by A* for long-term planning
- **Local costmap** — a rolling window centred on the robot, updated live by LiDAR for immediate reactions

**The deceleration logic:**
```python
error = distance_to_obstacle - safe_distance
twist.linear.x = max_speed * tanh(error)
```

The `tanh` function provides smooth, physically safe behaviour:
- Far from obstacle → `tanh(large)` ≈ 1.0 → full speed
- Approaching obstacle → `tanh` decreases → robot slows
- At/past safe margin → `tanh(≤0)` ≤ 0 → robot halts

This is much smoother than a simple on/off stop command.

**Topics:**
- Subscribes: `/local_costmap/costmap`, `/global_path`
- Publishes: `/cmd_vel` (geometry_msgs/Twist)

---

## How to Build and Run

### Prerequisites
- ROS2 Humble (or Jazzy)
- `robot_localization` package: `sudo apt install ros-humble-robot-localization`
- Gazebo with a TurtleBot3 or similar differential-drive robot

### Build
```bash
cd ~/ros2_ws/src
cp -r /path/to/amr_project/amr_nav .
cd ~/ros2_ws
colcon build --packages-select amr_nav
source install/setup.bash
```

### Run (all three nodes together)
```bash
ros2 launch amr_nav amr_navigation.launch.py
```

### Send a navigation goal (in a separate terminal)
```bash
ros2 topic pub /goal_pose geometry_msgs/PoseStamped \
  "{ header: {frame_id: 'map'}, pose: {position: {x: 3.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}}}"
```

### Monitor the path
```bash
ros2 topic echo /global_path    # See waypoints from A*
ros2 topic echo /cmd_vel        # See velocity commands
ros2 topic echo /odometry/filtered  # See smooth EKF pose
```

---

## The Full Perception-Planning-Control Loop

```
LiDAR + Wheel Encoders + IMU
         ↓
[Deliverable 1: EKF Node]
    → /odometry/filtered  (smooth pose)
    → Gmapping SLAM → /map (occupancy grid)
         ↓
[Deliverable 2: A* Pathfinder]
    → /global_path (optimal waypoints)
         ↓
[Deliverable 3: Obstacle Avoidance]
    → /cmd_vel (safe velocity commands)
         ↓
       Robot moves
         ↑ (feedback loop — new sensor data every tick)
```

> "Autonomy is not a single script; it is the continuous, rapid iteration of this specific pipeline." — DecodeLabs Project 3
