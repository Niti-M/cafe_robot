# Cafe Robot — ROS2 Butler Robot

A ROS2 Humble autonomous butler robot for the French Door Café, built on Gazebo Sim (Ignition Fortress) and Nav2.

---

## Overview

The robot autonomously handles food delivery across 3 tables. It navigates from a home position to the kitchen, delivers to ordered tables, and returns home — handling timeouts, cancellations, and multi-table orders.

---

## Package Structure

```
cafe_robot/
├── behavior_trees/
│   └── navigate_to_pose.xml     # Custom Nav2 BT for path following
├── config/
│   ├── butler_params.yaml       # Waypoints + timeout config
│   ├── nav2_params.yaml         # AMCL, costmap, controller params
│   └── slam_params.yaml         # SLAM Toolbox params
├── launch/
│   ├── cafe_bringup.launch.py   # ← MAIN: launches everything
│   ├── cafe_robot_full.launch.py# Gazebo + Nav2 + RViz
│   ├── butler.launch.py         # Butler node only
│   ├── slam.launch.py           # SLAM mapping
│   └── nav2.launch.py           # Nav2 only
├── maps/
│   ├── cafe_map.pgm             # Saved occupancy grid map
│   └── cafe_map.yaml            # Map metadata + origin
├── meshes/
│   └── cafe_robot.stl           # Robot 3D mesh
├── scripts/
│   ├── butler_node.py           # Main butler logic (all 7 scenarios)
│   ├── odom_tf_broadcaster.py   # odom → base_footprint TF
│   └── set_initial_pose.py      # Auto-localises AMCL at startup
├── urdf/
│   └── robot.urdf               # Robot description + GZ plugins
└── worlds/
    └── cafeWorld.sdf            # Café Gazebo world
```

---

## Dependencies

```bash
sudo apt install \
  ros-humble-ros-gz \
  ros-humble-ros-gz-bridge \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-robot-state-publisher \
  ros-humble-teleop-twist-keyboard
```

---

## Build

```bash
cd ~/ros2_ws
colcon build --packages-select cafe_robot
source install/setup.bash
```

---

## Run

```bash
# Launch everything (Gazebo + Nav2 + RViz + Butler)
ros2 launch cafe_robot cafe_bringup.launch.py

# Without RViz
ros2 launch cafe_robot cafe_bringup.launch.py rviz:=false
```

---

## Running Scenarios

### Scenario 1 — Single table, no confirmation needed
```bash
ros2 topic pub /scenario std_msgs/msg/Int32 "data: 1" --once
ros2 topic pub /order std_msgs/msg/String "data: '1'" --once
```

### Scenario 2 — Timeout at kitchen or table → home
```bash
ros2 topic pub /scenario std_msgs/msg/Int32 "data: 2" --once
ros2 topic pub /order std_msgs/msg/String "data: '1'" --once
# Robot waits 15s — no confirmation → returns home
```

### Scenario 3 — Kitchen confirmed, table timeout → kitchen → home
```bash
ros2 topic pub /scenario std_msgs/msg/Int32 "data: 3" --once
ros2 topic pub /order std_msgs/msg/String "data: '1'" --once
ros2 topic pub /butler/confirm std_msgs/msg/String "data: 'kitchen'" --once
# Do NOT confirm table → robot returns kitchen → home
```

### Scenario 4 — Cancel mid-travel
```bash
ros2 topic pub /scenario std_msgs/msg/Int32 "data: 4" --once
ros2 topic pub /order std_msgs/msg/String "data: '1'" --once
ros2 topic pub /butler/cancel std_msgs/msg/String "data: '1'" --once
```

### Scenario 5 — Multiple tables, fully automatic
```bash
ros2 topic pub /scenario std_msgs/msg/Int32 "data: 5" --once
ros2 topic pub /order std_msgs/msg/String "data: '1,2,3'" --once
```

### Scenario 6 — Multiple tables, some timeout → kitchen → home
```bash
ros2 topic pub /scenario std_msgs/msg/Int32 "data: 6" --once
ros2 topic pub /order std_msgs/msg/String "data: '1,2,3'" --once
ros2 topic pub /butler/confirm std_msgs/msg/String "data: 'kitchen'" --once
ros2 topic pub /butler/confirm std_msgs/msg/String "data: 'table2'" --once
# table1, table3 timeout → kitchen → home
```

### Scenario 7 — Cancel specific table, deliver rest → kitchen → home
```bash
ros2 topic pub /scenario std_msgs/msg/Int32 "data: 7" --once
ros2 topic pub /order std_msgs/msg/String "data: '1,2,3'" --once
ros2 topic pub /butler/confirm std_msgs/msg/String "data: 'kitchen'" --once
ros2 topic pub /butler/cancel std_msgs/msg/String "data: '2'" --once
ros2 topic pub /butler/confirm std_msgs/msg/String "data: 'table1'" --once
ros2 topic pub /butler/confirm std_msgs/msg/String "data: 'table3'" --once
```

---

## Topics

| Topic | Type | Direction | Purpose |
|-------|------|-----------|---------|
| `/scenario` | `Int32` | → robot | Select scenario (1–7) |
| `/order` | `String` | → robot | Table number(s): `"1"` or `"1,2,3"` |
| `/butler/confirm` | `String` | → robot | Confirm at location: `"kitchen"` or `"table1"` |
| `/butler/cancel` | `String` | → robot | Cancel table: `"1"`, `"2"`, `"3"` or `"all"` |
| `/butler/status` | `String` | robot → | Current robot state |

---

## Architecture

```
/scenario ──────────────────────────────────┐
/order ──────────────────────────────────┐  │
/butler/confirm ──────────────────────┐  │  │
/butler/cancel ───────────────────┐   │  │  │
                                  ▼   ▼  ▼  ▼
                              butler_node.py
                                    │
                          NavigateToPose Action
                                    │
                              Nav2 (AMCL +
                          Planner + Controller)
                                    │
                          Gazebo Sim (GZ Sim 7)
                            cafe_robot URDF
                             cafeWorld.sdf
```

---

## Notes

- Map was built using SLAM Toolbox (`slam.launch.py`) with manual teleoperation
- Waypoints are in map frame coordinates — update `butler_params.yaml` if map is regenerated
- AMCL auto-localises at startup via `set_initial_pose.py`
- `odom_tf_broadcaster.py` handles `odom→base_footprint` TF to avoid stale timestamp issues with GZ Sim bridge

---

*Built with ROS2 Humble + Gazebo Sim (Ignition Fortress 6) + Nav2*
