## Build
```bash
cd ros2_ws
colcon build
```

## Run

Terminal 1 — mapper node:
```bash
source /opt/ros/humble/setup.bash
source ~/cf-mapping/ros2_ws/install/setup.bash
ros2 run cf_mapping mapper_node
```

Terminal 2 — RViz2:
```bash
source /opt/ros/humble/setup.bash
ros2 run rviz2 rviz2
```

## RViz2 Setup

In RViz2, set Fixed Frame to `map` then add these displays:

- Add → By topic → /cf/map → Map
- Add → By topic → /cf/pose → Pose

## Topics Published

| Topic | Type | Description |
|-------|------|-------------|
| /cf/map | nav_msgs/OccupancyGrid | Full occupancy grid, updated on each map delta |
| /cf/pose | geometry_msgs/PoseStamped | Drone position and heading |

## Notes

- Make sure no other script is bound to UDP port 5001 before running
- The node sends FER to the AI deck on startup to register as UDP target
- If no data arrives after 3 seconds it will resend FER automatically