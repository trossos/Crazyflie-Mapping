# cf-mapping

A Crazyflie-based occupancy grid mapping system using the AI deck (GAP8) and a ROS 2 node for map building and visualization.

---

## Repository Structure

```
cf-mapping/
├── aideck-gap8-examples/   # GAP8 firmware for the AI deck
├── stm32-sw/               # STM32 firmware for the Crazyflie
└── ros2_ws/                # ROS 2 workspace (mapper node + dependencies)
```

---

## 1. GAP8 Firmware (AI Deck)

All commands run from inside the `aideck-gap8-examples/` directory.

### Build

```bash
cd aideck-gap8-examples
sudo docker run --rm -v ${PWD}:/module --privileged bitcraze/aideck \
  tools/build/make-example examples/cf-mapping clean all
```

### Flash

> **Note:** Ensure the correct drone URI is being used
```bash
cfloader flash \
  examples/cf-mapping/BUILD/GAP8_V2/GCC_RISCV_FREERTOS/target.board.devices.flash.img \
  deck-bcAI:gap8-fw -w radio://0/80/2M/E7E7E7E7E7
```

---

## 2. To flash the ESP32 on the AI deck, refer to ESP32/UDP
Check instructions in this branch

## 3. STM32 Firmware (Crazyflie)

All commands run from inside the `stm32-sw/` directory.

### Build

```bash
cd stm32-sw
make -j$(nproc)
```

### Flash

> **Note:** Ensure the Crazyflie is in bootloader mode before flashing.

```bash
make cload
```

---

## 3. ROS 2 Mapper Node

### Build

```bash
cd ros2_ws
colcon build
```

### Run

**Terminal 1 — Mapper node:**

```bash
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
ros2 run cf_mapping mapper_node
```

**Terminal 2 — RViz2:**

```bash
source /opt/ros/humble/setup.bash
ros2 run rviz2 rviz2
```

### RViz2 Setup

1. Set **Fixed Frame** to `map`
2. Add the following displays:
   - **Add → By topic → `/cf/map` → Map**
   - **Add → By topic → `/cf/pose` → Pose**

---

## Topics Published

| Topic | Type | Description |
|-------|------|-------------|
| `/cf/map` | `nav_msgs/OccupancyGrid` | Full occupancy grid, updated on each map delta |
| `/cf/pose` | `geometry_msgs/PoseStamped` | Drone position and heading |

---
# Crazyflie Mission Startup Guide

Once the firmware has been flashed to the hardware and the ROS 2 workspace is launched, follow these steps to begin the mission:

## 1. Initialization
Power on the Crazyflie. The drone's power-on position is automatically recorded as the map origin `(0,0)`.

## 2. Manual Takeoff
Using `cfclient`, arm the motors and initiate a manual takeoff to a stable hovering altitude.

## 3. Autonomous Toggle
Enable the navigation logic by setting the Crazyflie firmware parameter `mapper.autonomous` to `1`.

## 4. Mapping & Exploration
The system will begin processing ToF data on the GAP8, updating the occupancy grid, and automatically navigating to calculated waypoints.

## 5. Completion
The drone will continue to explore until no valid `frontier` cells remain, at which point it will hold its final position.
## Notes

- Make sure no other process is bound to **UDP port 5001** before running the mapper node.
- On startup, the node sends a **FER** packet to the AI deck to register itself as the UDP target.
- If no data arrives within **3 seconds**, the node will automatically resend FER.
