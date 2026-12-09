# TurtleBot3 Burger: Teleop -> SLAM -> Map -> Nav2

Simple pipeline for a **real** TurtleBot3 Burger (ROS 2 Jazzy, Ubuntu 24.04).

```
keyboard teleop -> drive robot -> slam_toolbox builds /map -> save map -> Nav2 uses map
```

## Hardware note
The Burger has a **2D** LiDAR only (LDS-01 or LDS-02). It has no 3D sensor,
so SLAM and Nav2 here are 2D. A 3D camera could be added later, but it is not needed.

## Setup (ROS 2 Jazzy on BOTH robot and PC, Ubuntu 24.04)
The robot's Raspberry Pi must run Ubuntu 24.04 + ROS 2 Jazzy (same distro as the PC, or DDS discovery breaks).
1. Robot: `git clone -b tb3-burger-slam-nav https://github.com/Jaikrrish5959/Gazebo_ros_trial.git ~/tb3 && cd ~/tb3 && make setup-robot` (then re-login).
2. PC: clone the same repo, `make setup-pc`.
3. Both must be on the same network. Scripts default to `ROS_DOMAIN_ID=30`.
4. OpenCR firmware must be the Jazzy-compatible TurtleBot3 firmware (see ROBOTIS e-manual).

Teleop keys: **W/A/S/D** drive, **SPACE** stop, nothing else.

## Run (each in its own terminal; `make help` lists targets)
Shortcuts: `make bringup` (robot), `make teleop`, `make slam`, `make save-map NAME=office`, `make nav NAME=office`.

| # | Where | Script | What |
|---|-------|--------|------|
| 1 | Robot | `scripts/1_robot_bringup.sh` | motors, odom, LiDAR |
| 2 | PC | `scripts/2_teleop.sh` | keyboard driving |
| 3 | PC | `scripts/3_slam.sh` | SLAM + RViz, watch the map grow |
| 4 | PC | `scripts/4_save_map.sh office` | saves `maps/office.yaml/.pgm` |
| 5 | PC | `scripts/5_nav.sh office` | Nav2 on the saved map |

Mapping tips: drive slowly, do loops so SLAM can close them, avoid long blank corridors and glass.
In Nav2 RViz: click **2D Pose Estimate** where the robot actually is, then **Nav2 Goal**.
Stop SLAM (step 3) before starting Nav2 (step 5).

## Tuned for the Burger
- `config/slam.yaml`: slam_toolbox defaults (frame `base_footprint`, topic `/scan`).
- `config/nav2.yaml`: nav2 defaults with `robot_radius` 0.11, max speed 0.22 m/s, inflation 0.35.

## Known risks (not testable without the robot)
- **TwistStamped:** Jazzy's TurtleBot3 driver may expect `TwistStamped` on `/cmd_vel`. If the robot ignores teleop, run `STAMPED=true scripts/2_teleop.sh`. Nav2 on Jazzy publishes plain `Twist`; if Nav2 goals do nothing, check `ros2 topic info /cmd_vel -v` for a type mismatch.
- `config/nav2.yaml` frames use `base_link`; TB3 provides it, but verify with `ros2 run tf2_tools view_frames`.
