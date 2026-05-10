# TASX – ROS 2 SLAM bridge

This folder replaces `balancer/slam_map.py` + `balancer/navigate.py` with
the **ROS 2 Humble + slam_toolbox** stack, while leaving
`balancer/hardware_main_no_imu.py` completely untouched.

```
                    UDP 5100 (vel/turn JSON)               UDP 5101 (vel/turn JSON)
                   ─────────────────────────►              ◄─────────────────────────
hardware_main_no_imu.py                              odom_bridge_node.py
  • drives wheels + servos                           cmd_vel_bridge_node.py
  • broadcasts commanded vel/turn                       │            │
  • listens for nav override                            ▼            ▲
                                                     /odom + TF    /cmd_vel
                                                        │            │
                                                        ▼            │
                                                 ┌──────────────┐    │
   YDLIDAR X2 ──serial──► ydlidar_node.py ──/scan▶│ slam_toolbox │    │
                                                 │  (online_async) │ │
                                                 └──────┬───────┘    │
                                                        │            │
                                                  /map + TF map→odom │
                                                        │            │
                                                        ▼            │
                                                       RViz2 ────────┘
                                                  (2D Goal Pose tool)
```

---

## 1. One-time setup (Pi 4/5, 64-bit Ubuntu/Pi OS)

Install [pixi](https://pixi.sh) if you haven't already:

```bash
curl -fsSL https://pixi.sh/install.sh | bash
exec $SHELL    # reload PATH
```

Then from the project root (`TASX_APRIL_28/`):

```bash
pixi install -e ros
```

This pulls ROS 2 Humble + slam_toolbox + RViz from the RoboStack channel
into an isolated env (≈ 2-4 GB).  Your existing `default` and `robot`
pixi environments are not touched.

> **Note:** RoboStack only ships ROS 2 Humble for `linux-aarch64` (Pi 4/5)
> and `linux-64`.  On Windows, install the `ros` env on a Linux box on the
> same LAN and run RViz remotely; the bridge nodes have to live on the Pi
> because they talk to localhost UDP ports on hardware_main_no_imu.py.

## 2. Daily workflow

Two terminals on the Pi:

```bash
# Terminal 1 — robot driver (your existing code, unchanged):
pixi run -e robot drive

# Terminal 2 — ROS SLAM stack (lidar + odom bridge + slam_toolbox + RViz):
pixi run -e ros slam
```

That's it.  Drive the robot around with WASD in Terminal 1; watch the map
build live in the RViz window that pops up from Terminal 2.

### Headless Pi (no monitor)

Skip RViz on the Pi and run it from a laptop:

```bash
# On the Pi:
pixi run -e ros slam rviz:=false

# On a Linux laptop (also has `pixi install -e ros`):
export ROS_DOMAIN_ID=0          # match the Pi
pixi run -e ros rviz
```

DDS auto-discovers nodes across the LAN as long as `ROS_DOMAIN_ID`
matches and there's no firewall in the way.

### Custom LiDAR port

```bash
pixi run -e ros slam lidar_port:=/dev/ttyUSB1
# or set the env var:
TASX_LIDAR_PORT=/dev/ttyUSB1 pixi run -e ros lidar
```

## 3. Saving the finished map

Once the map looks complete in RViz:

```bash
pixi run -e ros save_map ros_slam/maps/livingroom
```

This writes `livingroom.pgm` (occupancy grid) + `livingroom.yaml` (metadata)
into `ros_slam/maps/`.  You can later reload it with `nav2_map_server` for
localization-only mode (set `slam_toolbox/mode: localization` in the params).

## 4. Driving the robot from RViz

The launch file already starts `cmd_vel_bridge_node.py`, which forwards
`/cmd_vel` → UDP 5101.  Click **2D Goal Pose** in RViz and place a pose —
once you have Nav2 set up.  For now, you can test the pipeline end-to-end
with `teleop_twist_keyboard`:

```bash
# In a third terminal:
pixi run -e ros bash -c "ros2 run teleop_twist_keyboard teleop_twist_keyboard"
```

…and watch hardware_main_no_imu.py log `[NAV] VEL: …` instead of `[KBD]`.
To go fully autonomous you'll want to add Nav2's bringup launch on top of
this — that's a separate, larger config job (costmaps, behaviour trees,
controller plugins).  This bridge gives you everything Nav2 needs as input.

## 5. Files in this folder

```
ros_slam/
├── README.md                    ← this file
├── nodes/
│   ├── ydlidar_node.py          YDLIDAR X2 → /scan (re-uses balancer.lidar_reader)
│   ├── odom_bridge_node.py      UDP 5100 → /odom + TF (odom→base_link, base_link→laser)
│   └── cmd_vel_bridge_node.py   /cmd_vel → UDP 5101
├── launch/
│   └── tasx_slam.launch.py      Brings the whole stack up under ros2 launch
├── config/
│   ├── slam_toolbox_params.yaml Tuned for YDLIDAR X2 + dead-reckoning odom
│   └── tasx.rviz                Saved RViz view (Map, /scan, /odom, TF)
└── maps/                        Saved maps land here (gitignored if you want)
```

## 6. Tuning notes

* If the **map drifts after each turn**, `WHEEL_SEP` is wrong.
  Edit it in **both** `odom_bridge_node.py` and `cmd_vel_bridge_node.py`
  (they must match each other and `hardware_main_no_imu.py`).
* If the **map is mirrored**, flip `ANGLE_FLIP_SIGN` in `ydlidar_node.py`
  from `-1.0` to `+1.0`.
* If **slam_toolbox can't keep up**, raise `minimum_time_interval` and
  `map_update_interval` in `slam_toolbox_params.yaml`.
* The **lidar mount offset** lives in `odom_bridge_node.py`'s
  `LIDAR_OFFSET_XYZ` constant — set it to the lidar's actual position
  on the robot in the `base_link` frame.
