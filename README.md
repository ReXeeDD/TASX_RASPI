# TASX — LiDAR SLAM + Navigation

Run autonomous mapping & click-to-navigate with a YDLIDAR X2.  
No robot hardware needed to test the SLAM + GUI on a laptop.

---

## Quick Start (Laptop / No Hardware)

```bash
# 1. Install pixi  (https://prefix.dev)
curl -fsSL https://pixi.sh/install.sh | bash   # Linux / macOS
# or: iwr -useb https://pixi.sh/install.ps1 | iex   # Windows PowerShell

# 2. Clone / copy this folder, then:
cd TASX_APRIL_28
pixi install            # installs numpy, pyserial, pillow, customtkinter

# 3. Terminal 1 — background SLAM process
pixi run navigate

# 4. Terminal 2 — live map GUI
pixi run map-gui
# For remote Pi: pixi run map-gui -- --ip <Pi-IP>
```

Right-click anywhere on the white (free) area of the map to set a navigation goal.

---

## Two-Process Architecture

```
Terminal 1 (Pi)      Terminal 2 (Pi)      Laptop
─────────────────    ─────────────────    ─────────────────
hardware_main        navigate.py          map_gui.py
_no_imu.py      <-> (SLAM + nav)    <->  (live map + goals)
(WASD driver)        UDP 5100/5101        TCP 5555
```

| Process | Command | Description |
|---------|---------|-------------|
| Robot driver | `pixi run drive` | Non-balancing WASD (Pi only) |
| Full balancer | `pixi run start` | MPC balancing (Pi, robot env) |
| SLAM | `pixi run navigate` | Background mapping |
| Map GUI | `pixi run map-gui` | Live map + click-to-navigate |

---

## Robot Setup (Raspberry Pi)

```bash
# Full robot environment (MPC + servos):
pixi install -e robot

# Run balancing robot:
pixi run -e robot start

#staic balcing
pixi run -e robot static_slam

#slam
pixi run -e ros slam rviz:=false

#foxglove
pixi run -e ros ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765


#save map

pixi run -e ros save_map ros_slam/maps/my_room

#reset esp
pixi run -e robot python balancer/esp_reset.py



# Or non-balancing (simpler):
pixi run -e robot drive
```

Then on your **laptop**, in a second terminal:
```bash
pixi run navigate          # starts SLAM (needs LiDAR on /dev/ttyUSB0)
pixi run map-gui -- --ip <Pi-WiFi-IP>
```

---

## LiDAR Port

| Platform | Default port |
|----------|-------------|
| Raspberry Pi | `/dev/ttyUSB0` |
| Linux laptop | `/dev/ttyUSB0` |
| Windows laptop | `COM3` |

Edit `LIDAR_PORT` at the top of `balancer/navigate.py` if yours is different.  
On Linux: `sudo chmod 666 /dev/ttyUSB0` (once).

---

## Key Bindings (robot terminal)

| Key | Action |
|-----|--------|
| W / S | Forward / Backward |
| A / D | Turn left / right |
| V / C | Stand up / crouch |
| X | Emergency stop (cancels nav too) |
| Q | Quit & safe shutdown |