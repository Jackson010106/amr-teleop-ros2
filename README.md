# AMR Bluetooth Gamepad Teleoperation (`amr_teleop`)

Standalone **ROS 2 Jazzy** teleoperation package for an Autonomous Mobile Robot (AMR) running on **Raspberry Pi 5 · Ubuntu 24.04 · ROS 2 Jazzy**, controlled by a **Zebronics Max Link Pro** Bluetooth gamepad.

> **Hardware Safety Warning:** There is currently **no physical emergency stop (E-stop)** button on this robot. The software safety features in this package (disarmed boot, double interlock, stale-input watchdog, conflict rejection, zero-on-exit) **do not replace a hardware E-stop** that physically cuts motor power. Install a physical E-stop before regular or unattended operation.

---

## Status

| Area | Status |
|---|---|
| Local software implementation (`amr_teleop`) | Complete (Phases 5–6) |
| Controller mapping (Zebronics Max Link Pro, PS4 mode `054c:05c4`) | Verified on Ubuntu 24.04 dev PC (Phase 2) |
| DDSM115 / `ros2_control` motor interface | Verified read-only on Pi 5 (Phase 3: `/cmd_vel_stamped`, `TwistStamped`, CycloneDDS) |
| Pi hardware movement testing | **Not yet performed** (`test_mode: true` by default) |

---

## Verified Controller Mapping (Zebronics Max Link Pro)

Paired over Bluetooth in **PS4 / DualShock 4 emulation mode** (`054c:05c4`, `Wireless Controller`). Pair the Raspberry Pi 5 in this **same Bluetooth mode** so indices remain identical.

| Control | ROS 2 `/joy` Index | Resting | Full Active | Function |
|---|---|---|---|---|
| **R2** (analog) | `axes[5]` (`buttons[7]`) | `+1.0` | `-1.0` | Forward (proportional) |
| **L2** (analog) | `axes[2]` (`buttons[6]`) | `+1.0` | `-1.0` | Reverse (proportional) |
| **Left Stick X** | `axes[0]` | `-0.004` | Left `+1.0` / Right `-1.0` | Proportional steering (REP-103) |
| **Options** | `buttons[9]` | `0` | `1` | Toggle **Arm / Disarm** |
| **L1** | `buttons[4]` | `0` | `1` | Hold-to-enable **Deadman** |
| **Circle (`○`)** | `buttons[1]` | `0` | `1` | Instant **Software Disable** |

### Safety Behavior
1. **Starts `DISARMED`** — publishes `0.0` linear and `0.0` angular velocity.
2. **Double interlock** — press **Options** (with both triggers released) to arm (`ARMED_IDLE`), then **hold L1** to drive (`ACTIVE`). Releasing **L1** stops immediately.
3. **Simultaneous driving & steering** — `R2` + Left Stick produces smooth curved forward motion; `L2` + Left Stick produces curved reverse motion. Lateral `linear.y` is always `0.0`.
4. **Conflicting triggers** — pressing `R2` and `L2` together commands `linear.x = 0.0` (and `angular.z = 0.0` when `zero_angular_on_conflict: true`).
5. **Disconnect / stale input** — if `/joy` exceeds `controller_timeout_sec` (`0.5 s`), enters `FAULT_STOP` and outputs zero. Reconnecting transitions to `DISARMED` and **never resumes motion automatically**.
6. **Clean exit** — sends repeated zero-velocity commands on `SIGINT` / `SIGTERM`.
7. **`joy_node` dead zone** — kept strictly at `0.0` in `teleop.launch.py` because `R2`/`L2` rest at `+1.0` and sweep through `0.0`. All dead zones are applied in `amr_teleop`.

---

## Verified AMR Motor Interface (DDSM115 via `ros2_control`)

The existing `ros2gobot` stack drives the DDSM115 smart motors via `controller_manager/ros2_control_node` (`diff_drive_controller/DiffDriveController`):

| Parameter | Verified Value |
|---|---|
| Command topic | `/cmd_vel_stamped` |
| Message type | `geometry_msgs/msg/TwistStamped` (`command_frame_id: "base_footprint"`) |
| RMW middleware | `rmw_cyclonedds_cpp` (must match the running robot stack) |
| Wheel separation / radius | `0.39 m` / `0.05035 m` |
| Controller `cmd_vel_timeout` | `0.5 s` |
| Controller max limits | Linear `±1.0 m/s` (`±0.4 m/s²`), Angular `±2.0 rad/s` (`±1.0 rad/s²`) |
| `amr_teleop` safe defaults | Forward `0.25 m/s`, Reverse `0.15 m/s`, Angular `0.60 rad/s` |

> **Onboard Bluetooth Note:** On the inspected Pi 5, `/boot/firmware/config.txt` sets `dtoverlay=disable-bt` and `enable_uart=1` (typically required to keep `/dev/ttyAMA0` free for the `bno086_uartrvc_driver` IMU). Do **not** blindly remove `dtoverlay=disable-bt`. The safest option is a plug-and-play **USB Bluetooth dongle** so onboard UART/IMU configuration stays untouched.

---

## Package Structure

```text
amr-teleop-ros2/
├── amr_teleop/
│   ├── controller_handler.py   # Joy parsing, trigger norm, conflict & NaN checks
│   ├── velocity_mapper.py      # Dead zones, expo, EMA filter, accel/decel limiter
│   ├── safety_monitor.py       # Arm/deadman FSM, watchdog, fault lockout
│   ├── motor_interface.py      # Twist / TwistStamped adapter + test_mode isolation
│   └── teleop_node.py          # ROS 2 node, timer loop, clean shutdown
├── config/
│   └── teleop.yaml             # All tunable parameters
├── launch/
│   └── teleop.launch.py        # joy_node (deadzone=0.0) + amr_teleop_node
├── test/                       # Unit tests + ament lint tests
├── package.xml
├── setup.py
├── setup.cfg
└── README.md
```

---

## Local Development & Testing (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/amr_teleop_dev_ws/src
ln -s ~/Projects/amr-teleop-ros2 ~/amr_teleop_dev_ws/src/amr_teleop
cd ~/amr_teleop_dev_ws
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select amr_teleop
colcon test-result --verbose
```

Run in **safe dry-run mode** (publishes **only** to `/teleop/cmd_vel_test`, never `/cmd_vel_stamped`):

```bash
ros2 launch amr_teleop teleop.launch.py test_mode:=true
```

Inspect generated velocity commands in another terminal:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /teleop/cmd_vel_test
```

---

## Raspberry Pi 5 Isolated Deployment

> **Strict File Protection:** Never clone or build this package inside `~/ros2gobot`, `~/bno086_ws`, or `~/rplidar_ws`, and never modify existing motor drivers, `/boot/firmware/config.txt`, `.bashrc`, `.profile`, or `systemd` services.

### 1. Check for target directory conflicts first
```bash
ls -la ~/amr_teleop_ws 2>&1
```
**If `~/amr_teleop_ws` already exists and contains files, STOP and inspect before proceeding.**

### 2. Source ROS 2 Jazzy and create an isolated workspace
```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/amr_teleop_ws/src
```

### 3. Clone the repository
Replace `Jackson010106` with the published GitHub username:
```bash
cd ~/amr_teleop_ws/src
git clone https://github.com/Jackson010106/amr-teleop-ros2.git
```

### 4. Review dependencies before installing
Required packages (`package.xml`):
- `ros-jazzy-rclpy`
- `ros-jazzy-sensor-msgs`
- `ros-jazzy-geometry-msgs`
- `ros-jazzy-joy` *(must be installed on the Pi — not preinstalled)*
- `ros-jazzy-launch`
- `ros-jazzy-launch-ros`
- `ros-jazzy-ament-index-python`

Inspect what `rosdep` would install using `--simulate` first:
```bash
cd ~/amr_teleop_ws
rosdep install --from-paths src --ignore-src -r --simulate
```
Once reviewed and approved, run without `--simulate`:
```bash
rosdep install --from-paths src --ignore-src -r -y
```

### 5. Build the isolated workspace
```bash
cd ~/amr_teleop_ws
colcon build --symlink-install
source ~/amr_teleop_ws/install/setup.bash
```

### 6. Launch in dry-run mode first (wheels off ground / no motor output)
Match the robot's CycloneDDS middleware (`rmw_cyclonedds_cpp`):
```bash
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source ~/amr_teleop_ws/install/setup.bash
ros2 launch amr_teleop teleop.launch.py test_mode:=true
```

### 7. Controlled Hardware Test (ONLY after dry-run passes, wheels lifted off ground!)
With the existing robot stack running unmodified in its own terminal/service:
```bash
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source ~/amr_teleop_ws/install/setup.bash
ros2 launch amr_teleop teleop.launch.py test_mode:=false
```

---

## Future Compatibility (Nav2 / SLAM / `twist_mux`)

- Zero hardcoded `/cmd_vel` references.
- Supports both `geometry_msgs/msg/Twist` and `geometry_msgs/msg/TwistStamped`.
- To integrate with the existing `twist_mux.yaml` later, override `command_topic:=/cmd_vel_joy` (or `twist_stamped` matching the mux config) without changing Python code.

---

## Git Updates & Rollback

Check status (non-destructive):
```bash
cd ~/amr_teleop_ws/src/amr-teleop-ros2
git status
git log --oneline -n 5
```

Update to the latest commit and rebuild:
```bash
cd ~/amr_teleop_ws/src/amr-teleop-ros2
git pull --ff-only
cd ~/amr_teleop_ws
colcon build --symlink-install
source ~/amr_teleop_ws/install/setup.bash
```

Roll back safely to a previous commit/tag (after checking `git status` is clean):
```bash
cd ~/amr_teleop_ws/src/amr-teleop-ros2
git checkout <tag-or-commit>
cd ~/amr_teleop_ws
colcon build --symlink-install
```

---

## Troubleshooting

- **`bluetoothctl` shows `No default controller available` on Pi 5:** Check `grep disable-bt /boot/firmware/config.txt`. If disabled to preserve `/dev/ttyAMA0` for BNO086, use a USB Bluetooth dongle instead of removing the overlay.
- **Controller paired but no `/joy` messages:** Verify `ls -la /dev/input/js*` and `ros2 run joy joy_enumerate_devices`. Confirm Bluetooth mode is `Wireless Controller` (`054c:05c4`, PS4 mode).
- **Nodes do not see each other between `amr_teleop` and `ros2gobot`:** Confirm `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` is set in the `amr_teleop` terminal to match `ros2gobot`.
- **Triggers read `0.5` at rest or feel dead around half press:** Ensure `joy_node` runs with `deadzone: 0.0` (already set in `teleop.launch.py`).
- **Node stays `DISARMED` when pressing `Options`:** Release both `R2` and `L2` triggers first (anti-runaway interlock), confirm `software_enabled: true`, and verify `/joy` messages arrive within `controller_timeout_sec`.
- **No motion when `ARMED_IDLE`:** Hold `L1` (deadman) while squeezing `R2` or `L2`.
- **Motor does not move in `test_mode:=true`:** Expected — dry-run mode only publishes to `/teleop/cmd_vel_test`.
