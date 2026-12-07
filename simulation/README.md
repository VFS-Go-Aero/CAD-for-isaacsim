# Go Aero Isaac Sim Simulation

This folder contains the Python scripts that drive the Go Aero eVTOL simulation in NVIDIA Isaac Sim, with PX4 or ArduCopter SITL in the loop.

For installation and one-time setup, see the [root README](../README.md).
For internals, see [ARCHITECTURE.md](./ARCHITECTURE.md) and [PX4_API.md](./PX4_API.md).

---

## What This Is

A real-time visual simulation of the Go Aero quadrotor flying under PX4 autopilot control. Two modes are supported:

| Mode | Physics | Use case |
|------|---------|----------|
| **Visualizer** (`px4_visualizer.py`) | PX4 SIH (internal) | Smooth visualization, demos, autonomy testing against PX4's generic quadrotor model |
| **Bridge** (`px4_bridge.py`) | Isaac Sim PhysX | Hardware-In-The-Loop (HIL) — full physics, real airframe parameters |

Use the Visualizer mode for quick demos and autonomy work; use the Bridge when you need PhysX to be the source of truth (airframe tuning, real motor/prop characterisation, collision and ground-effect experiments).

---

## Where It Lives

### In this repo (GitHub)

```
CAD-for-isaacsim/
├── simulation/                ← you are here
│   ├── README.md
│   ├── ARCHITECTURE.md
│   ├── PX4_API.md
│   ├── _frames.py             shared NED/ENU + mesh-fix quaternion helpers
│   ├── build_scene.py         build vehicle_scene.usd from STL meshes
│   ├── open_scene.py          open scene with PID hover controller (no PX4)
│   ├── px4_visualizer.py      mirror PX4 SIH pose into Isaac Sim   (default mode)
│   ├── px4_bridge.py          PX4 HIL bridge (sensors out, motors in)
│   ├── ardupilot_bridge.py    ArduCopter JSON lockstep bridge
│   ├── ardu_poshold.py        ArduCopter GUIDED takeoff, hover, land
│   ├── add_lidar_tutorial.py  RTX LiDAR tutorial with altitude hold
│   ├── add_zed_tutorial.py    ZED X IPC stream from the chassis mounts
│   ├── zed_setup.py           shared ZED mounts, stream graph, obstacles
│   ├── zed_stream_check.py    open one ZED SDK stream and print a grab
│   ├── ZED_TUTORIAL.md        ZED install, versions, and stream check
│   ├── JETSON_SIL.md          Jetson SIL container and sim launch
│   ├── params/go_aero_ardupilot.param
│   ├── joystick_control.py    (Phase 2) Xbox controller → MANUAL_CONTROL to PX4
│   └── fly_demo.py            MAVSDK script: takeoff, fly square, land
├── meshes/                    STL files: frame.stl, FR.stl, FL.stl, BR.stl, BL.stl
├── go_aero_vehicle.urdf       reference URDF (not used at runtime)
├── XML2_fixed.urdf            alternate URDF
└── README.md                  install + setup guide
```

### On the EC2 instance (`isaac-sim-massrobotics-01`, IP `52.91.203.66`)

```
/home/ubuntu/
├── miniconda3/                                   conda + env_isaaclab_3 env
├── PX4-Autopilot/                                PX4 source + built SITL binary
├── ardupilot/                                    ArduCopter SITL
└── go_aero/                                      runtime working dir
    ├── meshes/                                   copy of repo meshes
    ├── assets/
    │   ├── vehicle_scene.usd                     built by build_scene.py
    │   └── ground_plane/                         plane USDA and checker textures
    ├── build_scene.py
    ├── open_scene.py
    ├── px4_visualizer.py
    ├── px4_bridge.py
    ├── ardupilot_bridge.py
    ├── ardu_poshold.py
    ├── add_lidar_tutorial.py
    ├── add_zed_tutorial.py
    ├── zed_setup.py
    ├── zed_stream_check.py
    ├── fly_demo.py
    └── params/go_aero_ardupilot.param
```

The scripts read the scene from `~/go_aero/assets/vehicle_scene.usd` (a hard-coded path inside each script — see the *Updating* section if you need to change this).

---

## How to Run

Three terminals (or `tmux` panes). Activate the conda env in each first:

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate env_isaaclab_3
```

### Visualizer mode (PX4 SIH physics)

| Terminal | Command | Wait for |
|---|---|---|
| 1 — PX4 | `cd ~/PX4-Autopilot/build/px4_sitl_default && PX4_SYS_AUTOSTART=10040 PX4_SIM_MODEL=sihsim_quadx bin/px4 -d` | `Ready for takeoff!` |
| 2 — Isaac Sim | `python ~/go_aero/px4_visualizer.py --device cuda --mavlink-port 14550` | `Visualizer running!` (~90 s) |
| 3 — Mission | `python ~/go_aero/fly_demo.py --loops 3 --altitude 5 --size 8` | takeoff → square → land |

### HIL bridge mode (Isaac Sim PhysX is the physics)

| Terminal | Command | Wait for |
|---|---|---|
| 1 — Bridge | `python ~/go_aero/px4_bridge.py --device cuda --px4-port 4560` | `Waiting for PX4 on TCP 4560...` |
| 2 — PX4 | `cd ~/PX4-Autopilot/build/px4_sitl_default && PX4_SYS_AUTOSTART=10050 PX4_SIM_MODEL=none_go_aero bin/px4 -d` | bridge prints `PX4 connected. Bridge running.`; PX4 then prints `Ready for takeoff!` after EKF converges (~3 s) |
| 3 — Mission | `python ~/go_aero/fly_demo.py --loops 2 --altitude 5 --size 8` | takeoff → square → land |

The bridge requires the `chassis_IMU` prim to exist in the USD — rebuild the scene first (`python ~/go_aero/build_scene.py --headless`) if you're upgrading from an earlier checkout.

### ArduCopter visualizer (SITL physics, Isaac Sim mirrors pose)

`px4_visualizer.py` disables rigid bodies, so PhysX does not pull the model through the ground. ArduCopter's own quadrotor model flies the vehicle.

| Terminal | Command | Wait for |
|---|---|---|
| 1 — ArduCopter | `cd ~/ardupilot && Tools/autotest/sim_vehicle.py -v ArduCopter --no-rebuild --add-param-file=$HOME/go_aero/params/go_aero_ardupilot.param --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14540` | `Ready to FLY` |
| 2 — Isaac Sim | `python ~/go_aero/px4_visualizer.py --device cuda --mavlink-port 14550` | `Visualizer running!` |
| 3 — Mission | `python ~/go_aero/ardu_poshold.py --altitude 5 --hold 30` | takeoff → GUIDED hover → land |

### ArduCopter PhysX bridge (JSON lockstep)

Start the bridge first. It steps PhysX once per servo packet on UDP 9002 and sends one JSON state reply. Command 0.5 produces vehicle weight. Mission Planner uses SITL TCP 5760.

| Terminal | Command | Wait for |
|---|---|---|
| 1 — Bridge | `python ~/go_aero/ardupilot_bridge.py --device cuda --port 9002` | `Waiting for ArduPilot SITL` |
| 2 — ArduCopter | `cd ~/ardupilot && Tools/autotest/sim_vehicle.py -v ArduCopter -f JSON --no-rebuild --add-param-file=$HOME/go_aero/params/go_aero_ardupilot.param --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14540` | bridge prints `Bridge running.` |
| 3 — Mission | Mission Planner on TCP 5760, or `python ~/go_aero/ardu_poshold.py --port 14540` | hover, no EKF failsafe |

### LiDAR tutorial

```bash
python ~/go_aero/add_lidar_tutorial.py --headless --hover 2.0 --duration 10
```

### ZED tutorial

```bash
python ~/go_aero/add_zed_tutorial.py --headless --obstacles --ros2 --duration 120
```

Versions, the extension build, and the second-terminal stream check are in [ZED_TUTORIAL.md](./ZED_TUTORIAL.md).

Connect a viewer with NICE DCV at `https://52.91.203.66:8443` to see the Isaac Sim viewport.

---

## How to Update

The scripts on the EC2 instance live in `~/go_aero/` — that's a **copy** of the repo files, not a clone. Three workflows:

### Workflow A — Edit on EC2, push back to git (typical)

```bash
# On the EC2 instance
cd ~/go_aero
nano px4_visualizer.py         # or vim/code-server

# When happy, copy back into the repo clone
cd ~/go_aero_repo               # the cloned CAD-for-isaacsim
git checkout sgoss/isaac-sim-import
cp ~/go_aero/{build_scene,open_scene,px4_visualizer,px4_bridge,ardupilot_bridge,ardu_poshold,add_lidar_tutorial,add_zed_tutorial,zed_setup,zed_stream_check,fly_demo,_frames}.py simulation/

# Commit and push
git add simulation/
git commit -m "Tweak visualizer: <what changed>"
git push origin sgoss/isaac-sim-import
```

### Workflow B — Edit locally, sync to EC2 via scp

```bash
# Local clone
git clone -b sgoss/isaac-sim-import git@github.com:VFS-Go-Aero/CAD-for-isaacsim.git
cd CAD-for-isaacsim
# ...edit simulation/*.py...

# Push edits to EC2
scp -i isaac-sim-keypair.pem simulation/*.py ubuntu@52.91.203.66:~/go_aero/

# Then commit + push as usual
git add simulation/ && git commit -m "..." && git push
```

### Workflow C — Pull from git on EC2

```bash
ssh -i isaac-sim-keypair.pem ubuntu@52.91.203.66
cd ~/go_aero_repo && git pull
cp simulation/*.py ~/go_aero/
```

### When you change the scene structure (`build_scene.py`)

You must rebuild the USD scene before the visualizer can see the change:

```bash
conda activate env_isaaclab_3
python ~/go_aero/build_scene.py --headless     # ~60 s
```

### When you change `px4_visualizer.py` or `fly_demo.py`

Just restart the corresponding terminal — no rebuild needed.

### When you change PX4 airframe parameters

```bash
cd ~/PX4-Autopilot
make px4_sitl                                   # rebuild PX4 (~3 min first time, ~30 s incremental)
```

Then restart the PX4 terminal.

---

## File Map

| File | Reads | Writes | Other side |
|---|---|---|---|
| `build_scene.py` | `~/go_aero/meshes/*.stl` | `~/go_aero/assets/vehicle_scene.usd` | — |
| `open_scene.py` | `~/go_aero/assets/vehicle_scene.usd` | viewport | — (standalone, no PX4) |
| `px4_visualizer.py` | USD scene + MAVLink UDP `:14550` | viewport (physics off) | PX4 SIH or ArduCopter SITL |
| `px4_bridge.py` | USD scene + MAVLink TCP `:4560` (bidirectional) | HIL_SENSOR / HIL_GPS out, HIL_ACTUATOR_CONTROLS in | PX4 SITL (HIL mode) |
| `ardupilot_bridge.py` | USD scene + one SIM_JSON servo packet on UDP `:9002` | one JSON state reply per packet | ArduCopter `-f JSON` |
| `ardu_poshold.py` | MAVLink UDP `:14540` | GUIDED takeoff, hover, land | ArduCopter |
| `add_lidar_tutorial.py` | USD scene | RTX LiDAR ranges, upward hover force | — |
| `add_zed_tutorial.py` | USD scene | ZED X IPC stream on port 30000 | ZED SDK / `zed_stream_check.py` |
| `zed_setup.py` | — | mounts, stream graph, checkerboard boards | used by the tutorial and `ardupilot_bridge.py --zed` |
| `fly_demo.py` | — | MAVSDK UDP `:14540` | PX4 (offboard) |
| `joystick_control.py` | Xbox controller (USB) | MAVLink `MANUAL_CONTROL` over UDP `:14550` | PX4 GCS endpoint |

See [PX4_API.md](./PX4_API.md) for the MAVLink message and MAVSDK method details, and [ARCHITECTURE.md](./ARCHITECTURE.md) for the full data flow.

---

## Common Tasks

### Change the demo flight pattern
Edit `fly_demo.py` — the `waypoints` list and the `for loop in range(args.loops)` body.

### Add a new MAVLink message handler in the visualizer
Edit `px4_visualizer.py` `mavlink_receiver()` — add an `elif msg_type == 'YOUR_MSG':` branch and store fields into `vehicle_state`.

### Move the simulated home location
Edit `px4_bridge.py` constants `HOME_LAT`, `HOME_LON`, `HOME_ALT` (currently set to Boston for the Mass Robotics demo).

### Change vehicle mass / inertia / motor layout
Edit `build_scene.py` — `mass_api.CreateMassAttr(...)`, the `props` dict (motor positions), and prop mass. Then **rebuild the scene**.

### Change the camera angle
Edit the `cam.set_position_world(...)` and `cam.set_target_world(...)` calls near the top of `px4_visualizer.py` or `open_scene.py`.

---

## HIL Bridge — Airframe Setup

The `none_go_aero` airframe (`~/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/10050_none_go_aero`) must tell PX4 to run in HIL mode and disable its internal sensor sims. The PX4 rc script `px4-rc.mavlinksim` already starts `simulator_mavlink` on TCP port 4560 when `PX4_SIM_MODEL` is not `sihsim`/`gz`, so no extra `simulator_mavlink` line is needed — we just need the param flips:

```sh
# HIL mode: simulator provides sensors, PX4 provides actuators
param set-default SYS_HITL 1
param set-default SENS_EN_GPSSIM 0
param set-default SENS_EN_BAROSIM 0
param set-default SENS_EN_MAGSIM 0
```

Re-apply after a fresh PX4 checkout with:

```bash
sed -i '/^set AUTOCNF/a param set-default SYS_HITL 1\nparam set-default SENS_EN_GPSSIM 0\nparam set-default SENS_EN_BAROSIM 0\nparam set-default SENS_EN_MAGSIM 0' \
  ~/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/10050_none_go_aero
cd ~/PX4-Autopilot && make px4_sitl
```

The bridge defaults to `--protocol tcp` to match PX4's out-of-the-box TCP client. If you patch `px4-rc.mavlinksim` to launch `simulator_mavlink` with `-u`, also pass `--protocol udp` to the bridge.

The SIH visualizer mode is unaffected — it uses a different airframe (`10040_sihsim_quadx`) that leaves `SYS_HITL=0`.

---

## HIL Bridge — Verification

After a rebuild + PX4 restart, work through these steps to confirm the loop is actually closed:

1. **Rebuild scene** — `python ~/go_aero/build_scene.py --headless`. Grep the resulting USD for `chassis_IMU` to confirm the sensor prim exists.
2. **Start bridge first** — `python ~/go_aero/px4_bridge.py --device cuda --px4-port 4560`. The bridge binds the TCP port and prints `Waiting for PX4 on TCP 4560...`. It must be up before PX4, because PX4's `simulator_mavlink` is the TCP *client*.
3. **Start PX4** — `PX4_SYS_AUTOSTART=10050 PX4_SIM_MODEL=none_go_aero bin/px4 -d`. PX4 connects into the bridge; the bridge prints `PX4 connected. Bridge running.` and ~3 s later PX4 prints `Ready for takeoff!` (EKF converged on our sensors).
4. **Fly offboard** — `python ~/go_aero/fly_demo.py --altitude 5 --size 8 --loops 2`. Expect the bridge's status line to show motors hovering around ~0.5–0.6 during hover, not pegged at 0 or 1. In the DCV viewport the vehicle should visibly pitch forward/back while moving.
5. **Sanity kill** — stop the bridge mid-flight. PX4 must enter failsafe within `COM_OF_LOSS_T` seconds and print `Sensor timeout`. If it doesn't, PX4 is still using its internal SIH and the HIL airframe changes above didn't take effect.
6. **Regression** — the old visualizer path (`px4_visualizer.py`) should still work unchanged against the SIH airframe.

## Xbox Manual Flight (`joystick_control.py`)

`joystick_control.py` runs on your **local Windows machine** (not on EC2) and feeds an Xbox controller's sticks into PX4 as `MANUAL_CONTROL` MAVLink messages over UDP. PX4 already binds 14550 for its default GCS instance, so no PX4-side changes are needed — just open UDP 14550 inbound on the VividCloud security group to your home IP.

### Setup

1. Plug Xbox controller into the Windows machine, confirm Windows sees it under *Set up USB game controllers*.
2. `pip install pygame pymavlink`
3. Open the EC2 security group `isaac-sim-sg` (in the VividCloud `us-east-1` account) and add an inbound UDP rule for port 14550 from your current IP (`curl ifconfig.me`). Rule source: `your.ip.here/32`.
4. Start PX4 on EC2 (either SIH or HIL mode works):
   ```bash
   cd ~/PX4-Autopilot/build/px4_sitl_default
   PX4_SYS_AUTOSTART=10040 PX4_SIM_MODEL=sihsim_quadx bin/px4 -d    # SIH path
   # or the HIL path — also start px4_bridge.py in a second terminal
   ```
5. From Windows: `python simulation/joystick_control.py --ec2-ip 52.91.203.66`
6. **A** = arm, **B** = disarm, **Y** = cycle mode (STABILIZED → ALTITUDE → POSITION), sticks = control.

### Stick layout

| Xbox axis | PX4 field | Range |
|---|---|---|
| Left stick X | roll | [-1000, 1000] |
| Left stick Y | pitch (inverted) | [-1000, 1000] |
| Right stick X | yaw | [-1000, 1000] |
| Right stick Y | throttle (remapped) | [0, 1000] |

5 % deadzone on each axis by default; pass `--deadzone 0.1` to widen.

### Failsafe behaviour

If the controller disconnects mid-flight, the pygame axes return zero and the script keeps streaming neutral sticks. If the script itself dies, PX4's `COM_RC_LOSS_T` failsafe (default 0.5 s) triggers and the autopilot auto-lands / RTLs depending on the param.

On graceful shutdown (Ctrl-C) the script sends 1 s of neutral sticks followed by a disarm command, so the vehicle settles rather than latching the last stick input.

---

## HIL Bridge — Tuning

The bridge exposes four tuning knobs at the top of `px4_bridge.py`:

| Constant | Default | Notes |
|---|---|---|
| `MAX_THRUST_PER_MOTOR` | `2 × hover ≈ 24.5 N` | Bump to 3× hover for acro-style response |
| `K_TAU` | `0.016 m` | Moment-per-unit-thrust. Adjust if yaw response is too soft/twitchy |
| `ACC_NOISE_STD`, `GYRO_NOISE_STD`, ... | small | Pass `--no-noise` to disable entirely while debugging |
| `SENSOR_RATE` | `250` Hz | Physics step rate + HIL_SENSOR send rate. Keep them equal |

Inertia and mass live in `build_scene.py` — edit `mass_api.CreateMassAttr` / `CreateDiagonalInertiaAttr` and rebuild the scene.

---

## Stopping & Costs

The instance is `g6e.2xlarge` (NVIDIA L40S, 46 GB VRAM) — about **$2/hr on-demand** when running. An EC2 instance scheduler tag (`Schedule = isaacsim`) auto-stops it nightly, but stop it manually when done:

```bash
aws ec2 stop-instances --profile vividcloud-exp --region us-east-1 --instance-ids i-00f42bf1ca1f91f99
```
