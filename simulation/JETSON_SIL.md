# Jetson software in the loop

The ZED Box runs ROS 2 Humble, MAVROS, `zed-ros2-wrapper-vfs`, and
`visual-obstacle-detection` natively. This page builds that stack as an x86
container on the sim host and points it at Isaac Sim and ArduPilot SITL.

The detection scripts are cloned at the vehicle commit and are not edited.
`docker/jetson-sil/jetson_sil_bringup` is the sim launch: the same nodes as
`launch_all.launch.py`, with the wrapper in sim mode and MAVROS dialing SITL.

## Versions

| Piece | Vehicle | This container |
|---|---|---|
| OS | JetPack 6, Ubuntu 22.04 | Ubuntu 22.04 |
| ROS 2 | Humble, Fast DDS | Humble, `rmw_fastrtps_cpp` |
| ZED SDK | 5.1.0 | 5.5.1 |
| Wrapper | `zed-ros2-wrapper-vfs` `8b447118` | Stereolabs `v5.5.0` `431dcf4` |
| `zed_msgs` | matched to wrapper 5.1.0 | `zed-ros2-interfaces` tag `5.5.0` |
| Camera URDF | wrapper package | `ros-humble-zed-description` 0.2.0 |
| Detection | `visual-obstacle-detection` `cba2f42` | same commit |

SDK 5.5.1 is the version that opens the Isaac Sim 6.2 ZED stream. The vehicle
wrapper refuses an SDK newer than 5.1, so the container builds Stereolabs
`v5.5.0` instead. The vehicle's `depth_confidence` 40 and `depth_texture_conf`
99 are set in `docker/jetson-sil/jetson_sil_bringup/config/sim_zed.yaml`.

The scene streams one ZED X, on port 30000, at the vehicle launch's
placeholder pose. The launch opens that camera.

## What differs from the vehicle

- `sim_mode:=true`, stream `127.0.0.1:30000`
- `fcu_url:=tcp://127.0.0.1:5762` instead of `/dev/ttyACM0:115200`
- `use_sim_time:=true`. Isaac's `/clock` and this container's Humble do not
  deliver messages to each other, so `simulation/sil_clock_relay.py` forwards
  the stamp over UDP and the container republishes it
- `publish_tf:=false` and `publish_map_tf:=false`, plus the vehicle's static
  `base_link` → `zed1_camera_link` transform `(0.1524, 0, -0.127)`
- Grab SVGA at 15 Hz, point cloud at 15 Hz, depth stabilization 0, positional
  tracking off. The sim camera has no IMU. `depth_confidence` 40 and
  `depth_texture_conf` 99 are the vehicle fork's values
- `logging` stays off. `latency_logger` is not in this image

The latency relay is not part of this setup. No vehicle latency number has
been posted.

The avoidance check is Loiter with simple avoidance. `OA_TYPE` stays 0, so
this is not an Auto mission and not BendyRuler. The parameter file already
sets `AVOID_BEHAVE,1` (stop), `AVOID_MARGIN,2`, and `AVOID_ACCEL_MAX,3`.
A pass moves forward under a held pitch stick, stops, stays clear of every
board, and finishes within 0.75 m of that 2 m margin. The first face is on
the nose at east 0 m, north 3 m, so the stop is near north 1 m. Pitch PWM
1460 asks for about 1 m/s (`LOIT_SPEED` is 12.5 m/s at a full stick), which
stops in about 0.17 m at 3 m/s². `--altitude` defaults to 1.2 m, the center
of the faces. Give the hold longer than a realtime flight, because this
lockstep runs slower than the wall clock:

```bash
python simulation/ardu_poshold.py --mode loiter-forward --hold 90
```

## One-time build

From the repo root, on the sim host:

```bash
docker build -t jetson-sil docker/jetson-sil
```

`BASE_IMAGE` defaults to `nvidia/cuda:12.8.0-devel-ubuntu22.04`. A later
Jetson image can pass a different base:

```bash
docker build -t jetson-sil --build-arg BASE_IMAGE=<l4t-base> docker/jetson-sil
```

The ROS package line in the Dockerfile is Ubuntu 22.04.

Confirm the GPU inside the image:

```bash
docker run --rm --gpus all jetson-sil nvidia-smi -L
```

## Each run

Leave the Isaac shell unsourced. Both sides use Fast DDS. The clock relay
has to use the same Isaac ROS libraries as the bridge. The commands below
use the bundled Humble libraries, which are the ones that publish a `/clock`
this relay can read.

Four terminals, then a check from a second container shell:

1. Isaac Sim, from the repo root. Wait until the bridge is waiting on UDP 9002
   and the ZED stream is up. With a display attached, leave `DISPLAY` set:

```bash
export OMNI_KIT_ACCEPT_EULA=YES
export DISPLAY=:1
export XAUTHORITY=/run/user/1000/gdm/Xauthority
export ROS_DISTRO=humble
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$HOME/miniconda3/envs/env_isaaclab_3/lib/python3.12/site-packages/isaacsim/exts/isaacsim.ros2.core/humble/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
~/miniconda3/envs/env_isaaclab_3/bin/python simulation/ardupilot_bridge.py --viz kit --zed --obstacles --ros2 --port 9002
```

   Without a display, `unset DISPLAY` and pass `--headless` instead of
   `--viz kit`. The same interpreter either way.

   The same shell variables, plus Isaac's Humble `rclpy` on `PYTHONPATH`, and
   the same Isaac Lab interpreter, in a second terminal, before the container
   starts. The relay ignores a `/clock` sample that does not move forward,
   because the container's own republish comes back on the same topic.

```bash
export PYTHONPATH=$HOME/miniconda3/envs/env_isaaclab_3/lib/python3.12/site-packages/isaacsim/exts/isaacsim.ros2.core/humble/rclpy${PYTHONPATH:+:$PYTHONPATH}
~/miniconda3/envs/env_isaaclab_3/bin/python simulation/sil_clock_relay.py
```

2. ArduPilot SITL. Wait for `EKF3 IMU0 is using GPS`. This SITL binary already
   listens on TCP 5760, 5762, and 5763. MAVROS uses 5762. Do not add another
   listener on that port.

```bash
cd ~/ardupilot
Tools/autotest/sim_vehicle.py -v ArduCopter -f JSON --no-rebuild \
  --add-param-file=$HOME/go_aero/params/go_aero_ardupilot.param \
  --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14540
```

3. The container. `--ipc host` is required because the ZED stream uses shared
   memory. `--network host` lets it see SITL and the clock relay on UDP 39001.

The ZED SDK writes its compiled depth engine next to the models in
`/usr/local/zed/resources`. A `--rm` container discards that file, and the
next start compiles it again while lockstep is running. Seed the host
directory once from a container that has already opened the camera, then
mount it. Bags go to the host as well. `record_bag:=false` skips the bag.

```bash
mkdir -p "$HOME/go_aero/zed-resources" "$HOME/go_aero/sil_bags"
docker run --rm -it --gpus all --network host --ipc host \
  -v "$HOME/go_aero/zed-resources:/usr/local/zed/resources" \
  -v "$HOME/go_aero/sil_bags:/sil_bags" \
  jetson-sil ros2 launch jetson_sil_bringup sim.launch.py
```

4. In another container shell, or after the launch is up. `ros2 topic echo`
   and `ros2 topic hz` crash when the other side is Isaac, so count messages
   with a short Humble subscriber instead.

   A 60 s count on this host, taken while a second camera was still being
   rendered, gave:

   | Topic | Result |
   |---|---|
   | `/clock`, `/tf`, `/tf_static` | present |
   | `/zed1/zed_node/point_cloud/cloud_registered` | 2.35 Hz |

   The launch now starts one camera. That 2.35 Hz figure is not the
   one-camera rate, and the one-camera count has not been repeated. The
   wrapper is set to 15 Hz. 90% of that is 13.5 Hz. This MAVROS build does
   not advertise `/mavros/state`. The link is the `Got HEARTBEAT, connected.
   FCU: ArduPilot` line, and a heartbeat from system 1 on SITL TCP 5763.
   That link also drops about every 10 s: SITL heartbeats follow sim time,
   and MAVROS times them out on the wall clock.

   The detector publishes `/mavros/obstacle_distance_3d/send`. This MAVROS
   build's 3D plugin subscribes to `/obstacle_distance_3d/send`, and
   `sim.launch.py` remaps one onto the other. `PRX1_TYPE,2` selects
   ArduPilot's MAVLink proximity backend. Its timeout is the firmware
   constant `PROXIMITY_MAV_TIMEOUT_MS` (500), not a parameter. With the
   remap in place, a 4 s capture on TCP 5762 contained 135
   `OBSTACLE_DISTANCE_3D` frames and `SYS_STATUS` showed the proximity
   sensor present, enabled, and healthy. The check that stops
   `obstacle_detection` and waits for that health bit to clear has not
   been run again since the bit came on.

The first camera open compiles the neural depth model and can take several
minutes. That cache is inside the
container, so the next `docker run` compiles it again. With an obstacle in
the scene, `obstacle_detection` logs representatives on
`/merged_cloud/obstacles`.

Stop with Ctrl-C in the Isaac, clock-relay, SITL, and launch terminals, then
exit the container.
