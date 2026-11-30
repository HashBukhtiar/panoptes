# DES1.2 ROS 2 client (Docker, Ubuntu 24.04 + Jazzy)

The simulation (`scripts/DES1.2_proj/run_poses.py --ros2`) runs a ROS 2 node inside Isaac Lab, using the ROS 2
Jazzy libraries bundled with Isaac Sim and the Zenoh middleware (`rmw_zenoh_cpp`). This container
(`ros:jazzy-ros-base-noble`, i.e. Ubuntu 24.04 LTS with ROS 2 Jazzy) runs the Zenoh router the sim connects to
(`localhost:7447`), plus a keyboard teleop and a camera viewer. All ROS traffic goes through the router, so no DDS
discovery has to cross the Docker network.

```
Windows host                                        Docker container "des12-ros"
+----------------------------------+   TCP 7447    +-------------------------------+
| run_poses.py --ros2              | <-----------> | rmw_zenohd (Zenoh router)     |
|   node "des12_sim" (Zenoh client)|               | des12-teleop (keyboard)       |
+----------------------------------+               | des12-camera (rqt_image_view) |
                                                   | ros2 CLI                      |
                                                   +-------------------------------+
```

The TWIST2 client container uses the same port, so only one of the two can run at a time (the start script stops
`twist2-ros` if it is running).

## Quick start (PowerShell)

`scripts/DES1.2_proj/start_des12.ps1` starts Docker Desktop if needed, starts the container (building the image the
first time), launches the simulation in its own console window, waits for its ROS 2 node and opens the camera
viewer and teleop.

```powershell
.\scripts\DES1.2_proj\start_des12.ps1                 # everything, with the Isaac Sim window
.\scripts\DES1.2_proj\start_des12.ps1 -Headless       # no Isaac Sim window (faster); watch through the camera viewer
.\scripts\DES1.2_proj\start_des12.ps1 -Stop           # stop the simulation, the windows and the container
```

Other switches: `-NoCamera`, `-NoTeleop`, `-Rebuild` (rebuild the image), `-SimArgs '--camera_rate','10'`
(extra `run_poses.py` arguments).

## Start manually

Run these from the repository root.

```bash
# 1. Start the client container (builds the image the first time)
docker compose -f scripts/DES1.2_proj/ros2_client/docker-compose.yml up -d --build

# 2. Start the simulation with ROS 2 control
uv run python scripts/DES1.2_proj/run_poses.py --viz kit --ros2

# 3. Keyboard teleop and camera viewer (each opens a window through WSLg)
docker exec -it des12-ros des12-teleop
docker exec -it des12-ros des12-camera

# Stop the container when done
docker compose -f scripts/DES1.2_proj/ros2_client/docker-compose.yml down
```

Start the container before the simulation: the sim exits with an error if it cannot reach the router.

For a ROS 2 shell, run `docker exec -it des12-ros bash`. The examples below assume such a shell.

## Running the client on a separate Ubuntu 24.04 machine or VM

The image works on any Docker host. On a native Linux host, replace the WSLg `environment`/`volumes` entries in
`docker-compose.yml` with `DISPLAY=${DISPLAY}` and `/tmp/.X11-unix:/tmp/.X11-unix` (and run `xhost +local:` once).
Then point the simulation at that machine's router:

```powershell
uv run python scripts/DES1.2_proj/run_poses.py --viz kit --ros2 --ros_router tcp/<client-ip>:7447
```

## Inputs

Angles are in radians and rates in rad/s. Only `yaw_joint`, `pitch_joint` and `roll_joint` are commanded; the gear
joints follow them on their own and are ignored in commands. Commands are clamped to soft limits
(`COMMAND_LIMITS_DEG` in `run_poses.py`: yaw +/-180 deg, pitch and roll +/-90 deg).

| Topic / service | Type | Effect |
|---|---|---|
| `/des12/joint_command` | `sensor_msgs/JointState` | Move to positions (by joint name), at up to `--max_speed` |
| `/des12/named_pose` | `std_msgs/String` | Move to a pose from `POSES_DEG` (e.g. `home`) |
| `/des12/joint_velocity` | `sensor_msgs/JointState` | Joint rates (keyboard teleop); stop after 0.25 s without messages |
| `/des12/sequence/start` | `std_srvs/Trigger` | Run the pose sequence from pose 1 |
| `/des12/sequence/stop` | `std_srvs/Trigger` | Stop and hold the current pose |
| `/des12/sequence/pause` | `std_srvs/SetBool` | Pause (`true`) or resume (`false`) the sequence |
| `/des12/reset` | `std_srvs/Trigger` | Teleport to home and hold |

The newest command wins: any position, named-pose, sequence or (non-zero) velocity command takes over from
whatever the robot was doing.

Joint directions: positive `yaw_joint` turns the head right, positive `pitch_joint` tilts it **down**, positive
`roll_joint` tilts the top of the head to the left.

Named poses (case, spaces, `_`, `:` and `&`/`and` are interchangeable): `home`, `look_right_and_up`,
`look_left_and_down`, `tilt_head_left`, `curious_right_down_tilt_right`.

Timing note: the simulation is not locked to wall-clock time. With the camera stream on it runs slower than real
time (more so with the Kit window open), so motions take longer in wall-clock time than their nominal speeds
suggest. Use `/clock` (`use_sim_time`) when timing matters.

```bash
ros2 topic pub --once /des12/joint_command sensor_msgs/msg/JointState \
  "{name: [yaw_joint, pitch_joint, roll_joint], position: [0.5, -0.3, 0.2]}"
ros2 topic pub --once /des12/named_pose std_msgs/msg/String "{data: tilt_head_left}"
ros2 service call /des12/sequence/start std_srvs/srv/Trigger
ros2 service call /des12/sequence/pause std_srvs/srv/SetBool "{data: true}"
ros2 service call /des12/sequence/stop std_srvs/srv/Trigger
ros2 service call /des12/reset std_srvs/srv/Trigger
```

## Outputs

| Topic | Type | Rate |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` (all 7 joints, gears included) | every physics step (60 Hz) |
| `/clock` | `rosgraph_msgs/Clock` | every physics step (60 Hz) |
| `/des12/eye/image_raw` | `sensor_msgs/Image` (rgb8, 640x480) | 15 Hz (`--camera_rate`) |
| `/des12/eye/camera_info` | `sensor_msgs/CameraInfo` | with each image |

## Keyboard teleop

Flight-sim controls; keep the teleop window focused.

| Keys | Action |
|---|---|
| `W` / `S`, Up / Down | Pitch: nose down / nose up (`I` inverts) |
| `A` / `D`, Left / Right | Yaw: left / right |
| `Q` / `E` | Roll: left / right |
| `+` / `-` | Speed up / down (default 45 deg/s) |
| `Space` / `Esc` | Stop / quit |
