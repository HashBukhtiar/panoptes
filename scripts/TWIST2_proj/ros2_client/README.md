# TWIST2 ROS 2 client (Docker, Jazzy)

The simulation (`scripts/proj/run_poses.py --ros2`) runs a ROS 2 node inside Isaac Lab, using the ROS 2 Jazzy
libraries bundled with Isaac Sim and the Zenoh middleware (`rmw_zenoh_cpp`). This container runs the Zenoh router
the sim connects to (`localhost:7447`), plus a keyboard teleop and a camera viewer. All ROS traffic goes through
the router, so no DDS discovery has to cross the Docker network.

```
Windows host                                        Docker container "twist2-ros"
+----------------------------------+   TCP 7447    +-------------------------------+
| run_poses.py --ros2              | <-----------> | rmw_zenohd (Zenoh router)     |
|   node "twist2_sim" (Zenoh client)|              | twist2-teleop (keyboard)      |
+----------------------------------+               | twist2-camera (rqt_image_view)|
                                                   | ros2 CLI                      |
                                                   +-------------------------------+
```

## Quick start (PowerShell)

`scripts/proj/start_twist2.ps1` does all of the steps below: it starts Docker Desktop if needed, starts the container,
launches the simulation (in its own console window), waits for its ROS 2 node and opens the camera viewer and teleop.

```powershell
.\scripts\proj\start_twist2.ps1                 # everything, with the Isaac Sim window
.\scripts\proj\start_twist2.ps1 -Headless       # no Isaac Sim window (faster); watch through the camera viewer
.\scripts\proj\start_twist2.ps1 -Stop           # stop the simulation, the windows and the container
```

Other switches: `-NoCamera`, `-NoTeleop`, `-Rebuild` (rebuild the image), `-SimArgs '--asset','usd'`
(extra `run_poses.py` arguments). Starting again stops a simulation that is still running first, since two
simulations would fight over the same ROS 2 topics.

## Start manually

Run these from the repository root.

```bash
# 1. Start the client container (builds the image the first time)
docker compose -f scripts/proj/ros2_client/docker-compose.yml up -d --build

# 2. Start the simulation with ROS 2 control
uv run python scripts/proj/run_poses.py --viz kit --ros2

# 3. Keyboard teleop and camera viewer (each opens a window through WSLg)
docker exec -it twist2-ros twist2-teleop
docker exec -it twist2-ros twist2-camera

# Stop the container when done
docker compose -f scripts/proj/ros2_client/docker-compose.yml down
```

Start the container before the simulation: the sim exits with an error if it cannot reach the router.

For a ROS 2 shell, run `docker exec -it twist2-ros bash`. The examples below assume such a shell.

## Inputs

Angles are in radians and rates in rad/s. Only `yaw_joint` and `pitch_joint` are commanded;
`yaw_pinion_joint` follows `yaw_joint` on its own and is ignored in commands.

| Topic / service | Type | Effect |
|---|---|---|
| `/twist2/joint_command` | `sensor_msgs/JointState` | Move to positions (by joint name), at up to `--max_speed` |
| `/twist2/named_pose` | `std_msgs/String` | Move to a pose from `POSES_DEG` (e.g. `home`) |
| `/twist2/joint_velocity` | `sensor_msgs/JointState` | Joint rates (keyboard teleop); stop after 0.25 s without messages |
| `/twist2/sequence/start` | `std_srvs/Trigger` | Run the pose sequence from pose 1 |
| `/twist2/sequence/stop` | `std_srvs/Trigger` | Stop and hold the current pose |
| `/twist2/sequence/pause` | `std_srvs/SetBool` | Pause (`true`) or resume (`false`) the sequence |
| `/twist2/reset` | `std_srvs/Trigger` | Teleport to home and hold |

The newest command wins: any position, named-pose, sequence or (non-zero) velocity command takes over from
whatever the robot was doing.

Positive `yaw_joint` turns the camera right; positive `pitch_joint` tilts it up.

Named poses (case, spaces, `_` and `&`/`and` are interchangeable): `home`, `look_right_and_up`,
`look_left_and_down`, `far_right_steep_down`, `center_slightly_up`.

Timing note: the simulation is not locked to wall-clock time. With the camera stream on, it runs at roughly
0.6x real time headless (less with the Kit window open), so motions take longer in wall-clock time than their
nominal speeds suggest. Use `/clock` (`use_sim_time`) when timing matters.

```bash
ros2 topic pub --once /twist2/joint_command sensor_msgs/msg/JointState \
  "{name: [yaw_joint, pitch_joint], position: [0.5, -0.3]}"
ros2 topic pub --once /twist2/named_pose std_msgs/msg/String "{data: home}"
ros2 service call /twist2/sequence/start std_srvs/srv/Trigger
ros2 service call /twist2/sequence/pause std_srvs/srv/SetBool "{data: true}"
ros2 service call /twist2/sequence/stop std_srvs/srv/Trigger
ros2 service call /twist2/reset std_srvs/srv/Trigger
```

## Outputs

| Topic | Type | Rate |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | every physics step (60 Hz) |
| `/clock` | `rosgraph_msgs/Clock` | every physics step (60 Hz) |
| `/twist2/eye/image_raw` | `sensor_msgs/Image` (rgb8, 640x480) | 15 Hz (`--camera_rate`) |
| `/twist2/eye/camera_info` | `sensor_msgs/CameraInfo` | with each image |

## Keyboard teleop

Flight-sim controls; keep the teleop window focused.

| Keys | Action |
|---|---|
| `W` / `S`, Up / Down | Pitch: nose down / nose up (`I` inverts) |
| `A` / `D`, Left / Right | Yaw: left / right |
| `Q` / `E` | Roll: TWIST2 has no roll joint, so these only show a notice |
| `+` / `-` | Speed up / down (default 45 deg/s) |
| `Space` / `Esc` | Stop / quit |
