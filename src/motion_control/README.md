# motion_control

ROS 2 node responsible for converting camera orientation commands into joint commands. It subscribes to `camera_orientation_command` and `joint_state`, uses inverse kinematics to determine target joint angles, and generates rate-limited joint commands to move toward those targets.

## 1. Build and Run

### Build

```bash
source scripts/setup.sh [ros_distro]
source scripts/build.sh [package_name] [--demo]
```

`setup.sh` sources the selected ROS 2 distribution. `build.sh` builds the whole workspace by default, or builds the named package and its dependencies with `package_name`; pass `--demo` to enable `BUILD_DEMO`. For example:

```bash
source scripts/setup.sh lyrical
source scripts/build.sh motion_control
```

The build script sources `install/setup.bash` automatically after a successful build.

### Run

```bash
ros2 run motion_control motion_control_node
```

Parameters can optionally be specified:

```bash
ros2 run motion_control motion_control_node --ros-args \
    -p loop_rate_hz:=100.0 \
    -p max_speed_rad_s:=0.5
```


## 2. ROS Interface

The node communicates through three ROS 2 topics.

| Topic | Direction | Message type | Purpose |
|---|---|---|---|
| `camera_orientation_command` | Subscribe | `interfaces/msg/CameraOrientationCommand` | Receives desired camera orientation. |
| `joint_state` | Subscribe | `sensor_msgs/msg/JointState` | Receives current joint positions for initialization. |
| `joint_command` | Publish | `interfaces/msg/JointCommand` | Publishes rate-limited joint positions. |

All three topics currently use best-effort reliability with a queue depth of 1. This prioritizes receiving the latest command or state rather than processing outdated messages.

Orientation commands follow the ROS REP-103 right-handed coordinate convention:

- X: Forward
- Y: Left
- Z: Up

Rotations follow the right-hand rule:

- Yaw: Rotation about +Z (CCW = positive).
- Pitch: Rotation about +Y (CCW = positive).
- Roll: Rotation about +X (CCW = positive).

All angular values must be supplied in radians.

## 3. Processing Pipeline

The node follows this sequence:

1. **Receive orientation:** Subscribe to `camera_orientation_command`.
2. **Calculate joint targets:** Pass the requested `(yaw, pitch, roll)` to `kinematics::inverse_kinematics()`.
3. **Store target:** If inverse kinematics succeeds, store the resulting joint angles and the command's timestamp as the new target.
4. **Initialize trajectory:** On the first received `joint_state`, initialize the commanded joint positions using the measured joint positions. This ensures that trajectory generation starts from the robot's current position.
5. **Generate trajectory:** At each update, move the commanded joint positions toward the target, subject to the maximum velocity constraint.
6. **Publish:** Publish the updated joint positions to `joint_command`.

## 4. Trajectory Generation and Velocity Limiting

The node uses a rate-limited trajectory generator to move commanded joint positions toward their targets without exceeding the configured maximum velocity.

### 4.1 Maximum Allowed Step

Let:
- `q_i`: Current commanded position of joint `i`.
- `q_i*`: Target position of joint `i`.
- `v_max`: Maximum allowed joint speed (rad/s).
- `dt`: Time elapsed since the previous trajectory update (s).

The maximum allowed movement per joint per update is:

    dq_max = v_max * dt

### 4.2 Position Update

First, calculate the largest position error across all joints:

    e_max = max_i |q_i* - q_i|

Then calculate a shared scaling factor:

    alpha = min(1, dq_max / e_max)

If all joints have reached their targets (`e_max = 0`), no update is needed.

The next commanded positions are:

    q_i_next = q_i + alpha * (q_i* - q_i)

This makes sure that no joint exceeds the maximum allowed movement while keeping synchronized progress toward the targets.

For example, given current positions `[0, 0]`, target positions `[1.0, 0.5]`, and a maximum step of `0.25 rad`:

    e_max = 1.0
    alpha = 0.25 / 1.0 = 0.25
    q_next = [0.25, 0.125]

This update is repeated until the target is reached.

**Note:** The current approach limits velocity but does not explicitly constrain acceleration or jerk.

## 5. Tests

GTest unit tests are located in `test/`.

Run the tests:

```bash
./scripts/test.sh [package_name]
```

`test.sh` runs tests for the whole workspace by default, or only the selected package when `package_name` is supplied.

## 6. Demo

The optional demo executables in `demo/` provide synthetic operator and actuator nodes for end-to-end testing. They are not built by default.

Build the package with the demo using the project script:

```bash
source scripts/setup.sh lyrical
source scripts/build.sh motion_control --demo
```

Run the motion control node and the two demo nodes in separate terminals:

```bash
ros2 run motion_control motion_control_node
ros2 run motion_control dummy_operator --ros-args -p version:=<valid, invalid, old>
ros2 run motion_control dummy_actuator --ros-args -p version:=<valid, invalid, old>
```

`dummy_operator` publishes continuously changing absolute camera orientation commands on `camera_orientation_command`. `dummy_actuator` subscribes to `joint_command` and publishes the resulting positions as `joint_state`.

The `version` parameter controls the test scenario:

- `valid`: Publishes valid commands and joint states.
- `invalid`: Temporarily publishes a `NaN` command or joint-state value to test input validation.
- `old`: Publishes commands or joint states with timestamps one second in the past to test stale-data handling.

Finally, `demo/visualizer.py` subscribes to `joint_command` and plots the yaw, pitch, and roll positions over a rolling 10-second window. The plot runs for 15 seconds.

After building and sourcing the workspace, run the visualizer in a separate terminal:

```bash
cd src/motion_control/demo/
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python3 visualizer.py
```
