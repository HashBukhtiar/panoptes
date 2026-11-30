# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Simulate the DES1.2 yaw/pitch/roll head and step it through a sequence of predefined joint poses.

The mechanism has three actuated (continuous) joints, chained base -> yaw -> pitch -> roll:

* ``yaw_joint``   - pan of the whole head (axis -Z): positive turns the head to the right
* ``pitch_joint`` - tilt (axis +Y): positive tilts the head down
* ``roll_joint``  - roll about the viewing axis (axis -X): positive tilts the top of the head to the left

Four gear joints (``yaw_servo_gear_joint``, ``yaw_head_gear_joint``, ``pitch_gear_joint``, ``roll_gear_joint``)
mimic those joints in the URDF. They only turn the gear meshes and are left without a drive.

A camera ("eyes") is mounted on the face of ``roll_link_1``, midway between the two eye rings, looking along the
link's +X axis with +Z up. When the Kit visualizer is enabled, a second viewport window named "Robot Eyes" shows
its live view.

With ``--ros2`` the robot is instead controlled over ROS 2 Jazzy (see :mod:`des12_ros` for the interfaces and
``ros2_client/README.md`` for the Docker client). It then starts holding the home pose; the pose sequence can be
started with the ``/des12/sequence/start`` service.

.. code-block:: bash

    # Run the pose sequence once with the Kit visualizer
    uv run python scripts/DES1.2_proj/run_poses.py --viz kit

    # Repeat the pose sequence forever
    uv run python scripts/DES1.2_proj/run_poses.py --viz kit --loop

    # Also save an eye-camera and a scene image at the end of every pose
    uv run python scripts/DES1.2_proj/run_poses.py --viz kit --save_eye_images scripts/DES1.2_proj/eye_images

    # Control the robot over ROS 2 (start the client container first)
    uv run python scripts/DES1.2_proj/run_poses.py --viz kit --ros2

"""

"""Parse the command-line arguments first."""

import argparse
import os

from des12_ros import DEFAULT_ROUTER_ENDPOINT

from isaaclab.app import add_launcher_args, launch_simulation

PROJ_DIR = os.path.dirname(os.path.abspath(__file__))
PACKAGE_NAME = "DES1.2-URDF_description"
PACKAGE_DIR = os.path.join(PROJ_DIR, PACKAGE_NAME)

parser = argparse.ArgumentParser(description="Run the DES1.2 head through a sequence of joint poses.")
parser.add_argument(
    "--urdf", type=str, default=os.path.join(PACKAGE_DIR, "urdf", "DES1.2-URDF.urdf"), help="URDF to spawn."
)
parser.add_argument(
    "--package_path",
    type=str,
    default=PACKAGE_DIR,
    help=f"Folder of the '{PACKAGE_NAME}' ROS package, used to resolve package:// mesh paths in the URDF.",
)
parser.add_argument("--move_time", type=float, default=2.0, help="Seconds to move between two poses.")
parser.add_argument("--hold_time", type=float, default=1.0, help="Seconds to hold each pose once reached.")
parser.add_argument("--loop", action="store_true", help="Repeat the pose sequence instead of stopping at the end.")
parser.add_argument(
    "--save_eye_images",
    type=str,
    default=None,
    help="Directory to save an eye-camera and a scene image at the end of each pose (requires --viz kit).",
)
parser.add_argument("--ros2", action="store_true", help="Control the robot and stream its state over ROS 2.")
parser.add_argument(
    "--ros_router", type=str, default=DEFAULT_ROUTER_ENDPOINT, help="Zenoh router endpoint used with --ros2."
)
parser.add_argument(
    "--max_speed", type=float, default=90.0, help="Max joint speed [deg/s] for ROS position and named-pose moves."
)
parser.add_argument("--camera_width", type=int, default=640, help="Width of the published eye-camera image [px].")
parser.add_argument("--camera_height", type=int, default=480, help="Height of the published eye-camera image [px].")
parser.add_argument("--camera_rate", type=float, default=15.0, help="Rate of the published eye-camera image [Hz].")
add_launcher_args(parser)
args_cli = parser.parse_args()
if args_cli.ros2:
    # the eye-camera image is rendered off-screen for ROS, which needs the camera rendering extensions
    args_cli.enable_cameras = True

"""Rest everything follows."""

import math
import time

import torch
from isaaclab_newton.sim.schemas import NewtonArticulationCfg
from isaaclab_physx.sim.schemas import PhysxArticulationCfg

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.sim import SimulationContext

##
# Poses
##

JOINT_NAMES = ["yaw_joint", "pitch_joint", "roll_joint"]
"""Actuated joints, in the order used by every entry of :data:`POSES_DEG`."""

GEAR_JOINT_NAMES = ["yaw_servo_gear_joint", "yaw_head_gear_joint", "pitch_gear_joint", "roll_gear_joint"]
"""Gear joints that mimic the actuated joints in the URDF. They have no drive."""

# Each pose is (yaw_joint, pitch_joint, roll_joint) in degrees.
# Positive yaw turns right, positive pitch tilts down, positive roll tilts the top of the head to the left.
POSES_DEG: list[tuple[str, tuple[float, float, float]]] = [
    ("home", (0.0, 0.0, 0.0)),
    ("look right & up", (45.0, -20.0, 0.0)),
    ("look left & down", (-45.0, 25.0, 0.0)),
    ("tilt head left", (0.0, 0.0, 30.0)),
    ("curious: right, down, tilt right", (30.0, 10.0, -25.0)),
]

COMMAND_LIMITS_DEG = {"yaw_joint": (-180.0, 180.0), "pitch_joint": (-90.0, 90.0), "roll_joint": (-90.0, 90.0)}
"""Range [deg] that ROS commands (positions, teleop rates) are clamped to.

The URDF joints are ``continuous``, so these are soft limits that keep teleop from winding the head around.
Narrow them to the real mechanism's range once it is known.
"""

##
# Eye camera
##

CAMERA_LINK_NAME = "roll_link_1"
"""Robot link the eye camera is attached to (the head)."""

CAMERA_OFFSET_POS = (0.008, 0.0, 0.0936)
"""Camera position [m] in the ``roll_link_1`` frame.

The two eye rings are centered at y = +/-31.5 mm, z = 93.6 mm, with their front faces at x = 6 mm. The camera sits
midway between them, just in front of the face.
"""

CAMERA_OFFSET_ROT = (0.5, -0.5, -0.5, 0.5)
"""Camera orientation (x, y, z, w) in the link frame.

USD cameras look along their local -Z with +Y up. This rotation makes the camera look along the link's +X axis
with the link's +Z axis pointing up in the image.
"""

CAMERA_HFOV_DEG = 110.0
"""Horizontal field of view of the eye camera [deg]."""

CAMERA_HORIZONTAL_APERTURE = 20.955
"""Horizontal sensor aperture [mm] (Isaac Lab default)."""

EYE_CAMERA_CFG = sim_utils.PinholeCameraCfg(
    focal_length=CAMERA_HORIZONTAL_APERTURE / (2.0 * math.tan(math.radians(CAMERA_HFOV_DEG) / 2.0)),
    horizontal_aperture=CAMERA_HORIZONTAL_APERTURE,
    clipping_range=(0.005, 100.0),
)
"""Optical settings of the eye camera. The focal length is derived from :data:`CAMERA_HFOV_DEG` (~7.34 mm)."""

##
# Robot configuration
##

# disable collisions between links of the robot itself
ARTICULATION_PROPS = [
    PhysxArticulationCfg(enabled_self_collisions=False),
    NewtonArticulationCfg(self_collision_enabled=False),
]

DES12_CFG = ArticulationCfg(
    prim_path="/World/Robot",
    spawn=sim_utils.UrdfFileCfg(
        asset_path=args_cli.urdf,
        fix_base=True,
        merge_fixed_joints=False,
        ros_package_paths=[{"name": PACKAGE_NAME, "path": args_cli.package_path}],
        joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
            target_type="position",
            gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=100.0, damping=10.0),
        ),
        articulation_props=ARTICULATION_PROPS,
    ),
    init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 0.0), joint_pos={".*": 0.0}),
    actuators={
        "head": ImplicitActuatorCfg(
            joint_names_expr=JOINT_NAMES,
            stiffness=100.0,
            damping=10.0,
            joint_effort_limit=100.0,
            joint_velocity_limit=100.0,
        ),
        # The gears are moved by their mimic coupling. A drive of their own would fight the coupling and make the
        # head unstable, so they are left passive.
        "gears": ImplicitActuatorCfg(
            joint_names_expr=GEAR_JOINT_NAMES,
            stiffness=0.0,
            damping=0.0,
            joint_effort_limit=100.0,
            joint_velocity_limit=100.0,
        ),
    },
)

CONTINUOUS_JOINT_LIMIT_DEG = 3600.0
"""Position limit [deg] given to the joints that are ``continuous`` in the URDF.

The physics engine only applies a mimic coupling (the gears) between joints with finite limits. +/-10 turns is
far beyond any pose, so the joints still behave as continuous.
"""


def design_scene() -> Articulation:
    """Spawn ground, light and the robot."""
    cfg = sim_utils.GroundPlaneCfg()
    cfg.func("/World/defaultGroundPlane", cfg)
    cfg = sim_utils.DomeLightCfg(intensity=3000.0, color=(0.75, 0.75, 0.75))
    cfg.func("/World/Light", cfg)
    robot = Articulation(cfg=DES12_CFG)
    limit_continuous_joints()
    return robot


def limit_continuous_joints():
    """Give the robot's unlimited revolute joints finite limits, so that the gear mimic couplings take effect."""
    # pxr must only be imported after the simulator has launched (Kit ships its own USD libraries)
    from pxr import Usd, UsdPhysics

    stage = sim_utils.get_current_stage()
    for prim in Usd.PrimRange(stage.GetPrimAtPath(DES12_CFG.prim_path)):
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        joint = UsdPhysics.RevoluteJoint(prim)
        lower, upper = joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()
        if lower is None or upper is None or not (abs(lower) < 1e6 and abs(upper) < 1e6):
            joint.CreateLowerLimitAttr().Set(-CONTINUOUS_JOINT_LIMIT_DEG)
            joint.CreateUpperLimitAttr().Set(CONTINUOUS_JOINT_LIMIT_DEG)


def spawn_eye_camera() -> str:
    """Create the eye camera as a child of the head link so it moves with the robot.

    Returns:
        The prim path of the spawned camera.
    """
    # pxr must only be imported after the simulator has launched (Kit ships its own USD libraries)
    from pxr import Usd

    stage = sim_utils.get_current_stage()
    root = stage.GetPrimAtPath(DES12_CFG.prim_path)
    link_prim = next(
        (p for p in Usd.PrimRange(root) if p.GetName() == CAMERA_LINK_NAME and p.GetTypeName() != "Mesh"), None
    )
    if link_prim is None:
        raise RuntimeError(f"Could not find link '{CAMERA_LINK_NAME}' under '{DES12_CFG.prim_path}'.")
    camera_path = f"{link_prim.GetPath()}/eye_camera"
    EYE_CAMERA_CFG.func(camera_path, EYE_CAMERA_CFG, translation=CAMERA_OFFSET_POS, orientation=CAMERA_OFFSET_ROT)
    print(f"[INFO]: Eye camera mounted at: {camera_path}")
    return camera_path


def open_eye_viewport(camera_path: str):
    """Open a second viewport window bound to the eye camera. Returns the viewport API, or None without Kit UI."""
    try:
        from omni.kit.viewport.utility import create_viewport_window
    except ImportError:
        print("[INFO]: Kit viewport not available (run with --viz kit to see the eye camera).")
        return None
    window = create_viewport_window("Robot Eyes", width=640, height=480, position_x=50, position_y=50)
    if window is None:
        print("[INFO]: Could not create the 'Robot Eyes' viewport window.")
        return None
    window.viewport_api.camera_path = camera_path
    return window.viewport_api


def save_pose_images(eye_viewport, pose_idx: int):
    """Save the eye-camera and main viewport images, if requested on the command line."""
    if eye_viewport is None or args_cli.save_eye_images is None:
        return
    from omni.kit.viewport.utility import capture_viewport_to_file, get_viewport_from_window_name

    os.makedirs(args_cli.save_eye_images, exist_ok=True)
    name = "_".join(POSES_DEG[pose_idx][0].replace("&", "and").replace(",", " ").replace(":", " ").split())
    for prefix, viewport in (("eye", eye_viewport), ("scene", get_viewport_from_window_name("Viewport"))):
        if viewport is None:
            continue
        file_path = os.path.abspath(os.path.join(args_cli.save_eye_images, f"pose{pose_idx + 1}_{prefix}_{name}.png"))
        capture_viewport_to_file(viewport, file_path)
        print(f"[INFO]: Saved {prefix} image: {file_path}")


##
# Controller
##

VELOCITY_TIMEOUT = 0.25
"""Wall-clock seconds without a ``joint_velocity`` message after which the commanded rates drop to zero.

Wall-clock (not simulation) time, so releasing the keys stops the robot promptly even when the simulation runs
slower than real time.
"""


def _normalize_pose_name(name: str) -> str:
    """Make pose names comparable: lowercase, '&' -> 'and', separators -> single underscore."""
    name = name.lower().replace("&", " and ")
    for sep in ",:-_":
        name = name.replace(sep, " ")
    return "_".join(name.split())


class PoseController:
    """Produces the joint position targets each physics step.

    Modes:

    * ``"sequence"`` - step through :data:`POSES_DEG` (smooth move, then hold).
    * ``"hold"``     - keep the current target.
    * ``"position"`` - move towards a goal (ROS joint command or named pose) at no more than ``--max_speed``.
    * ``"velocity"`` - integrate commanded joint rates (ROS keyboard teleop); rates time out after
      :data:`VELOCITY_TIMEOUT`.
    """

    def __init__(self, robot: Articulation, sim_dt: float, start_mode: str, eye_viewport=None):
        self.robot = robot
        self.dt = sim_dt
        self.eye_viewport = eye_viewport
        self.joint_ids, names = robot.find_joints(JOINT_NAMES, preserve_order=True)
        print(f"[INFO]: Articulation joints: {robot.joint_names}")
        print(f"[INFO]: Commanded joints:    {names}")

        limits = torch.tensor([COMMAND_LIMITS_DEG[n] for n in JOINT_NAMES], device=robot.device).deg2rad()
        self.lower, self.upper = limits[:, 0], limits[:, 1]
        self.poses = torch.tensor([[math.radians(a) for a in angles] for _, angles in POSES_DEG], device=robot.device)
        self.pose_lookup = {_normalize_pose_name(name): i for i, (name, _) in enumerate(POSES_DEG)}

        self.target = robot.data.joint_pos.torch[0, self.joint_ids].clone()
        self.goal = self.target.clone()
        self.velocity = torch.zeros_like(self.target)
        self.max_speed = math.radians(args_cli.max_speed)
        self.move_steps = max(1, int(args_cli.move_time / sim_dt))
        self.hold_steps = max(1, int(args_cli.hold_time / sim_dt))
        self.last_velocity_time = -math.inf
        self.reset_requested = False
        self.paused = False
        self.mode = "hold"
        if start_mode == "sequence":
            self.start_sequence()

    # -- commands (called from the ROS interface on the simulation thread)

    def _axis_index(self, joint_name: str) -> int | None:
        if joint_name in JOINT_NAMES:
            return JOINT_NAMES.index(joint_name)
        if joint_name not in GEAR_JOINT_NAMES:  # the gears follow their joints; ignore them silently
            print(f"[WARN]: Ignoring command for unknown joint '{joint_name}'.")
        return None

    def set_positions(self, positions: dict[str, float]) -> None:
        """Move the named joints to the given positions [rad]."""
        goal = self.target.clone() if self.mode != "position" else self.goal.clone()
        for name, value in positions.items():
            idx = self._axis_index(name)
            if idx is not None:
                goal[idx] = float(value)
        self.goal = goal.clamp(min=self.lower, max=self.upper)
        self.mode = "position"

    def set_named_pose(self, name: str) -> bool:
        """Move to a pose of :data:`POSES_DEG` by name. Returns False if the name is unknown."""
        idx = self.pose_lookup.get(_normalize_pose_name(name))
        if idx is None:
            return False
        print(f"[INFO]: Moving to named pose '{POSES_DEG[idx][0]}'")
        self.goal = self.poses[idx].clone()
        self.mode = "position"
        return True

    def set_velocities(self, velocities: dict[str, float]) -> None:
        """Command joint rates [rad/s]. All-zero commands only matter while already in velocity mode."""
        velocity = torch.zeros_like(self.velocity)
        for name, value in velocities.items():
            idx = self._axis_index(name)
            if idx is not None:
                velocity[idx] = float(value)
        if self.mode != "velocity" and not bool(velocity.any()):
            return
        self.velocity = velocity
        self.last_velocity_time = time.monotonic()
        self.mode = "velocity"

    def start_sequence(self) -> None:
        """(Re)start the pose sequence from the first pose."""
        self.mode = "sequence"
        self.paused = False
        self._begin_pose(0, self.target.clone())

    def stop_sequence(self) -> None:
        """Stop whatever the robot is doing and hold the current target."""
        if self.mode == "sequence":
            print("[INFO]: Pose sequence stopped.")
        self.mode = "hold"

    def pause_sequence(self, pause: bool) -> None:
        """Pause or resume the pose sequence."""
        self.paused = pause
        print(f"[INFO]: Pose sequence {'paused' if pause else 'resumed'}.")

    def request_reset(self) -> None:
        """Teleport the robot to home before the next physics step."""
        self.reset_requested = True

    def pose_names(self) -> list[str]:
        """Names accepted by :meth:`set_named_pose`."""
        return list(self.pose_lookup)

    # -- stepping

    def _begin_pose(self, pose_idx: int, start: torch.Tensor) -> None:
        self.pose_idx = pose_idx
        self.seq_start = start
        self.seq_step = 0
        print(f"[INFO]: Moving to pose {pose_idx + 1}/{len(self.poses)}: '{POSES_DEG[pose_idx][0]}'")

    def _do_reset(self) -> None:
        self.reset_requested = False
        home = self.robot.data.default_joint_pos.torch.clone()
        self.robot.write_joint_position_to_sim_index(position=home)
        self.robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(home))
        self.robot.reset()
        self.target = home[0, self.joint_ids].clone()
        self.goal = self.target.clone()
        self.velocity.zero_()
        self.mode = "hold"
        print("[INFO]: Robot reset to home.")

    def _step_sequence(self) -> None:
        if self.paused:
            return
        goal = self.poses[self.pose_idx]
        if self.seq_step >= self.move_steps + self.hold_steps:
            reached = self.robot.data.joint_pos.torch[0, self.joint_ids]
            err_deg = [round(e, 2) for e in torch.rad2deg((reached - goal).abs()).tolist()]
            print(f"[INFO]: Reached '{POSES_DEG[self.pose_idx][0]}' | abs error [deg]: {err_deg}")
            save_pose_images(self.eye_viewport, self.pose_idx)
            if self.pose_idx + 1 < len(self.poses):
                self._begin_pose(self.pose_idx + 1, goal.clone())
            elif args_cli.loop:
                self._begin_pose(0, goal.clone())
            else:
                print("[INFO]: Pose sequence complete. Holding final pose.")
                self.mode = "hold"
                return
            goal = self.poses[self.pose_idx]
        # smooth (cosine) interpolation from the start pose to the goal, then hold
        alpha = min(self.seq_step / self.move_steps, 1.0)
        alpha = 0.5 - 0.5 * math.cos(math.pi * alpha)
        self.target = self.seq_start + alpha * (goal - self.seq_start)
        self.seq_step += 1

    def step(self) -> tuple[torch.Tensor, torch.Tensor]:
        """Advance the controller by one physics step.

        Returns:
            The joint position targets [rad] and velocity targets [rad/s], in :data:`JOINT_NAMES` order. The
            velocity target is the rate of change of the position target; feeding it to the drive removes the
            tracking lag of a PD drive following a moving target.
        """
        if self.reset_requested:
            self._do_reset()
            return self.target, torch.zeros_like(self.target)
        previous = self.target.clone()
        if self.mode == "sequence":
            self._step_sequence()
        elif self.mode == "position":
            max_delta = self.max_speed * self.dt
            self.target = self.target + (self.goal - self.target).clamp(-max_delta, max_delta)
        elif self.mode == "velocity":
            if time.monotonic() - self.last_velocity_time > VELOCITY_TIMEOUT:
                self.velocity.zero_()
            self.target = (self.target + self.velocity * self.dt).clamp(min=self.lower, max=self.upper)
        return self.target, (self.target - previous) / self.dt


def create_eye_camera_sensor(camera_path: str):
    """Wrap the existing eye-camera prim in a camera sensor so its pixels can be read for ROS.

    Returns:
        The :class:`isaaclab.sensors.Camera` sensor.
    """
    # isaaclab.sensors loads USD (pxr), so it must only be imported after the simulator has launched
    from isaaclab.sensors import Camera, CameraCfg

    cfg = CameraCfg(
        prim_path=camera_path,
        spawn=None,  # the prim already exists (see spawn_eye_camera)
        update_period=1.0 / args_cli.camera_rate,
        width=args_cli.camera_width,
        height=args_cli.camera_height,
        data_types=["rgb"],
    )
    return Camera(cfg=cfg)


##
# Simulation loop
##


def run_simulator(sim: SimulationContext, robot: Articulation, controller: PoseController, ros=None, camera=None):
    """Step the simulation, apply the controller's targets and service ROS (if enabled)."""
    sim_dt = sim.get_physics_dt()
    image_period = 1.0 / args_cli.camera_rate
    next_image_time = 0.0
    step = 0
    while sim.is_running():
        if ros is not None:
            ros.spin_once()
        target, target_velocity = controller.step()
        robot.actuators.target_command.set_position_index(value=target.unsqueeze(0), joint_ids=controller.joint_ids)
        robot.actuators.target_command.set_velocity_index(
            value=target_velocity.unsqueeze(0), joint_ids=controller.joint_ids
        )
        robot.write_data_to_sim()
        sim.step()
        robot.update(sim_dt)
        step += 1
        sim_time = step * sim_dt
        if camera is not None:
            camera.update(sim_dt)
        if ros is None:
            continue

        ros.publish_clock(sim_time)
        ros.publish_joint_states(
            sim_time, robot.data.joint_pos.torch[0].tolist(), robot.data.joint_vel.torch[0].tolist()
        )
        if camera is not None and sim_time >= next_image_time:
            next_image_time = sim_time + image_period
            rgb = camera.data.output["rgb"].torch[0, ..., :3]
            k = camera.data.intrinsic_matrices.torch[0].flatten().tolist()
            ros.publish_image(
                sim_time, rgb.contiguous().cpu().numpy().tobytes(), args_cli.camera_width, args_cli.camera_height, k
            )


def main():
    """Main function."""
    # physics at 60 Hz, rendering (viewports and the eye camera) at 30 Hz
    sim_cfg = sim_utils.SimulationCfg(dt=1.0 / 60.0, render_interval=2, device=args_cli.device)
    with launch_simulation(sim_cfg, args_cli):
        sim = SimulationContext(sim_cfg)
        robot = design_scene()
        camera_path = spawn_eye_camera()
        camera = create_eye_camera_sensor(camera_path) if args_cli.ros2 else None
        sim.reset()
        # the robot is ~25 cm tall, so keep the camera close
        sim.set_camera_view([0.38, 0.32, 0.3], [0.03, 0.05, 0.13])
        eye_viewport = open_eye_viewport(camera_path)
        controller = PoseController(
            robot, sim.get_physics_dt(), start_mode="hold" if args_cli.ros2 else "sequence", eye_viewport=eye_viewport
        )

        ros = None
        if args_cli.ros2:
            from des12_ros import Des12Commands, Des12RosInterface, setup_ros2_environment

            setup_ros2_environment(args_cli.ros_router)
            commands = Des12Commands(
                set_positions=controller.set_positions,
                set_named_pose=controller.set_named_pose,
                set_velocities=controller.set_velocities,
                start_sequence=controller.start_sequence,
                stop_sequence=controller.stop_sequence,
                pause_sequence=controller.pause_sequence,
                request_reset=controller.request_reset,
                pose_names=controller.pose_names,
            )
            ros = Des12RosInterface(commands, robot.joint_names, publish_camera=camera is not None)
            print(f"[INFO]: ROS 2 control enabled (router: {args_cli.ros_router}). Holding home pose.")

        print("[INFO]: Setup complete...")
        try:
            run_simulator(sim, robot, controller, ros, camera)
        finally:
            if ros is not None:
                ros.shutdown()


if __name__ == "__main__":
    main()
