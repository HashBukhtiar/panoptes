# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""ROS 2 (Jazzy) interface for the TWIST2 simulation in :mod:`run_poses`.

The node runs inside the simulation process and is serviced once per physics step from the simulation loop
(:meth:`Twist2RosInterface.spin_once`), so all callbacks run on the simulation thread.

It uses the ROS 2 Jazzy libraries bundled with Isaac Sim and the Zenoh middleware (``rmw_zenoh_cpp``). The sim
connects as a Zenoh *client* to a router (by default the one in the ``ros2_client`` Docker container, published on
``tcp/127.0.0.1:7447``), so no DDS discovery has to cross the Docker network boundary.

Interfaces (all angles in radians, rates in rad/s):

Inputs
    * ``/twist2/joint_command``    (sensor_msgs/JointState)  position targets by joint name
    * ``/twist2/named_pose``       (std_msgs/String)         move to a pose from ``POSES_DEG`` by name
    * ``/twist2/joint_velocity``   (sensor_msgs/JointState)  joint rates by name (keyboard teleop)
    * ``/twist2/sequence/start``   (std_srvs/Trigger)        run the built-in pose sequence from pose 1
    * ``/twist2/sequence/stop``    (std_srvs/Trigger)        stop the sequence and hold the current pose
    * ``/twist2/sequence/pause``   (std_srvs/SetBool)        pause (true) / resume (false) the sequence
    * ``/twist2/reset``            (std_srvs/Trigger)        teleport the robot to home and hold

Outputs
    * ``/joint_states``            (sensor_msgs/JointState)  joint positions and velocities
    * ``/clock``                   (rosgraph_msgs/Clock)     simulation time
    * ``/twist2/eye/image_raw``    (sensor_msgs/Image)       eye camera, rgb8
    * ``/twist2/eye/camera_info``  (sensor_msgs/CameraInfo)  eye camera intrinsics
"""

from __future__ import annotations

import os
import sys
from collections.abc import Callable
from dataclasses import dataclass

DEFAULT_ROUTER_ENDPOINT = "tcp/127.0.0.1:7447"
"""Zenoh router the simulation connects to (the Docker client container publishes this port)."""


def setup_ros2_environment(router_endpoint: str = DEFAULT_ROUTER_ENDPOINT) -> None:
    """Make the ROS 2 Jazzy libraries bundled with Isaac Sim importable and select the Zenoh middleware.

    Must be called after the simulator has launched and before :mod:`rclpy` is imported.

    Args:
        router_endpoint: Zenoh endpoint of the router to connect to.
    """
    import isaacsim

    jazzy_dir = os.path.join(os.path.dirname(isaacsim.__file__), "exts", "isaacsim.ros2.core", "jazzy")
    if not os.path.isdir(jazzy_dir):
        raise RuntimeError(f"Bundled ROS 2 Jazzy libraries not found at: {jazzy_dir}")
    lib_dir = os.path.join(jazzy_dir, "lib")
    # native libraries (rcl, rmw implementations, message type support)
    os.environ["PATH"] = lib_dir + os.pathsep + os.environ.get("PATH", "")
    if hasattr(os, "add_dll_directory"):
        os.add_dll_directory(lib_dir)
    # python packages: appended, so the bundled numpy does not shadow the one of the environment
    rclpy_dir = os.path.join(jazzy_dir, "rclpy")
    if rclpy_dir not in sys.path:
        sys.path.append(rclpy_dir)
    os.environ["ROS_DISTRO"] = "jazzy"
    os.environ["AMENT_PREFIX_PATH"] = jazzy_dir
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_zenoh_cpp")
    # connect as a client: all traffic goes through the router, so it works across the Docker NAT
    os.environ.setdefault("ZENOH_CONFIG_OVERRIDE", f'mode="client";connect/endpoints=["{router_endpoint}"]')


@dataclass
class Twist2Commands:
    """Callbacks the ROS interface uses to hand commands to the simulation controller."""

    set_positions: Callable[[dict[str, float]], None]
    set_named_pose: Callable[[str], bool]
    set_velocities: Callable[[dict[str, float]], None]
    start_sequence: Callable[[], None]
    stop_sequence: Callable[[], None]
    pause_sequence: Callable[[bool], None]
    request_reset: Callable[[], None]
    pose_names: Callable[[], list[str]]


class Twist2RosInterface:
    """ROS 2 node exposing the TWIST2 simulation. See the module docstring for the interfaces."""

    def __init__(self, commands: Twist2Commands, joint_names: list[str], publish_camera: bool = True):
        """Create the node, its publishers, subscriptions and services.

        Args:
            commands: Callbacks into the simulation controller.
            joint_names: Names of all articulation joints, in articulation order (used for ``/joint_states``).
            publish_camera: Whether to create the eye-camera publishers.
        """
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import CameraInfo, Image, JointState
        from std_msgs.msg import String
        from std_srvs.srv import SetBool, Trigger

        self._JointState = JointState
        self._Clock = Clock
        self._Image = Image
        self._CameraInfo = CameraInfo

        try:
            rclpy.init()
        except Exception as e:
            raise RuntimeError(
                "Could not start ROS 2. Is the Zenoh router running? Start the client container first:\n"
                "    docker compose -f scripts/proj/ros2_client/docker-compose.yml up -d\n"
                f"Original error: {e}"
            ) from e
        self._rclpy = rclpy
        self._cmd = commands
        self._joint_names = list(joint_names)
        self.node = rclpy.create_node("twist2_sim")
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        log = self.node.get_logger()

        # -- inputs
        self.node.create_subscription(JointState, "/twist2/joint_command", self._on_joint_command, 10)
        self.node.create_subscription(String, "/twist2/named_pose", self._on_named_pose, 10)
        self.node.create_subscription(JointState, "/twist2/joint_velocity", self._on_joint_velocity, 10)
        self.node.create_service(Trigger, "/twist2/sequence/start", self._on_sequence_start)
        self.node.create_service(Trigger, "/twist2/sequence/stop", self._on_sequence_stop)
        self.node.create_service(SetBool, "/twist2/sequence/pause", self._on_sequence_pause)
        self.node.create_service(Trigger, "/twist2/reset", self._on_reset)

        # -- outputs
        self._joint_state_pub = self.node.create_publisher(JointState, "/joint_states", 10)
        self._clock_pub = self.node.create_publisher(Clock, "/clock", 10)
        self._image_pub = None
        self._camera_info_pub = None
        if publish_camera:
            # keep only the newest frame so a slow subscriber never backs up the simulation
            image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
            self._image_pub = self.node.create_publisher(Image, "/twist2/eye/image_raw", image_qos)
            self._camera_info_pub = self.node.create_publisher(CameraInfo, "/twist2/eye/camera_info", image_qos)

        log.info(f"TWIST2 ROS 2 interface up (rmw: {rclpy.get_rmw_implementation_identifier()})")

    # -- servicing

    def spin_once(self, max_callbacks: int = 4) -> None:
        """Process pending ROS callbacks without blocking. Call once per simulation step.

        Each call costs ~0.2 ms, so only a few are made per step; at 60 Hz that still handles ~240 callbacks/s.
        """
        for _ in range(max_callbacks):
            self._executor.spin_once(timeout_sec=0.0)

    def shutdown(self) -> None:
        """Destroy the node and shut down ROS 2."""
        self._executor.remove_node(self.node)
        self.node.destroy_node()
        if self._rclpy.ok():
            self._rclpy.shutdown()

    # -- input callbacks

    def _on_joint_command(self, msg) -> None:
        if len(msg.position) != len(msg.name):
            self.node.get_logger().warn("joint_command: 'name' and 'position' must have the same length.")
            return
        self._cmd.set_positions(dict(zip(msg.name, msg.position)))

    def _on_named_pose(self, msg) -> None:
        if not self._cmd.set_named_pose(msg.data):
            self.node.get_logger().warn(f"Unknown pose '{msg.data}'. Known poses: {self._cmd.pose_names()}")

    def _on_joint_velocity(self, msg) -> None:
        if len(msg.velocity) != len(msg.name):
            self.node.get_logger().warn("joint_velocity: 'name' and 'velocity' must have the same length.")
            return
        self._cmd.set_velocities(dict(zip(msg.name, msg.velocity)))

    def _on_sequence_start(self, request, response):
        self._cmd.start_sequence()
        response.success, response.message = True, "pose sequence started"
        return response

    def _on_sequence_stop(self, request, response):
        self._cmd.stop_sequence()
        response.success, response.message = True, "pose sequence stopped, holding current pose"
        return response

    def _on_sequence_pause(self, request, response):
        self._cmd.pause_sequence(bool(request.data))
        response.success = True
        response.message = "pose sequence paused" if request.data else "pose sequence resumed"
        return response

    def _on_reset(self, request, response):
        self._cmd.request_reset()
        response.success, response.message = True, "robot reset to home"
        return response

    # -- outputs

    def _stamp(self, sim_time: float):
        from builtin_interfaces.msg import Time

        sec = int(sim_time)
        return Time(sec=sec, nanosec=int(round((sim_time - sec) * 1e9)) % 1_000_000_000)

    def publish_clock(self, sim_time: float) -> None:
        """Publish the simulation time on ``/clock``."""
        msg = self._Clock()
        msg.clock = self._stamp(sim_time)
        self._clock_pub.publish(msg)

    def publish_joint_states(self, sim_time: float, positions: list[float], velocities: list[float]) -> None:
        """Publish all joint positions [rad] and velocities [rad/s] on ``/joint_states``."""
        msg = self._JointState()
        msg.header.stamp = self._stamp(sim_time)
        msg.name = self._joint_names
        msg.position = [float(p) for p in positions]
        msg.velocity = [float(v) for v in velocities]
        self._joint_state_pub.publish(msg)

    def publish_image(self, sim_time: float, rgb: bytes, width: int, height: int, k: list[float]) -> None:
        """Publish one eye-camera frame and its camera info.

        Args:
            sim_time: Simulation time of the frame [s].
            rgb: Row-major ``height x width x 3`` uint8 RGB pixels.
            width: Image width [px].
            height: Image height [px].
            k: Row-major 3x3 intrinsic matrix.
        """
        if self._image_pub is None:
            return
        stamp = self._stamp(sim_time)
        frame_id = "eye_camera_optical_frame"

        img = self._Image()
        img.header.stamp = stamp
        img.header.frame_id = frame_id
        img.height, img.width = height, width
        img.encoding = "rgb8"
        img.is_bigendian = 0
        img.step = width * 3
        img.data = rgb
        self._image_pub.publish(img)

        info = self._CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = frame_id
        info.height, info.width = height, width
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        info.k = [float(v) for v in k]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [k[0], k[1], k[2], 0.0, k[3], k[4], k[5], 0.0, k[6], k[7], k[8], 0.0]
        self._camera_info_pub.publish(info)
