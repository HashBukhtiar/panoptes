#!/usr/bin/env python3
import threading
from collections import deque

import matplotlib.pyplot as plt
import rclpy
from matplotlib.animation import FuncAnimation
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from interfaces.msg import CameraOrientationCommand, JointCommand
from sensor_msgs.msg import JointState

CAMERA_ORIENTATION_COMMAND_AXES = ["yaw", "pitch", "roll"]
JOINT_COMMAND_AXES = ["yaw", "pitch", "roll"]
JOINT_STATE_AXES = ["joint1", "joint2", "joint3"]

MAX_SAMPLES = 5000

PLOT_PERIOD_MS = 50
PLOT_XLIM_S = 25.0

class VisualizerNode(Node):
    def __init__(self):
        super().__init__("visualizer")

        self.lock = threading.Lock() # lock needed since listener_node is modifying lists, plotting thread is reading from them
        self.t0 = self.clock_seconds()

        self.joint_command_times = deque(maxlen=MAX_SAMPLES)
        self.joint_command_positions = [deque(maxlen=MAX_SAMPLES) for _ in JOINT_COMMAND_AXES]

        self.camera_orientation_command_times = deque(maxlen=MAX_SAMPLES)
        self.camera_orientation_command_angles = [deque(maxlen=MAX_SAMPLES) for _ in CAMERA_ORIENTATION_COMMAND_AXES]

        self.joint_state_times = deque(maxlen=MAX_SAMPLES)
        self.joint_state_positions = [deque(maxlen=MAX_SAMPLES) for _ in JOINT_STATE_AXES]

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointCommand, "joint_command", self.on_joint_command, qos)
        self.create_subscription(CameraOrientationCommand, "camera_orientation_command", self.on_camera_orientation_command, qos)
        self.create_subscription(JointState, "joint_state", self.on_joint_state, qos)

    def clock_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed(self):
        return self.clock_seconds() - self.t0

    def on_joint_command(self, msg):
        with self.lock:
            self.joint_command_times.append(self.elapsed()) # when command was received
            for axis_positions, position in zip(self.joint_command_positions, msg.position):
                axis_positions.append(position) # what command was received (per axis)

    def on_camera_orientation_command(self, msg):
        with self.lock:
            self.camera_orientation_command_times.append(self.elapsed()) # when command was received
            for axis_angles, angle in zip(self.camera_orientation_command_angles, (msg.yaw, msg.pitch, msg.roll)):
                axis_angles.append(angle) # what command was received (per axis)

    def on_joint_state(self, msg):
        with self.lock:
            self.joint_state_times.append(self.elapsed()) # when state was received
            for axis_positions, position in zip(self.joint_state_positions, msg.position):
                axis_positions.append(position) # measured position (per axis)

    def joint_command_snapshot(self):
        with self.lock:
            return list(self.joint_command_times), [list(p) for p in self.joint_command_positions]

    def camera_orientation_command_snapshot(self):
        with self.lock:
            return list(self.camera_orientation_command_times), [list(a) for a in self.camera_orientation_command_angles]

    def joint_state_snapshot(self):
        with self.lock:
            return list(self.joint_state_times), [list(p) for p in self.joint_state_positions]

def main():
    rclpy.init()
    listener_node = VisualizerNode()
    threading.Thread(target=rclpy.spin, args=(listener_node,), daemon=True).start()

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8), sharex=True)

    # Subplot 1: joint_command vs camera_orientation_command
    ax1.set_title("joint_command (solid) vs camera_orientation_command (dashed)")
    ax1.set_ylabel("angle (rad)")
    joint_command_lines = [
        ax1.plot([], [], label=f"{axis} (joint_command)")[0] for axis in JOINT_COMMAND_AXES
    ]
    camera_orientation_command_lines = [
        ax1.step([], [], color=joint_command_line.get_color(), linestyle="--",
                 label=f"{axis} (camera_orientation_command)")[0]
        for axis, joint_command_line in zip(CAMERA_ORIENTATION_COMMAND_AXES, joint_command_lines)
    ]

    # Subplot 2: joint_command vs joint_state
    ax2.set_title("joint_command (solid) vs joint_state (dashed)")
    ax2.set_xlabel("time (s)")
    ax2.set_ylabel("angle (rad)")
    joint_command_state_lines = [
        ax2.plot([], [], label=f"{axis} (joint_command)")[0] for axis in JOINT_COMMAND_AXES
    ]
    joint_state_lines = [
        ax2.step([], [], color=joint_command_line.get_color(), linestyle="--",
                label=f"{axis} (joint_state)")[0]
        for axis, joint_command_line in zip(JOINT_STATE_AXES, joint_command_state_lines)
    ]

    def update(_):
        joint_command_times, joint_command_positions = listener_node.joint_command_snapshot()
        for line, axis_positions in zip(joint_command_lines, joint_command_positions):
            line.set_data(joint_command_times, axis_positions)

        camera_orientation_command_times, camera_orientation_command_angles = listener_node.camera_orientation_command_snapshot()
        for line, axis_angles in zip(camera_orientation_command_lines, camera_orientation_command_angles):
            line.set_data(camera_orientation_command_times, axis_angles)

        for line, axis_positions in zip(joint_command_state_lines, joint_command_positions):
            line.set_data(joint_command_times, axis_positions)

        joint_state_times, joint_state_positions = listener_node.joint_state_snapshot()
        for line, axis_positions in zip(joint_state_lines, joint_state_positions):
            line.set_data(joint_state_times, axis_positions)

        now = listener_node.elapsed()
        for ax in (ax1, ax2):
            ax.set_xlim(now - PLOT_XLIM_S, now)
            ax.relim()
            ax.autoscale_view(scalex=False, scaley=True)

    anim = FuncAnimation(fig, update, interval=PLOT_PERIOD_MS, cache_frame_data=False)

    plt.tight_layout()

    try:
        plt.show()
    finally:
        print("Shutting down visualizer.py's ROS2 listener_node...")
        rclpy.shutdown()


if __name__ == "__main__":
    main()
