#!/usr/bin/env python3
import threading
from collections import deque

import matplotlib.pyplot as plt
import rclpy
from matplotlib.animation import FuncAnimation
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from interfaces.msg import CameraOrientationCommand, JointCommand

JOINT_COMMAND_AXES = ["yaw", "pitch", "roll"]
CAMERA_ORIENTATION_COMMAND_AXES = ["yaw", "pitch", "roll"]
MAX_SAMPLES = 2000

PLOT_PERIOD_MS = 50
PLOT_XLIM_S = 10.0
PLOT_DURATION_S = 20.0

class VisualizerNode(Node):
    def __init__(self):
        super().__init__("visualizer")

        self.lock = threading.Lock() # lock needed since listener_node is modifying lists, plotting thread is reading from them
        self.t0 = self.clock_seconds()

        self.joint_command_times = deque(maxlen=MAX_SAMPLES)
        self.joint_command_positions = [deque(maxlen=MAX_SAMPLES) for _ in JOINT_COMMAND_AXES]

        self.camera_orientation_command_times = deque(maxlen=MAX_SAMPLES)
        self.camera_orientation_command_angles = [deque(maxlen=MAX_SAMPLES) for _ in CAMERA_ORIENTATION_COMMAND_AXES]

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointCommand, "joint_command", self.on_joint_command, qos)
        self.create_subscription(
            CameraOrientationCommand, "camera_orientation_command", self.on_camera_orientation_command, qos
        )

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

    def joint_command_snapshot(self):
        with self.lock:
            return list(self.joint_command_times), [list(p) for p in self.joint_command_positions]

    def camera_orientation_command_snapshot(self):
        with self.lock:
            return list(self.camera_orientation_command_times), [list(a) for a in self.camera_orientation_command_angles]

def main():
    rclpy.init()
    listener_node = VisualizerNode()
    threading.Thread(target=rclpy.spin, args=(listener_node,), daemon=True).start()

    fig, ax = plt.subplots(figsize=(10, 5))
    ax.set_title("joint_command (solid) vs camera_orientation_command (dashed)")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("angle (rad)")
    joint_command_lines = [ax.plot([], [], label=f"{axis} (joint_command)")[0] for axis in JOINT_COMMAND_AXES]
    camera_orientation_command_lines = [
        ax.plot([], [], color=joint_command_line.get_color(), linestyle="--",
                label=f"{axis} (camera_orientation_command)")[0]
        for axis, joint_command_line in zip(CAMERA_ORIENTATION_COMMAND_AXES, joint_command_lines)
    ]
    ax.legend(loc="upper right")

    def update(_):
        joint_command_times, joint_command_positions = listener_node.joint_command_snapshot()
        for line, axis_positions in zip(joint_command_lines, joint_command_positions):
            line.set_data(joint_command_times, axis_positions)

        camera_orientation_command_times, camera_orientation_command_angles = listener_node.camera_orientation_command_snapshot()
        for line, axis_angles in zip(camera_orientation_command_lines, camera_orientation_command_angles):
            line.set_data(camera_orientation_command_times, axis_angles)

        now = listener_node.elapsed()
        ax.set_xlim(now - PLOT_XLIM_S, now)
        ax.relim()
        ax.autoscale_view(scalex=False, scaley=True)

    def stop_animation():
        if listener_node.elapsed() >= PLOT_DURATION_S:
            anim.event_source.stop()
            timer.stop()
            return False
        return True

    anim = FuncAnimation(fig, update, interval=PLOT_PERIOD_MS, cache_frame_data=False)

    timer = fig.canvas.new_timer(interval=100)
    timer.add_callback(stop_animation)
    timer.start()

    try:
        plt.show()
    finally:
        print("Shutting down visualizer.py's ROS2 listener_node...")
        rclpy.shutdown()

if __name__ == "__main__":
    main()