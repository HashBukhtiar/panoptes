#!/usr/bin/env python3
import threading
from collections import deque

import matplotlib.pyplot as plt
import rclpy
from matplotlib.animation import FuncAnimation
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from interfaces.msg import JointCommand

AXES = ["yaw", "pitch", "roll"]
WINDOW_S = 10.0
MAX_SAMPLES = 2000
PLOT_PERIOD_MS = 50

DURATION_S = 15.0

class VisualizerNode(Node):
    def __init__(self):
        super().__init__("visualizer")

        self.lock = threading.Lock()
        self.t0 = self.clock_seconds()
        self.times = deque(maxlen=MAX_SAMPLES)
        self.positions = [deque(maxlen=MAX_SAMPLES) for _ in AXES]

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointCommand, "joint_command", self.on_command, qos)

    def clock_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed(self):
        return self.clock_seconds() - self.t0

    def on_command(self, msg):
        with self.lock:
            self.times.append(self.elapsed())
            for axis_positions, position in zip(self.positions, msg.position):
                axis_positions.append(position)

    def snapshot(self):
        with self.lock:
            return list(self.times), [list(p) for p in self.positions]

def main():
    rclpy.init()
    node = VisualizerNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    fig, ax = plt.subplots(figsize=(10, 5))
    ax.set_title("joint_command (position)")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("angle (rad)")
    lines = [ax.plot([], [], label=axis)[0] for axis in AXES]
    ax.legend(loc="upper right")

    def update(_):
        times, positions = node.snapshot()
        for line, axis_positions in zip(lines, positions):
            line.set_data(times, axis_positions)

        now = node.elapsed()
        ax.set_xlim(now - WINDOW_S, now)
        ax.relim()
        ax.autoscale_view(scalex=False, scaley=True)

    def stop_animation():
        if node.elapsed() >= DURATION_S:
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
        print("Shutting down visualizer.py's ROS2 node...")
        rclpy.shutdown()

if __name__ == "__main__":
    main()