# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Flight-sim style keyboard teleop for the TWIST2 simulation.

Opens a small window; while it has focus, held keys drive the robot's joint rates, published as
``sensor_msgs/JointState`` velocities on ``/twist2/joint_velocity``:

* ``W`` / ``S`` (or Up / Down)    - pitch: nose down / nose up (flight-sim convention, ``I`` inverts)
* ``A`` / ``D`` (or Left / Right) - yaw: left / right
* ``Q`` / ``E``                   - roll: TWIST2 has no roll joint, so these only show a notice
* ``+`` / ``-``                   - increase / decrease speed
* ``Space``                       - stop, ``Esc`` - quit

Messages are only sent while a key is held (plus one zero message on release), so an idle teleop never
interrupts other commands such as the pose sequence.
"""

import argparse
import math
import tkinter as tk

import rclpy
from sensor_msgs.msg import JointState

PUBLISH_HZ = 30.0
RELEASE_DEBOUNCE_MS = 60  # X11 key auto-repeat sends release/press pairs; ignore releases followed by a press

YAW_JOINT = "yaw_joint"
PITCH_JOINT = "pitch_joint"
YAW_RIGHT_SIGN = 1.0
"""Sign of the yaw_joint rate that turns the robot to the right (its URDF axis is -Z)."""
PITCH_UP_SIGN = 1.0
"""Sign of the pitch_joint rate that tilts the camera up (its URDF axis is -Y)."""

KEY_AXES = {
    # key: (axis, direction)  direction is +1 for "right" / "nose up"
    "a": ("yaw", -1.0),
    "left": ("yaw", -1.0),
    "d": ("yaw", 1.0),
    "right": ("yaw", 1.0),
    "w": ("pitch", -1.0),  # stick forward: nose down
    "up": ("pitch", -1.0),
    "s": ("pitch", 1.0),  # stick back: nose up
    "down": ("pitch", 1.0),
    "q": ("roll", -1.0),
    "e": ("roll", 1.0),
}


class Teleop:
    def __init__(self, root: tk.Tk, speed_deg: float):
        rclpy.init()
        self.node = rclpy.create_node("twist2_teleop")
        self.pub = self.node.create_publisher(JointState, "/twist2/joint_velocity", 10)
        self.root = root
        self.speed_deg = speed_deg
        self.invert_pitch = False
        self.held: set[str] = set()
        self.pending_release: dict[str, str] = {}
        self.was_moving = False

        root.title("TWIST2 teleop")
        help_text = (
            "W/S or Up/Down : pitch (nose down / up)\n"
            "A/D or Left/Right : yaw (left / right)\n"
            "Q/E : roll (not available on TWIST2)\n"
            "+/- : speed     I : invert pitch\n"
            "Space : stop     Esc : quit\n\n"
            "Keep this window focused while driving."
        )
        tk.Label(root, text=help_text, justify="left", font=("monospace", 11), padx=12, pady=8).pack()
        self.status = tk.StringVar()
        tk.Label(root, textvariable=self.status, font=("monospace", 11, "bold"), padx=12, pady=8).pack()
        self.notice = tk.StringVar()
        tk.Label(root, textvariable=self.notice, fg="#b05000", padx=12).pack()

        root.bind("<KeyPress>", self.on_press)
        root.bind("<KeyRelease>", self.on_release)
        root.protocol("WM_DELETE_WINDOW", self.quit)
        self.tick()

    def on_press(self, event):
        key = event.keysym.lower()
        if key in self.pending_release:  # auto-repeat: cancel the fake release
            self.root.after_cancel(self.pending_release.pop(key))
        if key in ("plus", "equal", "kp_add"):
            self.speed_deg = min(self.speed_deg + 10.0, 180.0)
        elif key in ("minus", "kp_subtract"):
            self.speed_deg = max(self.speed_deg - 10.0, 10.0)
        elif key == "i":
            self.invert_pitch = not self.invert_pitch
        elif key == "space":
            self.held.clear()
        elif key == "escape":
            self.quit()
        elif key in KEY_AXES:
            self.held.add(key)
            if KEY_AXES[key][0] == "roll":
                self.notice.set("Roll: TWIST2 has no roll joint (only yaw and pitch).")

    def on_release(self, event):
        key = event.keysym.lower()
        if key in self.held:
            self.pending_release[key] = self.root.after(RELEASE_DEBOUNCE_MS, self._release, key)

    def _release(self, key):
        self.pending_release.pop(key, None)
        self.held.discard(key)

    def tick(self):
        if not rclpy.ok():  # ROS was shut down (e.g. Ctrl+C in the terminal): close the window
            self.root.destroy()
            return
        yaw = pitch = 0.0
        for key in self.held:
            axis, direction = KEY_AXES[key]
            if axis == "yaw":
                yaw += direction
            elif axis == "pitch":
                pitch += -direction if self.invert_pitch else direction
        rate = math.radians(self.speed_deg)
        yaw_rate = max(-1.0, min(1.0, yaw)) * rate * YAW_RIGHT_SIGN
        pitch_rate = max(-1.0, min(1.0, pitch)) * rate * PITCH_UP_SIGN
        moving = yaw_rate != 0.0 or pitch_rate != 0.0
        if moving or self.was_moving:  # also send one zero message when the keys are released
            msg = JointState()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.name = [YAW_JOINT, PITCH_JOINT]
            msg.velocity = [yaw_rate, pitch_rate]
            self.pub.publish(msg)
        self.was_moving = moving
        self.status.set(
            f"speed {self.speed_deg:.0f} deg/s | pitch {'inverted' if self.invert_pitch else 'normal'} | "
            f"yaw {math.degrees(yaw_rate):+.0f} deg/s, pitch {math.degrees(pitch_rate):+.0f} deg/s"
        )
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self.root.after(int(1000 / PUBLISH_HZ), self.tick)

    def quit(self):
        self.held.clear()
        if rclpy.ok():
            self.pub.publish(JointState(name=[YAW_JOINT, PITCH_JOINT], velocity=[0.0, 0.0]))
            self.node.destroy_node()
            rclpy.shutdown()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description="Flight-sim keyboard teleop for TWIST2.")
    parser.add_argument("--speed", type=float, default=45.0, help="Initial joint speed [deg/s].")
    args = parser.parse_args()
    root = tk.Tk()
    teleop = Teleop(root, args.speed)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        teleop.quit()


if __name__ == "__main__":
    main()
