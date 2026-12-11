#!/usr/bin/env python3
"""Which rotation in /aimooe/tool_info is the tool's real orientation?

The driver builds each tool's TF from the SDK quaternion `Qoxyz`, read as
(x, y, z, w). The SDK header says that order, but the field name suggests
w first, and the SDK also reports a rotation matrix `Rto`. This node settles
it from live data, without trusting either: the SDK reports, for every
sphere k of the tool's .aimtool, the camera-frame marker it matched
(toolptidx), so the true pose must satisfy

    marker_k ≈ R · sphere_k + Tto

for every matched sphere. Each candidate R is scored by the RMS of that
residual; the right one fits to well under a millimetre, a wrong one is off
by centimetres. Candidates:

    quat_xyzw   quaternion read as (x, y, z, w)  <- what the driver puts on TF
    quat_wxyz   quaternion read as (w, x, y, z)
    rto         Rto as reported (row-major)
    rto_T       Rto transposed

Usage, with the camera running:
    ros2 run aimooe_ros2 check_tool_rotation.py --ros-args \
        -p tools_dir:=/home/dian/.aimooe/tools/surface_tracking -p frames:=200
Move each tool through varied orientations while it collects.
"""

import math
import os
import sys

import numpy as np

CANDIDATES = ("quat_xyzw", "quat_wxyz", "rto", "rto_T")


# ---------------------------------------------------------------- pure math

def parse_aimtool(text):
    """Sphere centres (n x 3, metres) of an .aimtool's text."""
    lines = [ln.split() for ln in text.splitlines() if ln.strip()]
    count = int(lines[2][0])
    spheres = [[float(v) for v in lines[3 + i][:3]] for i in range(count)]
    return np.asarray(spheres) / 1000.0


def quat_to_matrix(x, y, z, w):
    """Rotation matrix of a quaternion; None when it has zero length."""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        return None
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def candidate_rotations(quat4, rto_flat):
    """The four readings, by name. `quat4` is the message's (x, y, z, w)
    fields in order, i.e. Qoxyz[0..3] as the driver copied them."""
    q0, q1, q2, q3 = quat4
    rto = np.asarray(rto_flat, dtype=float).reshape(3, 3)
    return {
        "quat_xyzw": quat_to_matrix(q0, q1, q2, q3),
        "quat_wxyz": quat_to_matrix(q1, q2, q3, q0),
        "rto": rto,
        "rto_T": rto.T,
    }


def residual_rms(rotation, translation, spheres, markers):
    """RMS (metres) of |R·sphere + t − marker| over matched spheres.
    A marker the SDK did not match arrives as (0, 0, 0) and is skipped.
    None when fewer than 3 spheres are matched or R is missing."""
    if rotation is None:
        return None
    markers = np.asarray(markers, dtype=float)
    n = min(len(spheres), len(markers))
    matched = [k for k in range(n) if np.linalg.norm(markers[k]) > 1e-9]
    if len(matched) < 3:
        return None
    predicted = spheres[matched] @ rotation.T + np.asarray(translation)
    return float(np.sqrt(np.mean(np.sum((predicted - markers[matched]) ** 2, axis=1))))


def rotation_angle_deg(a, b):
    """Angle (degrees) of the rotation taking a to b."""
    cos = (np.trace(a.T @ b) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, cos))))


def verdict(medians_mm):
    """One line naming the reading that fits, from median residuals in mm."""
    scored = {k: v for k, v in medians_mm.items() if v is not None}
    if not scored:
        return "no frames with 3 or more matched spheres"
    fits = {k for k, v in scored.items() if v <= 2.0}
    if not fits:
        best = min(scored, key=scored.get)
        return "no reading fits (best %s at %.2f mm): check the .aimtool matches the tool" % (
            best, scored[best])
    # quat_wxyz and rto describe the same rotation when the SDK is consistent,
    # so they tie; the verdict is about what TF uses, quat_xyzw.
    if "quat_xyzw" in fits:
        return "TF is correct: the quaternion is (x, y, z, w) as the driver reads it"
    if "quat_wxyz" in fits:
        return "TF IS WRONG: the quaternion is (w, x, y, z); the driver reads it as (x, y, z, w)"
    best = min(fits, key=scored.get)
    return "only %s fits: neither quaternion reading does; build TF from it" % best


# ---------------------------------------------------------------- ROS node

def main():
    import rclpy
    from rclpy.node import Node

    from aimooe_msgs.msg import ToolArray

    class CheckToolRotation(Node):
        def __init__(self):
            super().__init__("check_tool_rotation")
            self.declare_parameter("tools_dir", "/home/dian/.aimooe/tools/surface_tracking")
            self.declare_parameter("frames", 200)
            self.tools_dir = self.get_parameter("tools_dir").value
            self.frames = int(self.get_parameter("frames").value)
            self.spheres = {}
            self.samples = {}  # tool -> candidate -> [rms mm]
            self.quat_vs_rto = {}  # tool -> [deg]
            self.create_subscription(ToolArray, "/aimooe/tool_info", self.on_tools, 10)
            self.get_logger().info(
                "Collecting %d frames per tool from /aimooe/tool_info; move each tool "
                "through varied orientations." % self.frames)

        def spheres_for(self, name):
            if name not in self.spheres:
                path = os.path.join(self.tools_dir, name + ".aimtool")
                try:
                    with open(path) as f:
                        self.spheres[name] = parse_aimtool(f.read())
                except (OSError, ValueError, IndexError) as e:
                    self.get_logger().error("Cannot read %s: %s" % (path, e))
                    self.spheres[name] = None
            return self.spheres[name]

        def on_tools(self, msg):
            for tool in msg.tools:
                if not tool.is_valid:
                    continue
                spheres = self.spheres_for(tool.tool_name)
                if spheres is None:
                    continue
                q = tool.quaternion
                rotations = candidate_rotations((q.x, q.y, q.z, q.w), tool.rotation_matrix)
                t = (tool.translation_vector.x, tool.translation_vector.y,
                     tool.translation_vector.z)
                markers = [(p.x, p.y, p.z) for p in tool.marker_points]
                per = self.samples.setdefault(tool.tool_name, {c: [] for c in CANDIDATES})
                if len(per["rto"]) >= self.frames:
                    continue
                for name in CANDIDATES:
                    rms = residual_rms(rotations[name], t, spheres, markers)
                    if rms is not None:
                        per[name].append(rms * 1000.0)
                if rotations["quat_xyzw"] is not None:
                    self.quat_vs_rto.setdefault(tool.tool_name, []).append(
                        rotation_angle_deg(rotations["quat_xyzw"], rotations["rto"]))
                if len(per["rto"]) == self.frames:
                    self.report(tool.tool_name)

        def report(self, name):
            per = self.samples[name]
            medians = {c: (float(np.median(v)) if v else None) for c, v in per.items()}
            lines = ["", "=== %s: %d frames ===" % (name, len(per["rto"])),
                     "  reading      median residual   max residual"]
            for c in CANDIDATES:
                v = per[c]
                if v:
                    lines.append("  %-11s  %10.3f mm   %10.3f mm" % (c, np.median(v), np.max(v)))
                else:
                    lines.append("  %-11s  %13s" % (c, "n/a"))
            angles = self.quat_vs_rto.get(name, [])
            if angles:
                lines.append("  angle between TF quaternion and Rto: median %.2f deg, max %.2f deg"
                             % (np.median(angles), np.max(angles)))
            lines.append("  -> " + verdict(medians))
            self.get_logger().info("\n".join(lines))

    rclpy.init(args=sys.argv)
    node = CheckToolRotation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for name in node.samples:
            if 0 < len(node.samples[name]["rto"]) < node.frames:
                node.report(name)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
