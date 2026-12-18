#!/usr/bin/env python3
"""Qualisys QTM -> ROS 2 bridge (6DOF rigid bodies).

Publishes geometry_msgs/PoseStamped on /qualisys/<body>/pose, stamped with
THIS PC's clock. To remove network/processing jitter, the stamp is not the raw
arrival time: we use QTM's own frame timestamp (camera clock, us) plus an
offset estimated as the running minimum of (arrival - qtm_timestamp) over a
sliding window. Residual bias = minimum transport latency (few ms).

Usage:
  pip install qtm_rt==3.0.1        # must match QTM version (2023.x)
  source /opt/ros/jazzy/setup.bash
  python3 qualisys_bridge.py --ip 192.168.225.1
"""
import argparse
import asyncio
import collections
import math
import threading
import xml.etree.ElementTree as ET

import numpy as np
import qtm_rt
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation


class OffsetEstimator:
    """Running min of (t_recv - t_qtm) over a time window (tolerates drift)."""

    def __init__(self, window_s=10.0):
        self.window_s = window_s
        self.buf = collections.deque()  # (t_qtm, offset), monotonic min-queue

    def update(self, t_qtm, t_recv):
        off = t_recv - t_qtm
        while self.buf and self.buf[-1][1] >= off:
            self.buf.pop()
        self.buf.append((t_qtm, off))
        while self.buf[0][0] < t_qtm - self.window_s:
            self.buf.popleft()
        return self.buf[0][1]


class QualisysBridge(Node):
    def __init__(self, frame_id):
        super().__init__("qualisys_bridge")
        self.frame_id = frame_id
        self.qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        self.pubs = {}
        self.offset = OffsetEstimator()
        self.last_qtm_t = None

    def pub_for(self, name):
        if name not in self.pubs:
            self.pubs[name] = self.create_publisher(
                PoseStamped, f"/qualisys/{name}/pose", self.qos)
        return self.pubs[name]

    def on_packet(self, packet, body_names):
        t_recv = self.get_clock().now().nanoseconds * 1e-9
        t_qtm = packet.timestamp * 1e-6
        if self.last_qtm_t is not None and t_qtm < self.last_qtm_t:
            self.get_logger().warn("QTM timestamp went backwards (capture restarted?): resetting offset")
            self.offset = OffsetEstimator()
        self.last_qtm_t = t_qtm
        stamp_s = t_qtm + self.offset.update(t_qtm, t_recv)

        _, bodies = packet.get_6d()
        for i, (pos, rot) in enumerate(bodies):
            if any(math.isnan(v) for v in pos):
                continue  # body not tracked in this frame
            name = body_names[i] if i < len(body_names) else f"body{i}"
            # QTM RT sends the 3x3 rotation matrix column-major
            R = np.array(rot.matrix).reshape(3, 3, order="F")
            q = Rotation.from_matrix(R).as_quat()  # x y z w
            msg = PoseStamped()
            msg.header.frame_id = self.frame_id
            msg.header.stamp.sec = int(stamp_s)
            msg.header.stamp.nanosec = int((stamp_s % 1.0) * 1e9)
            msg.pose.position.x = pos.x / 1000.0  # mm -> m
            msg.pose.position.y = pos.y / 1000.0
            msg.pose.position.z = pos.z / 1000.0
            (msg.pose.orientation.x, msg.pose.orientation.y,
             msg.pose.orientation.z, msg.pose.orientation.w) = q
            self.pub_for(name).publish(msg)


async def run(node, ip, port):
    for attempt in range(1, 6):
        conn = await qtm_rt.connect(ip, port=port, version="1.22", timeout=10)
        if conn is None:
            node.get_logger().warn(f"Connect to {ip}:{port} failed (attempt {attempt})")
            continue
        try:
            xml = await asyncio.wait_for(conn.get_parameters(parameters=["6d"]), 10)
            break
        except (asyncio.TimeoutError, TimeoutError):
            node.get_logger().warn(f"get_parameters timed out (attempt {attempt})")
            conn.disconnect()
    else:
        node.get_logger().error("Giving up: cannot talk to QTM")
        return
    body_names = [b.findtext("Name") for b in ET.fromstring(xml).iter("Body")]
    node.get_logger().info(f"Connected. Rigid bodies: {body_names}")
    await conn.stream_frames(
        components=["6d"], on_packet=lambda p: node.on_packet(p, body_names))
    while rclpy.ok():
        await asyncio.sleep(0.5)
    await conn.stream_frames_stop()
    conn.disconnect()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default="192.168.225.1")
    ap.add_argument("--port", type=int, default=22223)
    ap.add_argument("--frame-id", default="qualisys")
    args = ap.parse_args()

    rclpy.init()
    node = QualisysBridge(args.frame_id)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        asyncio.run(run(node, args.ip, args.port))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
