#!/usr/bin/env python3
"""Qualisys (QTM real-time protocol) -> ROS 2: the 6DOF pose of one rigid body as nav_msgs/Odometry on
/ground_truth/state, the topic legged_estimation FromTopicStateEstimate reads.

Pose in the QTM frame (mm -> m). Twist by finite differences, world frame (as Gazebo's p3d ground truth), low-passed.

Run (needs qtm-rt: the workspace .venv has it):
  source ranav_env.sh
  .venv/bin/python src/ranav_bringup/scripts/qualisys_ground_truth.py --ros-args -p host:=<QTM PC IP> -p body:=<rigid body name>
Parameters: host, port (22223), body (empty: the first one), topic, frame_id (world), child_frame_id (base), alpha
(low-pass of the velocities, 1 = none).
"""
import asyncio
import math
import threading
import xml.etree.ElementTree as ET

import numpy as np
import qtm_rt
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from scipy.spatial.transform import Rotation


class QualisysBridge(Node):
    def __init__(self):
        super().__init__("qualisys_bridge")
        self.host = self.declare_parameter("host", "").value
        self.port = self.declare_parameter("port", 22223).value
        self.body = self.declare_parameter("body", "").value
        self.frame_id = self.declare_parameter("frame_id", "world").value
        self.child_frame_id = self.declare_parameter("child_frame_id", "base").value
        self.alpha = self.declare_parameter("alpha", 0.3).value
        topic = self.declare_parameter("topic", "/ground_truth/state").value
        if not self.host:
            raise SystemExit("parameter host (IP of the QTM PC) missing")
        self.pub = self.create_publisher(Odometry, topic, 10)
        self.index = None
        self.prev = None  # (t, position, rotation)
        self.v = np.zeros(3)
        self.w = np.zeros(3)

    async def run(self):
        conn = await qtm_rt.connect(self.host, port=self.port, version="1.22")
        if conn is None:
            raise SystemExit(f"no QTM at {self.host}:{self.port}")
        xml = ET.fromstring(await conn.get_parameters(parameters=["6d"]))
        names = [b.findtext("Name", "").strip() for b in xml.iter("Body")]
        if not names:
            raise SystemExit("QTM streams no 6DOF rigid body")
        self.index = names.index(self.body) if self.body else 0
        self.get_logger().info(f"QTM {self.host}: rigid body '{names[self.index]}' (of {names}) -> {self.pub.topic_name}")
        await conn.stream_frames(components=["6d"], on_packet=self.on_packet)
        while rclpy.ok():
            await asyncio.sleep(0.5)
        try:
            await conn.stream_frames_stop()
        except qtm_rt.QRTCommandException:
            pass  # already disconnected
        conn.disconnect()

    def on_packet(self, packet):
        _, bodies = packet.get_6d()
        pos, rot = bodies[self.index]
        if any(math.isnan(x) for x in (pos.x, pos.y, pos.z)):
            return  # body not tracked in this frame
        p = np.array([pos.x, pos.y, pos.z]) / 1000.0
        r = Rotation.from_matrix(np.array(rot.matrix).reshape(3, 3, order="F"))  # QTM: column-major
        t = packet.timestamp * 1e-6  # QTM timestamp, us
        if self.prev is not None and t > self.prev[0]:
            dt = t - self.prev[0]
            v = (p - self.prev[1]) / dt
            w = (r * self.prev[2].inv()).as_rotvec() / dt  # world frame
            self.v += self.alpha * (v - self.v)
            self.w += self.alpha * (w - self.w)
        self.prev = (t, p, r)

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.child_frame_id = self.child_frame_id
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = p
        q = r.as_quat()  # x y z w
        o = msg.pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        tw = msg.twist.twist
        tw.linear.x, tw.linear.y, tw.linear.z = self.v
        tw.angular.x, tw.angular.y, tw.angular.z = self.w
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = QualisysBridge()
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    try:
        asyncio.run(node.run())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()  # stops the spin first: the node goes only after
        spin.join(timeout=2)
        node.destroy_node()


if __name__ == "__main__":
    main()
