#!/usr/bin/env python3
"""Live plot of joint values from a sensor_msgs/JointState topic.

Usage:
  python3 scripts/plot_joints.py                       # /joint_states, position, last 10 s
  python3 scripts/plot_joints.py --field velocity --window 5
  python3 scripts/plot_joints.py --topic /joint_states --joints FL_hip_joint FL_thigh_joint
"""
import argparse
import threading
from collections import deque

import matplotlib.pyplot as plt
import rclpy
from matplotlib.animation import FuncAnimation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class JointBuffer(Node):
    def __init__(self, topic, field, window):
        super().__init__('joint_live_plot')
        self.field, self.window = field, window
        self.lock = threading.Lock()
        self.t = deque()
        self.data = {}  # name -> deque
        self.t0 = None
        self.create_subscription(JointState, topic, self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        vals = getattr(msg, self.field)
        if not vals:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
            self.get_logger().info(f'first msg, joints: {list(msg.name)}')
        t = now - self.t0
        with self.lock:
            self.t.append(t)
            for name, v in zip(msg.name, vals):
                self.data.setdefault(name, deque([float('nan')] * (len(self.t) - 1))).append(v)
            while self.t and t - self.t[0] > self.window:
                self.t.popleft()
                for d in self.data.values():
                    d.popleft()

    def snapshot(self):
        with self.lock:
            return list(self.t), {k: list(v) for k, v in self.data.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/joint_states')
    ap.add_argument('--field', default='position', choices=['position', 'velocity', 'effort'])
    ap.add_argument('--window', type=float, default=10.0, help='seconds shown')
    ap.add_argument('--joints', nargs='*', help='subset of joint names (default: all)')
    args = ap.parse_args()

    rclpy.init()
    node = JointBuffer(args.topic, args.field, args.window)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    legs = ['FL', 'FR', 'RL', 'RR']
    jtypes = ['hip', 'thigh', 'calf']
    fig, axes = plt.subplots(4, 3, figsize=(14, 10), sharex=True)
    fig.suptitle(f'{args.topic} — {args.field}')
    axmap = {}
    for i, leg in enumerate(legs):
        for j, jt in enumerate(jtypes):
            a = axes[i][j]
            axmap[(leg, jt)] = a
            a.set_title(f'{leg} {jt}', fontsize=9)
            a.grid(alpha=0.3)
        axes[i][0].set_ylabel(args.field)
    for a in axes[-1]:
        a.set_xlabel('time [s]')
    lines = {}
    order = [(l, j) for l in legs for j in jtypes]

    def slot_of(name, idx):
        n = name.upper()
        leg = next((l for l in legs if n.startswith(l) or f'_{l}' in n or f'{l}_' in n), None)
        jt = next((k for k in jtypes if k.upper() in n), None)
        if jt is None and 'KNEE' in n:
            jt = 'calf'
        if leg and jt:
            return (leg, jt)
        return order[idx] if idx < len(order) else None  # fallback: FL,FR,RL,RR x hip,thigh,calf

    def update(_):
        t, data = node.snapshot()
        if not t:
            return []
        for idx, (name, ys) in enumerate(data.items()):
            if args.joints and name not in args.joints:
                continue
            slot = slot_of(name, idx)
            if slot is None:
                continue
            if name not in lines:
                lines[name], = axmap[slot].plot([], [], lw=1.2)
                axmap[slot].set_title(f'{slot[0]} {slot[1]}  ({name})', fontsize=9)
            lines[name].set_data(t, ys)
        for a in axmap.values():
            a.set_xlim(max(0.0, t[-1] - args.window), max(t[-1], 1e-3))
            a.relim()
            a.autoscale_view(scalex=False)
        return list(lines.values())

    _anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
    try:
        plt.show()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
