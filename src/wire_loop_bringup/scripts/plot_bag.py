#!/usr/bin/env python3
"""Reproducible bag-to-plot and quantitative evaluation script for wire_loop_bringup."""
import argparse
import glob
import math
import os
import sqlite3
import subprocess
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


WORLDS = {
    'default': {
        'title': 'Cooperative Mobile Manipulator (fra2mo + KUKA iiwa) — 3D Wire-Loop Mission Results',
        'segments': [
            (0.50, 0.00, 0.90, 0.85, 0.00, 0.90),
            (0.85, 0.00, 0.90, 1.25, 0.22, 0.98),
            (1.25, 0.22, 0.98, 1.65, 0.15, 0.85),
            (1.65, 0.15, 0.85, 2.05, -0.20, 0.92),
            (2.05, -0.20, 0.92, 2.45, -0.15, 1.02),
            (2.45, -0.15, 1.02, 2.80, 0.00, 0.90),
        ],
        'obstacles': [('obstacle_1', 1.15, -0.32), ('obstacle_2', 1.95, 0.32)],
    },
    'alt': {
        'title': 'Generalization Test — Alternative 3D Triple-S Wire World (wire_loop_world_alt.sdf)',
        'segments': [
            (0.50, 0.00, 0.90, 0.85, 0.00, 0.90),
            (0.85, 0.00, 0.90, 1.25, 0.14, 0.99),
            (1.25, 0.14, 0.99, 1.65, -0.14, 0.91),
            (1.65, -0.14, 0.91, 2.05, 0.12, 0.99),
            (2.05, 0.12, 0.99, 2.45, -0.12, 0.91),
            (2.45, -0.12, 0.91, 2.80, 0.00, 0.90),
        ],
        'obstacles': [('obstacle_1', 1.15, -0.34), ('obstacle_2', 1.95, 0.34)],
    },
}


def build_fk_chain(xacro_path: str):
    urdf_xml = subprocess.check_output(['xacro', xacro_path]).decode()
    root = ET.fromstring(urdf_xml)
    joints = {}
    for j in root.findall('joint'):
        p = j.find('parent').attrib['link']
        c = j.find('child').attrib['link']
        o = j.find('origin')
        xyz = [float(v) for v in o.attrib.get('xyz', '0 0 0').split()] if o is not None else [0.0, 0.0, 0.0]
        rpy = [float(v) for v in o.attrib.get('rpy', '0 0 0').split()] if o is not None else [0.0, 0.0, 0.0]
        ax = j.find('axis')
        axis = [float(v) for v in ax.attrib['xyz'].split()] if ax is not None else [0.0, 0.0, 1.0]
        joints[c] = (p, j.attrib['name'], j.attrib['type'], xyz, rpy, axis)
    chain = []
    cur = 'ring_link'
    while cur != 'base_footprint':
        p, jn, jt, xyz, rpy, axis = joints[cur]
        chain.append((jn, jt, xyz, rpy, axis))
        cur = p
    chain.reverse()
    return chain


def rpy_mat(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def axis_rot(axis, q):
    ux, uy, uz = axis
    c, s = math.cos(q), math.sin(q)
    k = 1.0 - c
    return np.array([
        [c + ux * ux * k, ux * uy * k - uz * s, ux * uz * k + uy * s],
        [uy * ux * k + uz * s, c + uy * uy * k, uy * uz * k - ux * s],
        [uz * ux * k - uy * s, uz * uy * k + ux * s, c + uz * uz * k],
    ])


def fk_ring_in_base(chain, q_dict):
    T = np.eye(4)
    for jn, jt, xyz, rpy, axis in chain:
        Tj = np.eye(4)
        Tj[:3, :3] = rpy_mat(*rpy)
        Tj[:3, 3] = xyz
        T = T @ Tj
        if jt == 'revolute':
            Tr = np.eye(4)
            Tr[:3, :3] = axis_rot(axis, q_dict.get(jn, 0.0))
            T = T @ Tr
    return T[:3, 3]


def gt_yz(segments, x):
    for x1, y1, z1, x2, y2, z2 in segments:
        if x1 <= x <= x2:
            s = (x - x1) / (x2 - x1)
            return y1 + s * (y2 - y1), z1 + s * (z2 - z1)
    return None, None


def main():
    parser = argparse.ArgumentParser(description='Evaluate and plot a wire-loop ROS 2 bag.')
    parser.add_argument('--bag', required=True, help='Path to rosbag2 directory containing .db3')
    parser.add_argument('--out', required=True, help='Output PNG path')
    parser.add_argument('--world', choices=['default', 'alt'], default='default')
    parser.add_argument(
        '--xacro',
        default='/root/ros2_ws/src/wire_loop_bringup/urdf/mobile_iiwa.urdf.xacro',
        help='Path to mobile_iiwa.urdf.xacro',
    )
    args = parser.parse_args()

    cfg = WORLDS[args.world]
    segs = cfg['segments']
    chain = build_fk_chain(args.xacro)

    db_files = sorted(glob.glob(os.path.join(args.bag, '*.db3')))
    if not db_files:
        raise FileNotFoundError(f'No .db3 file found in {args.bag}')

    conn = sqlite3.connect(db_files[0])
    cur = conn.cursor()
    topics = {r[0]: (r[1], r[2]) for r in cur.execute('SELECT id, name, type FROM topics')}

    eff_t, eff_norm = [], []
    odom_x, odom_y = [], []
    ring_t, ring_x, ring_y, ring_z = [], [], [], []
    raw_wire_contacts = 0
    debounced_contacts = 0
    last_contact_t = -10.0
    last_odom = None
    t0 = None

    for tid, ts, data in cur.execute('SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp'):
        if t0 is None:
            t0 = ts
        t = (ts - t0) * 1e-9
        name, mtype = topics[tid]
        msg = deserialize_message(data, get_message(mtype))
        if name == '/effort_controller/commands' and len(msg.data) >= 7:
            eff_t.append(t)
            eff_norm.append(float(np.linalg.norm(msg.data[:7])))
        elif name == '/odom':
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            bx, by = msg.pose.pose.position.x, msg.pose.pose.position.y
            odom_x.append(bx)
            odom_y.append(by)
            last_odom = (bx, by, yaw)
        elif name == '/joint_states' and last_odom is not None and 'joint_a1' in msg.name:
            p_b = fk_ring_in_base(chain, dict(zip(msg.name, msg.position)))
            bx, by, yaw = last_odom
            c, s = math.cos(yaw), math.sin(yaw)
            ring_t.append(t)
            ring_x.append(bx + c * p_b[0] - s * p_b[1])
            ring_y.append(by + s * p_b[0] + c * p_b[1])
            ring_z.append(p_b[2])
        elif name == '/ring/contact' and len(msg.contacts) > 0:
            for ct in msg.contacts:
                if 'wire' in ct.collision1.name or 'wire' in ct.collision2.name:
                    raw_wire_contacts += 1
                    if t - last_contact_t > 0.35:
                        debounced_contacts += 1
                        last_contact_t = t
                    break

    wf_t, wf_x, wf_y, wf_z, wf_ey, wf_ez, wf_err = [], [], [], [], [], [], []
    for t, rx, ry, rz in zip(ring_t, ring_x, ring_y, ring_z):
        if 0.50 <= rx <= 2.80 and t > 14.0:
            gy, gz = gt_yz(segs, rx)
            if gy is not None:
                wf_t.append(t)
                wf_x.append(rx)
                wf_y.append(ry)
                wf_z.append(rz)
                wf_ey.append((ry - gy) * 100.0)
                wf_ez.append((rz - gz) * 100.0)
                wf_err.append(math.hypot(ry - gy, rz - gz) * 100.0)

    wf_err = np.array(wf_err)
    eff_t_a = np.array(eff_t)
    eff_n_a = np.array(eff_norm)
    stat_mask = (eff_t_a >= 1.0) & (eff_t_a <= 8.0)
    ox_a, oy_a = np.array(odom_x), np.array(odom_y)

    print(f'=== EVALUATION ({args.world}) ===')
    print(f'  Wire traversed: x in [{min(wf_x):.3f}, {max(wf_x):.3f}] m ({len(wf_x)} samples)')
    print(
        f'  YZ error: mean={wf_err.mean():.2f} cm, median={np.median(wf_err):.2f} cm, '
        f'max={wf_err.max():.2f} cm, ey={np.mean(wf_ey):+.2f} cm, ez={np.mean(wf_ez):+.2f} cm'
    )
    print(f'  Contacts: debounced={debounced_contacts}, raw_msgs={raw_wire_contacts}')
    print(
        f'  Torque ||tau||: mean={eff_n_a.mean():.2f} Nm, std={eff_n_a.std():.2f} Nm, '
        f'max={eff_n_a.max():.2f} Nm, stationary_std={eff_n_a[stat_mask].std():.2f} Nm'
    )
    print(f'  start_post min dist: {np.min(np.hypot(ox_a - 0.55, oy_a - 0.45)):.3f} m')
    for lbl, px, py in cfg['obstacles']:
        print(f'  {lbl} min dist: {np.min(np.hypot(ox_a - px, oy_a - py)):.3f} m')

    wx_gt = [segs[0][0]] + [s[3] for s in segs]
    wy_gt = [segs[0][1]] + [s[4] for s in segs]
    wz_gt = [segs[0][2]] + [s[5] for s in segs]

    fig, axs = plt.subplots(2, 2, figsize=(13.5, 8.8))
    fig.suptitle(f"{cfg['title']} ({debounced_contacts} Contacts)", fontsize=13, fontweight='bold')

    ax = axs[0, 0]
    ax.plot(wx_gt, wy_gt, color='#e6b800', linewidth=4.0, label='3D Wire Course (GT)')
    ax.plot(odom_x, odom_y, 'C0--', linewidth=2.0, label='fra2mo Base (odom)')
    ax.plot(wf_x, wf_y, 'r-', linewidth=1.8, label='iiwa Ring EE')
    for idx, (_, px, py) in enumerate(cfg['obstacles']):
        lbl = 'Obstacles (r=0.12m)' if idx == 0 else None
        ax.add_patch(plt.Circle((px, py), 0.12, color='crimson', alpha=0.45, label=lbl))
    for idx, (px, py) in enumerate([(0.55, 0.45), (2.80, 0.0)]):
        lbl = 'Start / End Posts' if idx == 0 else None
        ax.add_patch(plt.Rectangle((px - 0.06, py - 0.06), 0.12, 0.12, color='dimgray', label=lbl))
    ax.set_title('Top-Down XY Cooperative Traversal & Obstacle Avoidance')
    ax.set_xlabel('X [m]')
    ax.set_ylabel('Y [m]')
    ax.set_xlim(-1.6, 3.0)
    ax.set_ylim(-0.65, 0.65)
    ax.grid(True, alpha=0.35)
    ax.legend(loc='lower left', fontsize=8)

    ax = axs[0, 1]
    ax.plot(wx_gt, wz_gt, color='#e6b800', linewidth=4.0, label='3D Wire Z Profile (GT)')
    ax.plot(wf_x, wf_z, 'r-', linewidth=1.8, label='iiwa Ring Z')
    ax.set_title('Side-View XZ Vertical Wire Tracking')
    ax.set_xlabel('X [m]')
    ax.set_ylabel('Z [m]')
    ax.set_ylim(0.80, 1.06)
    ax.grid(True, alpha=0.35)
    ax.legend(loc='upper right', fontsize=8)

    ax = axs[1, 0]
    ax.plot(wf_t, wf_err, 'g-', linewidth=1.6, label=f'YZ Error (mean={wf_err.mean():.2f} cm, max={wf_err.max():.2f} cm)')
    ax.axhline(4.3, color='orange', linestyle=':', linewidth=2.0, label='Ring-Wire Clearance (4.3 cm)')
    ax.set_title(f'3D Ring-to-Wire Cross-Sectional Tracking Error ({debounced_contacts} Contacts)')
    ax.set_xlabel('Mission Time [s]')
    ax.set_ylabel('Tracking Error [cm]')
    ax.set_ylim(0, max(6.0, float(wf_err.max()) + 0.8))
    ax.grid(True, alpha=0.35)
    ax.legend(loc='upper right', fontsize=8)

    ax = axs[1, 1]
    ax.plot(eff_t, eff_norm, color='tab:purple', linewidth=1.2, label=f'||tau|| (mean={eff_n_a.mean():.1f} Nm, max={eff_n_a.max():.1f} Nm)')
    ax.set_title('200 Hz Sim-Locked Odom-Compensated Joint Effort Command')
    ax.set_xlabel('Mission Time [s]')
    ax.set_ylabel('Torque Norm ||tau|| [Nm]')
    ax.set_ylim(0, 80)
    ax.grid(True, alpha=0.35)
    ax.legend(loc='upper right', fontsize=8)

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    plt.savefig(args.out, dpi=150)
    print(f'Saved plot to {args.out}')


if __name__ == '__main__':
    main()
