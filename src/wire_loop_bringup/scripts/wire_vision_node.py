#!/usr/bin/env python3
import math
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from std_msgs.msg import Bool, Float64
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped, PoseStamped
import tf2_ros


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ], dtype=np.float64)


def rpy_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class WireVisionNode(Node):
    def __init__(self):
        super().__init__('wire_vision_node')
        # Default focal lengths for 320x240 matching URDF horizontal_fov (1.57 rad front, 1.35 rad wrist)
        self.front_fx = 160.0
        self.front_fy = 160.0
        self.wrist_fx = 199.7
        self.wrist_fy = 199.7
        self.latest_depth = None

        # 1 cm X-binned 3D centerline map in odom: x_bin (int cm) -> (y_ema, z_ema, count)
        self.wire_bins = {}
        self.last_xr = None

        self.tf_buf = tf2_ros.Buffer()
        self.tf_lis = tf2_ros.TransformListener(self.tf_buf, self)

        img_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.create_subscription(CameraInfo, '/fra2mo/camera/camera_info', self.front_info_cb, 1)
        self.create_subscription(CameraInfo, '/wrist_camera/camera_info', self.wrist_info_cb, 1)
        self.create_subscription(Image, '/fra2mo/camera/image_raw', self.front_cb, img_qos)
        self.create_subscription(Image, '/wrist_camera/image_raw', self.wrist_cb, img_qos)
        self.create_subscription(Image, '/wrist_camera/depth_image', self.depth_cb, img_qos)

        self.pub_dock = self.create_publisher(PointStamped, '/wire_vision/dock_cue', 10)
        self.pub_wire = self.create_publisher(PoseStamped, '/wire_vision/local_target', 10)
        self.pub_wire_slope = self.create_publisher(Float64, '/wire_vision/wire_slope', 10)
        self.pub_wire_visible = self.create_publisher(Bool, '/wire_vision/wire_visible', 10)
        self.pub_front_dbg = self.create_publisher(Image, '/wire_vision/front_debug', 10)
        self.pub_wrist_dbg = self.create_publisher(Image, '/wire_vision/wrist_debug', 10)
        self.get_logger().info('WireVisionNode ready (cyan dock 3D & interpolated 1cm-binned 3D wire map).')

    def front_info_cb(self, msg: CameraInfo):
        if len(msg.k) >= 5 and msg.k[0] > 0.0:
            self.front_fx = float(msg.k[0])
            self.front_fy = float(msg.k[4])

    def wrist_info_cb(self, msg: CameraInfo):
        if len(msg.k) >= 5 and msg.k[0] > 0.0:
            self.wrist_fx = float(msg.k[0])
            self.wrist_fy = float(msg.k[4])

    def depth_cb(self, msg: Image):
        if msg.encoding in ('32FC1', '32fc1'):
            self.latest_depth = np.frombuffer(msg.data, dtype=np.float32).reshape((msg.height, msg.width)).copy()

    @staticmethod
    def img_to_bgr(msg: Image):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        if msg.encoding.lower().startswith('rgb'):
            return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        return arr.copy()

    def publish_debug(self, pub, bgr, header):
        if pub.get_subscription_count() == 0:
            return
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        out = Image()
        out.header = header
        out.height, out.width = rgb.shape[:2]
        out.encoding = 'rgb8'
        out.is_bigendian = 0
        out.step = out.width * 3
        out.data = rgb.tobytes()
        pub.publish(out)

    def front_cb(self, msg: Image):
        bgr = self.img_to_bgr(msg)
        h, w = bgr.shape[:2]
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([82, 90, 70]), np.array([98, 255, 255]))
        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        dbg = bgr.copy()
        if contours:
            largest = max(contours, key=cv2.contourArea)
            if cv2.contourArea(largest) > 40.0:
                x, y, bw, bh = cv2.boundingRect(largest)
                aspect = float(bw) / max(float(bh), 1.0)
                if x > 2 and (x + bw) < (w - 2) and bh >= 8 and 0.5 <= aspect <= 1.8:
                    cx = x + bw / 2.0
                    cy = y + bh / 2.0
                    err_x = (cx - w / 2.0) / (w / 2.0)
                    x_cam = (0.14 * self.front_fy) / float(bh)
                    y_cam = -((cx - w / 2.0) / self.front_fx) * x_cam

                    pt = PointStamped()
                    pt.header = msg.header
                    pt.header.frame_id = 'd435_link'
                    pt.point.x = float(x_cam)
                    pt.point.y = float(y_cam)
                    pt.point.z = float(err_x)
                    self.pub_dock.publish(pt)

                    cv2.rectangle(dbg, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
                    cv2.circle(dbg, (int(cx), int(cy)), 5, (0, 0, 255), -1)
                    cv2.putText(
                        dbg, f'DOCK X={x_cam:.2f}m Y={y_cam:.2f}m', (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2
                    )
        self.publish_debug(self.pub_front_dbg, dbg, msg.header)

    def _eval_wire_at_x(self, xr: float):
        """Evaluate interpolated (y, z) and local slope (dy/dx, dz/dx) right at x = xr."""
        if not self.wire_bins:
            return None
        xs = np.array(sorted(self.wire_bins.keys()), dtype=np.float64) * 0.01
        ys = np.array([self.wire_bins[int(round(x * 100))][0] for x in xs], dtype=np.float64)
        zs = np.array([self.wire_bins[int(round(x * 100))][1] for x in xs], dtype=np.float64)

        # Find bracketing bins around xr for exact piecewise-linear interpolation
        idx_hi = int(np.searchsorted(xs, xr))
        if 0 < idx_hi < len(xs) and (xs[idx_hi] - xs[idx_hi - 1]) <= 0.12:
            x0, x1 = xs[idx_hi - 1], xs[idx_hi]
            s = (xr - x0) / max(x1 - x0, 1e-6)
            y_tgt = float(ys[idx_hi - 1] + s * (ys[idx_hi] - ys[idx_hi - 1]))
            z_tgt = float(zs[idx_hi - 1] + s * (zs[idx_hi] - zs[idx_hi - 1]))
        else:
            # Local weighted linear fit over nearby observed bins
            dist = np.abs(xs - xr)
            k = min(6, len(xs))
            sel = np.argpartition(dist, k - 1)[:k]
            sx, sy, sz = xs[sel], ys[sel], zs[sel]
            if len(sx) >= 2 and np.ptp(sx) > 0.02 and dist[sel].min() < 0.18:
                # Linear extrapolation only over short distance; clamp to nearby range
                py = np.polyfit(sx, sy, 1)
                pz = np.polyfit(sx, sz, 1)
                x_eval = float(np.clip(xr, sx.min() - 0.04, sx.max() + 0.04))
                y_tgt = float(np.polyval(py, x_eval))
                z_tgt = float(np.polyval(pz, x_eval))
            else:
                nearest = int(np.argmin(dist))
                y_tgt = float(ys[nearest])
                z_tgt = float(zs[nearest])

        # Compute local wire tangent over [xr - 0.04, xr + 0.06]
        loc = (xs >= xr - 0.05) & (xs <= xr + 0.07)
        if np.count_nonzero(loc) >= 3 and np.ptp(xs[loc]) > 0.025:
            dy_dx = float(np.polyfit(xs[loc], ys[loc], 1)[0])
            dz_dx = float(np.polyfit(xs[loc], zs[loc], 1)[0])
        else:
            dy_dx, dz_dx = 0.0, 0.0

        dy_dx = max(-1.2, min(1.2, dy_dx))
        dz_dx = max(-0.6, min(0.6, dz_dx))
        return y_tgt, z_tgt, dy_dx, dz_dx

    def wrist_cb(self, msg: Image):
        bgr = self.img_to_bgr(msg)
        h, w = bgr.shape[:2]
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([22, 120, 100]), np.array([36, 255, 255]))
        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        dbg = bgr.copy()

        try:
            try:
                tf_cam = self.tf_buf.lookup_transform(
                    'odom', 'wrist_camera_link', msg.header.stamp,
                    timeout=rclpy.duration.Duration(seconds=0.02)
                )
            except Exception:
                tf_cam = self.tf_buf.lookup_transform('odom', 'wrist_camera_link', rclpy.time.Time())
            tf_ring = self.tf_buf.lookup_transform('odom', 'ring_link', rclpy.time.Time())
        except Exception:
            self.publish_debug(self.pub_wrist_dbg, dbg, msg.header)
            return

        xr = float(tf_ring.transform.translation.x)
        # Reset accumulated wire map if robot restarted / jumped far backward
        if self.last_xr is not None and (self.last_xr - xr) > 0.35:
            self.wire_bins.clear()
        self.last_xr = xr

        R_cam = quat_to_rot(tf_cam.transform.rotation)
        t_cam = np.array([
            tf_cam.transform.translation.x,
            tf_cam.transform.translation.y,
            tf_cam.transform.translation.z,
        ], dtype=np.float64)

        ys_px, xs_px = np.where(mask > 0)
        d_est_dbg = 0.0
        cx_dbg, cy_dbg = w // 2, h // 2
        wire_seen_ahead = False

        if len(xs_px) > 10 and self.latest_depth is not None and self.latest_depth.shape == (h, w):
            ds = self.latest_depth[ys_px, xs_px]
            valid = np.isfinite(ds) & (ds > 0.04) & (ds < 0.45)
            if np.count_nonzero(valid) > 6:
                v_ys = ys_px[valid].astype(np.float64)
                v_xs = xs_px[valid].astype(np.float64)
                v_ds = ds[valid].astype(np.float64)

                # Vectorized back-projection of ALL visible yellow wire pixels into odom
                px_cam = v_ds
                py_cam = -((v_xs - w / 2.0) / self.wrist_fx) * v_ds
                pz_cam = -((v_ys - h / 2.0) / self.wrist_fy) * v_ds
                pts_cam = np.stack((px_cam, py_cam, pz_cam), axis=1)
                pts_odom = (pts_cam @ R_cam.T) + t_cam
                # Compensate slight top-surface bias of 8mm-radius wire (camera pitched 0.35 rad)
                pts_odom[:, 2] -= 0.004

                # Keep physically plausible wire height and distance ahead of ring
                plausible = (pts_odom[:, 2] > 0.72) & (pts_odom[:, 2] < 1.15) & (pts_odom[:, 0] >= xr - 0.10)
                pts_odom = pts_odom[plausible]
                v_ds_p = v_ds[plausible]

                if len(pts_odom) > 4:
                    if np.count_nonzero(pts_odom[:, 0] >= xr - 0.02) >= 6:
                        wire_seen_ahead = True
                    # Bin points into 1 cm X slices and update per-bin running estimate
                    bins = np.rint(pts_odom[:, 0] * 100.0).astype(np.int32)
                    for b in np.unique(bins):
                        sel = bins == b
                        if np.count_nonzero(sel) < 2:
                            continue
                        ym = float(np.median(pts_odom[sel, 1]))
                        zm = float(np.median(pts_odom[sel, 2]))
                        # Weight closer observations higher (higher spatial precision)
                        d_bin = float(np.median(v_ds_p[sel]))
                        w_new = 0.45 if d_bin < 0.22 else 0.25
                        if int(b) in self.wire_bins:
                            oy, oz, cnt = self.wire_bins[int(b)]
                            # Reject gross outlier jumps (> 5 cm)
                            if abs(ym - oy) < 0.05 and abs(zm - oz) < 0.05:
                                self.wire_bins[int(b)] = (
                                    (1.0 - w_new) * oy + w_new * ym,
                                    (1.0 - w_new) * oz + w_new * zm,
                                    min(cnt + 1, 50),
                                )
                        else:
                            self.wire_bins[int(b)] = (ym, zm, 1)

                    d_est_dbg = float(np.percentile(v_ds_p, 10))
                    near = v_ds <= (float(np.percentile(v_ds, 10)) + 0.03)
                    cx_dbg = int(np.mean(v_xs[near]))
                    cy_dbg = int(np.mean(v_ys[near]))

        # Prune bins far behind ring
        min_bin = int(round((xr - 0.20) * 100.0))
        stale = [k for k in self.wire_bins if k < min_bin]
        for k in stale:
            del self.wire_bins[k]

        vis_msg = Bool()
        vis_msg.data = wire_seen_ahead
        self.pub_wire_visible.publish(vis_msg)

        res = self._eval_wire_at_x(xr)
        if res is not None:
            y_tgt, z_tgt, dy_dx, dz_dx = res
            slope_msg = Float64()
            slope_msg.data = float(math.hypot(dy_dx, dz_dx))
            self.pub_wire_slope.publish(slope_msg)

            wire_yaw = math.atan2(dy_dx, 1.0)
            wire_pitch = math.atan2(-dz_dx, 1.0)
            qx, qy, qz, qw = rpy_to_quat(0.0, wire_pitch, wire_yaw)

            pose = PoseStamped()
            pose.header = msg.header
            pose.header.frame_id = 'odom'
            pose.pose.position.x = xr
            pose.pose.position.y = y_tgt
            pose.pose.position.z = z_tgt
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            self.pub_wire.publish(pose)

            cv2.circle(dbg, (cx_dbg, cy_dbg), 6, (0, 255, 255), 2)
            cv2.circle(dbg, (cx_dbg, cy_dbg), 3, (255, 0, 0), -1)
            cv2.putText(
                dbg,
                f'WIRE@RING y={y_tgt:.3f} z={z_tgt:.3f} yaw={math.degrees(wire_yaw):+.0f}d bins={len(self.wire_bins)}',
                (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1
            )

        self.publish_debug(self.pub_wrist_dbg, dbg, msg.header)


def main(args=None):
    rclpy.init(args=args)
    node = WireVisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
