"""Fit a plane through a rectangular pixel region of the organized VL53L9 point cloud.

Subscribes
  points (sensor_msgs/PointCloud2)   organized W x H cloud, default /vl53l9/points

Parameters (all can be changed at runtime with `ros2 param set /vl53l9_plane_1 ...`)
  roi_col_min, roi_col_max, roi_row_min, roi_row_max   ROI in cloud pixels, inclusive,
                                                       row 0 = top row as shown in the depth image
  x_min_m, x_max_m, x_frame                            global x range: only ROI points with
                                                       x_min <= x <= x_max in x_frame are used
  inlier_threshold_m, ransac_iterations, min_inliers   RANSAC settings
  fov_h_deg, fov_v_deg                                 sensor FOV, for the validity volume
  label, color, plane_alpha, volume_alpha              appearance

The validity volume is not set by hand: it is the part of the ROI's viewing frustum (FOV + pixel
ROI) between x_min and x_max, drawn as a transparent truncated pyramid.

Publishes
  ~/roi_points    sensor_msgs/PointCloud2       ROI points, field "state": 2 = plane inlier,
                                                1 = in x range but RANSAC outlier,
                                                0 = outside x range; field "rgb" for RViz
  ~/plane         geometry_msgs/PoseStamped     origin = inlier centroid, z axis = plane normal
  ~/coefficients  std_msgs/Float64MultiArray    [a, b, c, d, rms_m, inlier_ratio], ax+by+cz+d=0
  ~/mean_x        std_msgs/Float64              mean x of the plane inliers in x_frame (m)
  ~/section_x0    std_msgs/Float64              x (at z = 0) of the line where the plane cuts the
                                                x-z plane of x_frame shifted to y = section_y_m
  ~/axis_cut_x    std_msgs/Float64              x where the plane crosses the x axis of x_frame
                                                (m, NaN if no plane / parallel)
  ~/stats         std_msgs/String               JSON with all values (shown by stats_window)
  ~/markers       visualization_msgs/MarkerArray  plane patch, normal arrow, validity volume

Several instances run side by side (launch names them vl53l9_plane_1, vl53l9_plane_2).
"""
import json
import math
import signal

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float64, Float64MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from vl53l9_ros.plane_fit import fit_plane, rot_to_quat

_ROI_FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name='state', offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name='rgb', offset=16, datatype=PointField.FLOAT32, count=1),
]
_STATE_RGB = np.array([0x808080, 0xFF3030, 0x30FF60], dtype=np.uint32)  # outside, outlier, inlier


def quat_to_rot(x, y, z, w) -> np.ndarray:
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def roi_corner_rays(w, h, roi, fov_h_deg, fov_v_deg) -> np.ndarray:
    """Unit rays (optical frame) through the outer pixel edges of the ROI: TL, TR, BR, BL.

    Same angular grid as protocol.zone_rays, but at the pixel edges instead of the centres.
    """
    c0, c1, r0, r1 = roi
    ax = (np.array([c0, c1 + 1]) / w - 0.5) * math.radians(fov_h_deg)
    ay = (np.array([r0, r1 + 1]) / h - 0.5) * math.radians(fov_v_deg)
    d = np.array([[math.tan(ax[i]), math.tan(ay[j]), 1.0]
                  for i, j in ((0, 0), (1, 0), (1, 1), (0, 1))])
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def frustum_section(rays, origin, x_min, x_max):
    """Corners where rays from `origin` (all in one frame) reach x = x_min and x = x_max.

    Returns (near (4, 3), far (4, 3)) or None if a ray does not point towards +x.
    """
    if np.any(rays[:, 0] <= 1e-6):
        return None
    near = origin + rays * ((x_min - origin[0]) / rays[:, :1])
    far = origin + rays * ((x_max - origin[0]) / rays[:, :1])
    return near, far


def axis_cut(normal, d, rot, trans):
    """x where the plane n.p + d = 0 (cloud frame) crosses the x axis of the target frame.

    rot, trans map cloud-frame points into the target frame (p_t = rot p + trans).
    Returns None if the plane is (nearly) parallel to the x axis.
    """
    n_t = rot @ np.asarray(normal, dtype=np.float64)      # plane normal in the target frame
    d_t = float(d) - float(n_t @ trans)                    # n_t . p_t + d_t = 0
    if abs(n_t[0]) < 1e-6:
        return None
    return -d_t / float(n_t[0])


def section_line(normal, d, rot, trans, y0):
    """Line where the plane n.p + d = 0 (cloud frame) cuts the plane y = y0 of the target frame.

    rot, trans map cloud-frame points into the target frame (p_t = rot p + trans).
    Returns (x0, u): x0 = x of the line at z = 0 (None if the line is parallel to x),
    u = unit direction (3,) in the target frame with u_y = 0 and u_z >= 0.
    Returns None if the plane is parallel to the section plane.
    """
    n_t = rot @ np.asarray(normal, dtype=np.float64)
    d_t = float(d) - float(n_t @ trans)
    u = np.array([-n_t[2], 0.0, n_t[0]])                   # n_t x e_y
    ln = np.linalg.norm(u)
    if ln < 1e-6:
        return None
    u /= ln
    if u[2] < 0 or (u[2] == 0 and u[0] < 0):
        u = -u
    x0 = None if abs(n_t[0]) < 1e-6 else -(d_t + n_t[1] * y0) / float(n_t[0])
    return x0, u


def cloud_xyz(msg: PointCloud2) -> np.ndarray:
    """Organized PointCloud2 with float32 x, y, z -> (H, W, 3) float32."""
    off = {f.name: f.offset for f in msg.fields}
    dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                   'offsets': [off['x'], off['y'], off['z']], 'itemsize': msg.point_step})
    a = np.frombuffer(bytes(msg.data), dtype=dt, count=msg.width * msg.height)
    xyz = np.stack([a['x'], a['y'], a['z']], axis=-1)
    return xyz.reshape(msg.height, msg.width, 3)


def _pt(v):
    return Point(x=float(v[0]), y=float(v[1]), z=float(v[2]))


class PlaneFitNode(Node):

    def __init__(self):
        super().__init__('vl53l9_plane_fit')
        p = self.declare_parameter
        p('roi_col_min', 0)
        p('roi_col_max', 26)
        p('roi_row_min', 0)
        p('roi_row_max', 41)
        p('x_min_m', 2.03)
        p('x_max_m', 2.3)
        p('x_frame', 'vl53l9_link')        # x = forward from the sensor
        p('section_y_m', 0.0)               # y offset of the x-z section plane in x_frame
        p('section_alpha', 0.06)
        p('inlier_threshold_m', 0.03)
        p('ransac_iterations', 200)
        p('min_inliers', 20)
        p('fov_h_deg', 55.0)
        p('fov_v_deg', 42.0)
        p('label', self.get_name())
        p('color', [0.1, 0.8, 0.3])         # plane patch, inlier points, validity volume
        p('plane_alpha', 0.45)
        p('volume_alpha', 0.12)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._tf_warned = False

        self.sub = self.create_subscription(PointCloud2, 'points', self._on_cloud,
                                            qos_profile_sensor_data)
        self.roi_pub = self.create_publisher(PointCloud2, '~/roi_points', qos_profile_sensor_data)
        self.pose_pub = self.create_publisher(PoseStamped, '~/plane', 10)
        self.coef_pub = self.create_publisher(Float64MultiArray, '~/coefficients', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '~/markers', 10)
        self.mean_x_pub = self.create_publisher(Float64, '~/mean_x', 10)
        self.cut_pub = self.create_publisher(Float64, '~/axis_cut_x', 10)
        self.sec_pub = self.create_publisher(Float64, '~/section_x0', 10)
        self.stats_pub = self.create_publisher(String, '~/stats', 10)
        self._rng = np.random.default_rng(0)
        self._warned = False
        self.get_logger().info(
            f'plane fit on {self.sub.topic_name}, ROI {self._roi_str()}, '
            f'x {self._g("x_min_m")}..{self._g("x_max_m")} m in {self._g("x_frame")}')

    def _g(self, name):
        return self.get_parameter(name).value

    def _roi_str(self):
        return (f'cols {self._g("roi_col_min")}..{self._g("roi_col_max")}, '
                f'rows {self._g("roi_row_min")}..{self._g("roi_row_max")}')

    def _roi(self, w, h):
        c0 = max(0, min(self._g('roi_col_min'), w - 1))
        c1 = max(c0, min(self._g('roi_col_max'), w - 1))
        r0 = max(0, min(self._g('roi_row_min'), h - 1))
        r1 = max(r0, min(self._g('roi_row_max'), h - 1))
        return c0, c1, r0, r1

    def _color(self):
        c = [min(1.0, max(0.0, float(v))) for v in list(self._g('color'))[:3]]
        return tuple(c + [0.5] * (3 - len(c)))

    def _lookup(self, target, source):
        """(R, t) mapping points from `source` into `target`, None if TF is missing."""
        if target in ('', source):
            return np.eye(3), np.zeros(3)
        try:
            t = self._tf_buffer.lookup_transform(target, source, Time())   # static TF
        except TransformException as e:
            if not self._tf_warned:
                self.get_logger().warn(f'no TF {source} -> {target} ({e})')
                self._tf_warned = True
            return None
        self._tf_warned = False
        q, tr = t.transform.rotation, t.transform.translation
        return quat_to_rot(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z])

    # ------------------------------------------------------------------
    def _on_cloud(self, msg: PointCloud2):
        if msg.height <= 1:
            if not self._warned:
                self.get_logger().error('need an organized cloud (driver parameter organized: true)')
                self._warned = True
            return
        xyz = cloud_xyz(msg)
        roi = self._roi(msg.width, msg.height)
        c0, c1, r0, r1 = roi
        block = xyz[r0:r1 + 1, c0:c1 + 1].reshape(-1, 3)
        roi_pts = block[np.all(np.isfinite(block), axis=1)]

        x_min, x_max = sorted((float(self._g('x_min_m')), float(self._g('x_max_m'))))
        tf = self._lookup(self._g('x_frame'), msg.header.frame_id)
        if tf is None:
            return                                   # no TF yet, nothing sensible to do
        rot, trans = tf
        x_all = roi_pts @ rot[0] + trans[0]           # x of every ROI point in x_frame
        ok = (x_all >= x_min) & (x_all <= x_max)      # validity volume = ROI frustum ∩ x range
        pts = roi_pts[ok]

        plane = fit_plane(pts, threshold=self._g('inlier_threshold_m'),
                          iterations=self._g('ransac_iterations'),
                          min_inliers=self._g('min_inliers'), rng=self._rng)

        state = np.zeros(len(roi_pts), np.uint8)
        state[ok] = 1
        if plane is not None:
            state[np.flatnonzero(ok)[plane.inliers]] = 2
        self._publish_roi_points(msg.header, roi_pts, state)

        markers = MarkerArray()
        markers.markers.append(Marker(header=msg.header, ns='plane', id=0, action=Marker.DELETEALL))
        markers.markers += self._volume_markers(msg, roi, rot, trans, x_min, x_max)
        markers.markers.append(self._axis_line(msg, max(x_max + 0.3, 0.5)))
        sec_len = max(x_max + 0.3, 0.5)
        sec_h = sec_len * math.tan(math.radians(self._g('fov_v_deg')) / 2.0)
        y0 = float(self._g('section_y_m'))
        markers.markers.append(self._section_plane(msg, sec_len, sec_h, y0))

        stats = {
            'label': self._g('label'),
            'color': list(self._color()),
            'stamp': int(msg.header.stamp.sec) + msg.header.stamp.nanosec * 1e-9,
            'roi': f'cols {c0}..{c1}, rows {r0}..{r1}',
            'roi_rows': [int(r0), int(r1)],
            'img_h': int(msg.height),
            'fov_v_deg': float(self._g('fov_v_deg')),
            'x_range_m': [x_min, x_max],
            'roi_valid': int(len(roi_pts)),
            'in_range': int(len(pts)),
            'plane': plane is not None,
        }
        if plane is None:
            self.cut_pub.publish(Float64(data=float('nan')))
            self.sec_pub.publish(Float64(data=float('nan')))
            self.marker_pub.publish(markers)
            self.stats_pub.publish(String(data=json.dumps(stats)))
            return

        n, cen, axes = plane.normal, plane.centroid, plane.axes
        ratio = float(plane.inliers.sum()) / max(len(pts), 1)

        pose = PoseStamped()
        pose.header = msg.header
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in cen)
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = rot_to_quat(axes.T)
        self.pose_pub.publish(pose)

        coef = Float64MultiArray()
        coef.data = [float(n[0]), float(n[1]), float(n[2]), plane.d, plane.rms, ratio]
        self.coef_pub.publish(coef)

        # angle between the plane normal and the sensor's viewing axis (+z optical)
        tilt = math.degrees(math.acos(min(1.0, abs(float(n[2])))))
        markers.markers.append(self._patch(msg.header, pose, plane.extent))
        markers.markers.append(self._arrow(msg.header, cen, n, 0.25))

        # where the plane crosses the x axis of x_frame (sensor axis)
        cut = axis_cut(n, plane.d, rot, trans)
        self.cut_pub.publish(Float64(data=float('nan') if cut is None else cut))
        if cut is not None:
            stats['axis_cut_x_m'] = cut
            if abs(cut) < 50.0:
                markers.markers.append(self._cut_marker(msg, cut))

        # line where the plane cuts the x-z plane (y = section_y_m) of x_frame
        sec = section_line(n, plane.d, rot, trans, y0)
        x0 = None if sec is None else sec[0]
        self.sec_pub.publish(Float64(data=float('nan') if x0 is None else x0))
        if sec is not None:
            u = sec[1]
            stats['section_y_m'] = y0
            stats['section_dir'] = [round(float(u[0]), 6), round(float(u[2]), 6)]
            stats['section_angle_deg'] = math.degrees(math.atan2(u[0], u[2]))
            if x0 is not None:
                stats['section_x0_m'] = x0
                if abs(x0) < 50.0:
                    markers.markers.append(self._section_line_marker(msg, x0, y0, u, sec_h))
        self.marker_pub.publish(markers)

        # mean x of all plane inliers in x_frame (vl53l9_link: x = forward distance)
        x = x_all[ok][plane.inliers]
        self.mean_x_pub.publish(Float64(data=float(x.mean())))
        stats.update(mean_x_m=float(x.mean()), std_x_m=float(x.std()),
                     min_x_m=float(x.min()), max_x_m=float(x.max()), x_frame=self._g('x_frame'),
                     inliers=int(plane.inliers.sum()), inlier_ratio=ratio,
                     plane_dist_m=abs(plane.d), tilt_deg=tilt, rms_mm=plane.rms * 1000.0,
                     normal=[round(float(v), 6) for v in n],
                     size_m=[round(float(v), 3) for v in plane.extent])
        self.stats_pub.publish(String(data=json.dumps(stats)))

    # ------------------------------------------------------------------ output
    def _publish_roi_points(self, header, pts, state):
        data = np.empty((len(pts), 5), np.float32)
        data[:, :3] = pts
        data[:, 3] = state
        r, g, b = self._color()
        lut = _STATE_RGB.copy()
        lut[2] = (int(r * 255) << 16) | (int(g * 255) << 8) | int(b * 255)
        data[:, 4] = lut[state].view(np.float32)
        m = PointCloud2()
        m.header = header
        m.height, m.width = 1, len(pts)
        m.fields = _ROI_FIELDS
        m.is_bigendian = False
        m.point_step = 20
        m.row_step = 20 * len(pts)
        m.is_dense = True
        m.data = data.tobytes()
        self.roi_pub.publish(m)

    def _volume_markers(self, msg, roi, rot, trans, x_min, x_max):
        """Validity volume: ROI frustum between x_min and x_max, drawn in x_frame."""
        rays = roi_corner_rays(msg.width, msg.height, roi,
                               self._g('fov_h_deg'), self._g('fov_v_deg')) @ rot.T
        sec = frustum_section(rays, trans, x_min, x_max)    # sensor origin in x_frame = trans
        if sec is None:
            return []
        near, far = sec
        frame = self._g('x_frame') or msg.header.frame_id
        r, g, b = self._color()

        solid = Marker(ns='volume', id=10, type=Marker.TRIANGLE_LIST, action=Marker.ADD)
        solid.header.stamp, solid.header.frame_id = msg.header.stamp, frame
        solid.pose.orientation.w = 1.0
        solid.scale.x = solid.scale.y = solid.scale.z = 1.0
        solid.color.r, solid.color.g, solid.color.b = r, g, b
        solid.color.a = float(self._g('volume_alpha'))
        quads = [near, far[::-1]] + [
            [near[i], near[(i + 1) % 4], far[(i + 1) % 4], far[i]] for i in range(4)]
        for q in quads:
            solid.points += [_pt(q[0]), _pt(q[1]), _pt(q[2]), _pt(q[0]), _pt(q[2]), _pt(q[3])]

        edges = Marker(ns='volume', id=11, type=Marker.LINE_LIST, action=Marker.ADD)
        edges.header = solid.header
        edges.pose.orientation.w = 1.0
        edges.scale.x = 0.004
        edges.color.r, edges.color.g, edges.color.b, edges.color.a = r, g, b, 0.8
        o = _pt(trans)
        for i in range(4):
            j = (i + 1) % 4
            edges.points += [_pt(near[i]), _pt(near[j]), _pt(far[i]), _pt(far[j]),
                             _pt(near[i]), _pt(far[i]), o, _pt(near[i])]
        return [solid, edges]

    def _patch(self, header, pose, extent):
        m = Marker(header=header, ns='plane', id=1, type=Marker.CUBE, action=Marker.ADD)
        m.pose = pose.pose
        m.scale.x = max(float(extent[0]), 0.01)
        m.scale.y = max(float(extent[1]), 0.01)
        m.scale.z = 0.004
        r, g, b = self._color()
        m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, float(self._g('plane_alpha'))
        return m

    def _axis_line(self, msg, length):
        """x axis of x_frame from the sensor origin, white."""
        m = Marker(ns='axis', id=20, type=Marker.ARROW, action=Marker.ADD)
        m.header.stamp = msg.header.stamp
        m.header.frame_id = self._g('x_frame') or msg.header.frame_id
        m.pose.orientation.w = 1.0
        m.points = [Point(), Point(x=float(length))]
        m.scale.x, m.scale.y, m.scale.z = 0.006, 0.02, 0.04
        m.color.r = m.color.g = m.color.b = 0.9
        m.color.a = 0.9
        return m

    def _section_plane(self, msg, length, h, y0):
        """Transparent x-z plane of x_frame at y = y0."""
        m = Marker(ns='section', id=30, type=Marker.CUBE, action=Marker.ADD)
        m.header.stamp = msg.header.stamp
        m.header.frame_id = self._g('x_frame') or msg.header.frame_id
        m.pose.position.x, m.pose.position.y = length / 2.0, y0
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = length, 0.002, 2.0 * h
        m.color.r, m.color.g, m.color.b = 0.85, 0.85, 1.0
        m.color.a = float(self._g('section_alpha'))
        return m

    def _section_line_marker(self, msg, x0, y0, u, h):
        """Intersection line of the plane with the section plane, in the plane's colour."""
        m = Marker(ns='section', id=31, type=Marker.LINE_LIST, action=Marker.ADD)
        m.header.stamp = msg.header.stamp
        m.header.frame_id = self._g('x_frame') or msg.header.frame_id
        m.pose.orientation.w = 1.0
        p0 = np.array([x0, y0, 0.0])
        t = h / u[2] if u[2] > 1e-3 else h
        m.points = [_pt(p0 - u * t), _pt(p0 + u * t)]
        m.scale.x = 0.008
        r, g, b = self._color()
        m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
        return m

    def _cut_marker(self, msg, x):
        """Sphere in the plane's colour where the plane crosses the x axis."""
        m = Marker(ns='axis', id=21, type=Marker.SPHERE, action=Marker.ADD)
        m.header.stamp = msg.header.stamp
        m.header.frame_id = self._g('x_frame') or msg.header.frame_id
        m.pose.position.x = float(x)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.04
        r, g, b = self._color()
        m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
        return m

    def _arrow(self, header, start, direction, length):
        m = Marker(header=header, ns='plane', id=2, type=Marker.ARROW, action=Marker.ADD)
        m.pose.orientation.w = 1.0
        m.points = [_pt(start), _pt(start + direction * length)]
        m.scale.x, m.scale.y, m.scale.z = 0.01, 0.025, 0.04
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.85, 0.1, 1.0
        return m


def main(args=None):
    rclpy.init(args=args)
    node = PlaneFitNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # 2nd Ctrl+C from launch: no traceback
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
