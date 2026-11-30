"""Tk window with the values of one or more plane fitters (no text in the 3D view).

Major results (planes 1 and 2, shown large; per-plane details behind "Show details"):
  mean x offset   mean_x[plane 2] - mean_x[plane 1]                       (mm)
  axis offset     theta = angle between the two plane normals              (deg)
  axis cut offset cut_x[plane 2] - cut_x[plane 1], where the planes cross the sensor x axis (mm)
  x-z section     the planes cut the x-z plane of the sensor frame (shifted to y = section_y_m)
                  in two lines: offset = x0[2] - x0[1] at z = 0 (mm), angle = a[2] - a[1] (deg),
                  a = angle of the line against the z axis
  section dx      min / max of x2 - x1 between the two section lines, evaluated at every pixel
                  row in the shared row range max(row_min 1, row_min 2) .. min(row_max 1, row_max 2);
                  row r is the sensor ray z = -tan(elev_r) * x (shown as the last major result)

Parameters
  stats_topics   list of JSON std_msgs/String topics from plane_fit_node (~/stats)
  offset_topic   std_msgs/Float64, mean x offset in metres (NaN while a plane is missing)
  angle_topic    std_msgs/Float64, theta in degrees (NaN while a plane is missing)
  cut_topic      std_msgs/Float64, axis cut offset in metres (NaN while a plane/cut is missing)
  section_offset_topic, section_angle_topic   x-z section offset (m) and angle (deg)
  section_dx_min_topic, section_dx_max_topic  min / max section dx over the shared rows (m)
"""
import math
import json
import signal
import threading
import time
import tkinter as tk

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64, String

# (key, label, formatter) in display order
ROWS = [
    ('mean_x_m', 'Mean x of plane points', lambda d: f'{d["mean_x_m"]:.3f} m'),
    ('std_x_m', 'Std dev x', lambda d: f'{d["std_x_m"] * 1000:.1f} mm'),
    ('min_x_m', 'Min / max x', lambda d: f'{d["min_x_m"]:.3f} / {d["max_x_m"]:.3f} m'),
    ('axis_cut_x_m', 'x-axis cut point', lambda d: f'{d["axis_cut_x_m"]:.3f} m'),
    ('section_x0_m', 'x-z section x at z=0', lambda d: f'{d["section_x0_m"]:.3f} m'),
    ('section_angle_deg', 'x-z section line angle', lambda d: f'{d["section_angle_deg"]:+.2f} deg'),
    ('plane_dist_m', 'Plane distance to sensor', lambda d: f'{d["plane_dist_m"]:.3f} m'),
    ('tilt_deg', 'Tilt vs. sensor axis', lambda d: f'{d["tilt_deg"]:.1f} deg'),
    ('rms_mm', 'Fit RMS', lambda d: f'{d["rms_mm"]:.1f} mm'),
    ('inliers', 'Plane inliers',
     lambda d: f'{d["inliers"]} of {d["in_range"]} ({d["inlier_ratio"] * 100:.0f} %)'),
    ('in_range', 'ROI points in x range', lambda d: f'{d["in_range"]} of {d["roi_valid"]} valid'),
    ('x_range_m', 'x range', lambda d: f'{d["x_range_m"][0]:.2f} .. {d["x_range_m"][1]:.2f} m'),
    ('normal', 'Normal (optical frame)', lambda d: ', '.join(f'{c:+.3f}' for c in d['normal'])),
    ('size_m', 'Plane patch size', lambda d: f'{d["size_m"][0]:.2f} x {d["size_m"][1]:.2f} m'),
    ('roi', 'ROI', lambda d: d['roi']),
    ('age', 'Last update', None),
]
STALE_S = 2.0


def _row_x(x0, ux, uz, k):
    """x where the section line (x0, 0) + t (ux, uz) meets the row ray z = k x."""
    den = uz - k * ux
    if abs(den) < 1e-9:
        return None
    return x0 + (k * x0 / den) * ux


def section_dx_range(d1, d2):
    """(dx_min, dx_max, row_lo, row_hi) of x2 - x1 along the shared ROI rows, or None."""
    r_lo = max(d1['roi_rows'][0], d2['roi_rows'][0])
    r_hi = min(d1['roi_rows'][1], d2['roi_rows'][1])
    if r_lo > r_hi:
        return None
    h, fov = d1['img_h'], math.radians(d1['fov_v_deg'])
    dxs = []
    for r in range(r_lo, r_hi + 1):
        k = -math.tan(((r + 0.5) / h - 0.5) * fov)   # row r: z = k x (optical y is down)
        x1 = _row_x(d1['section_x0_m'], *d1['section_dir'], k)
        x2 = _row_x(d2['section_x0_m'], *d2['section_dir'], k)
        if x1 is not None and x2 is not None:
            dxs.append(x2 - x1)
    if not dxs:
        return None
    return min(dxs), max(dxs), r_lo, r_hi


def plane_results(d1, d2):
    """(mean_x offset in m, angle between the plane normals in deg) from two stats dicts."""
    dx = d2['mean_x_m'] - d1['mean_x_m']
    n1 = [float(v) for v in d1['normal']]
    n2 = [float(v) for v in d2['normal']]
    l1 = math.sqrt(sum(v * v for v in n1))
    l2 = math.sqrt(sum(v * v for v in n2))
    c = sum(a * b for a, b in zip(n1, n2)) / (l1 * l2)
    # both normals point towards the sensor, so the sign of the dot product is meaningful
    theta = math.degrees(math.acos(max(-1.0, min(1.0, c))))
    return dx, theta


class StatsNode(Node):

    def __init__(self):
        super().__init__('vl53l9_stats_window')
        self.topics = list(self.declare_parameter(
            'stats_topics', ['/vl53l9_plane_1/stats', '/vl53l9_plane_2/stats']).value)
        offset_topic = self.declare_parameter('offset_topic', '/vl53l9_planes/mean_x_offset').value
        angle_topic = self.declare_parameter('angle_topic', '/vl53l9_planes/axis_angle_deg').value
        cut_topic = self.declare_parameter('cut_topic', '/vl53l9_planes/axis_cut_offset').value
        sec_off_topic = self.declare_parameter(
            'section_offset_topic', '/vl53l9_planes/section_offset').value
        sec_ang_topic = self.declare_parameter(
            'section_angle_topic', '/vl53l9_planes/section_angle_deg').value
        dmin_topic = self.declare_parameter(
            'section_dx_min_topic', '/vl53l9_planes/section_dx_min').value
        dmax_topic = self.declare_parameter(
            'section_dx_max_topic', '/vl53l9_planes/section_dx_max').value
        self.lock = threading.Lock()
        self.latest = [None] * len(self.topics)
        self.t_rx = [0.0] * len(self.topics)
        for i, t in enumerate(self.topics):
            self.create_subscription(String, t, lambda m, i=i: self._cb(i, m), 10)
        self.offset_pub = self.create_publisher(Float64, offset_topic, 10)
        self.angle_pub = self.create_publisher(Float64, angle_topic, 10)
        self.cut_pub = self.create_publisher(Float64, cut_topic, 10)
        self.sec_off_pub = self.create_publisher(Float64, sec_off_topic, 10)
        self.sec_ang_pub = self.create_publisher(Float64, sec_ang_topic, 10)
        self.dmin_pub = self.create_publisher(Float64, dmin_topic, 10)
        self.dmax_pub = self.create_publisher(Float64, dmax_topic, 10)
        self.create_timer(0.2, self._publish_results)

    def _cb(self, i, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.latest[i], self.t_rx[i] = d, time.time()

    def snapshot(self):
        with self.lock:
            return list(self.latest), list(self.t_rx)

    def results(self):
        """(dx_m, theta_deg) for planes 1 and 2, or None if either is missing or stale."""
        if len(self.topics) < 2:
            return None
        data, t_rx = self.snapshot()
        now = time.time()
        for d, t in zip(data[:2], t_rx[:2]):
            if (not d or not d.get('plane') or 'mean_x_m' not in d or 'normal' not in d
                    or now - t > STALE_S):
                return None
        try:
            dx, theta = plane_results(data[0], data[1])
        except (KeyError, TypeError, ValueError, ZeroDivisionError):
            return None
        cut = None
        if 'axis_cut_x_m' in data[0] and 'axis_cut_x_m' in data[1]:
            cut = data[1]['axis_cut_x_m'] - data[0]['axis_cut_x_m']
        sec_off = sec_ang = None
        if 'section_x0_m' in data[0] and 'section_x0_m' in data[1]:
            sec_off = data[1]['section_x0_m'] - data[0]['section_x0_m']
        if 'section_angle_deg' in data[0] and 'section_angle_deg' in data[1]:
            sec_ang = data[1]['section_angle_deg'] - data[0]['section_angle_deg']
        rng = None
        try:
            rng = section_dx_range(data[0], data[1])
        except (KeyError, TypeError, ValueError, IndexError):
            pass
        return dx, theta, cut, sec_off, sec_ang, rng

    def _publish_results(self):
        r = self.results()
        nan = float('nan')
        self.offset_pub.publish(Float64(data=nan if r is None else r[0]))
        self.angle_pub.publish(Float64(data=nan if r is None else r[1]))
        self.cut_pub.publish(Float64(data=nan if r is None or r[2] is None else r[2]))
        self.sec_off_pub.publish(Float64(data=nan if r is None or r[3] is None else r[3]))
        self.sec_ang_pub.publish(Float64(data=nan if r is None or r[4] is None else r[4]))
        rng = None if r is None else r[5]
        self.dmin_pub.publish(Float64(data=nan if rng is None else rng[0]))
        self.dmax_pub.publish(Float64(data=nan if rng is None else rng[1]))


def _hex(rgb):
    return '#%02x%02x%02x' % tuple(int(max(0.0, min(1.0, c)) * 255) for c in rgb[:3])


def main(args=None):
    rclpy.init(args=args)
    node = StatsNode()

    def _spin():
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass

    threading.Thread(target=_spin, daemon=True).start()
    n = len(node.topics)

    root = tk.Tk()
    root.title('VL53L9 plane fit')
    root.configure(padx=16, pady=12)
    head_font = ('TkDefaultFont', 12, 'bold')

    # ---- major results
    res = tk.Frame(root)
    res.grid(row=0, column=0, sticky='we')
    tk.Label(res, text='Mean x offset (2 - 1)', font=('TkDefaultFont', 13), anchor='w').grid(
        row=0, column=0, sticky='w', padx=(0, 24))
    dx_value = tk.Label(res, text='-', font=('TkDefaultFont', 30, 'bold'), anchor='e', width=12)
    dx_value.grid(row=0, column=1, sticky='e')
    tk.Label(res, text='Axis offset \u03b8', font=('TkDefaultFont', 13), anchor='w').grid(
        row=1, column=0, sticky='w', padx=(0, 24))
    th_value = tk.Label(res, text='-', font=('TkDefaultFont', 30, 'bold'), anchor='e', width=12)
    th_value.grid(row=1, column=1, sticky='e')
    tk.Label(res, text='x-axis cut offset (2 - 1)', font=('TkDefaultFont', 13), anchor='w').grid(
        row=2, column=0, sticky='w', padx=(0, 24))
    cut_value = tk.Label(res, text='-', font=('TkDefaultFont', 30, 'bold'), anchor='e', width=12)
    cut_value.grid(row=2, column=1, sticky='e')
    sec_label = tk.Label(res, text='x-z section dx min / max', font=('TkDefaultFont', 13),
                         anchor='w', justify='left')
    sec_label.grid(row=3, column=0, sticky='w', padx=(0, 24))
    sec_value = tk.Label(res, text='-', font=('TkDefaultFont', 22, 'bold'), anchor='e', width=17)
    sec_value.grid(row=3, column=1, sticky='e')
    state_line = tk.Label(res, text='waiting for planes ...', font=('TkDefaultFont', 10), anchor='w')
    state_line.grid(row=4, column=0, columnspan=2, sticky='w', pady=(6, 0))

    # ---- per-plane details (hidden by default)
    details = tk.Frame(root)
    shown = tk.BooleanVar(value=False)

    def toggle():
        if shown.get():
            details.grid_remove()
            btn.config(text='Show details')
        else:
            details.grid(row=2, column=0, sticky='we', pady=(8, 0))
            btn.config(text='Hide details')
        shown.set(not shown.get())

    btn = tk.Button(root, text='Show details', command=toggle)
    btn.grid(row=1, column=0, sticky='w', pady=(10, 0))

    headers, statuses, cells = [], [], []
    for j in range(n):
        h = tk.Label(details, text=node.topics[j], font=head_font, anchor='e')
        h.grid(row=0, column=j + 1, sticky='e', padx=(16, 0))
        st = tk.Label(details, text='waiting ...', font=('TkDefaultFont', 10, 'bold'), anchor='e')
        st.grid(row=1, column=j + 1, sticky='e', padx=(16, 0), pady=(0, 6))
        headers.append(h)
        statuses.append(st)
        cells.append({})
    for i, (key, label, _) in enumerate(ROWS, start=2):
        tk.Label(details, text=label, font=('TkDefaultFont', 10), anchor='w').grid(
            row=i, column=0, sticky='w')
        for j in range(n):
            v = tk.Label(details, text='-', anchor='e', width=20, font=('TkDefaultFont', 10))
            v.grid(row=i, column=j + 1, sticky='e', padx=(16, 0))
            cells[j][key] = v

    def refresh():
        data, t_rx = node.snapshot()
        now = time.time()
        states = []
        for j in range(n):
            d = data[j]
            if d is None:
                states.append(f'{node.topics[j]}: waiting')
                continue
            label = d.get('label', node.topics[j])
            headers[j].config(text=label, fg=_hex(d['color']) if 'color' in d else 'black')
            stale = now - t_rx[j] > STALE_S
            ok = d.get('plane', False) and not stale
            st_txt = 'no data' if stale else ('plane found' if ok else 'NO PLANE')
            states.append(f'{label}: {st_txt}')
            statuses[j].config(text=st_txt, fg='dark green' if ok else 'red')
            for key, _, fmt in ROWS:
                if key == 'age':
                    txt = f'{now - t_rx[j]:.1f} s ago'
                elif not d.get('plane') and key not in ('in_range', 'roi', 'x_range_m'):
                    txt = '-'
                else:
                    try:
                        txt = fmt(d)
                    except (KeyError, TypeError, ValueError, IndexError):
                        txt = '-'
                cells[j][key].config(text=txt)
        r = node.results()
        if r is None:
            dx_value.config(text='-', fg='grey')
            th_value.config(text='-', fg='grey')
            cut_value.config(text='-', fg='grey')
            sec_value.config(text='-', fg='grey')
        else:
            rng = r[5]
            if rng is None:
                sec_value.config(text='-', fg='grey')
            else:
                sec_value.config(text=f'{rng[0] * 1000:+.1f} / {rng[1] * 1000:+.1f} mm',
                                 fg='black')
            cut_value.config(text='-' if r[2] is None else f'{r[2] * 1000:+.1f} mm',
                             fg='grey' if r[2] is None else 'black')
            dx_value.config(text=f'{r[0] * 1000:+.1f} mm', fg='black')
            th_value.config(text=f'{r[1]:.2f}\u00b0', fg='black')
        for d in data[:2]:
            if d and 'section_y_m' in d:
                rows = ''
                if r is not None and r[5] is not None:
                    rows = f', rows {r[5][2]}..{r[5][3]}'
                sec_label.config(text=f'x-z section dx min / max\n(y = {d["section_y_m"]:+.3f} m{rows})')
                break
        state_line.config(text='   '.join(states),
                          fg='dark green' if r is not None else 'red')
        if rclpy.ok():
            root.after(100, refresh)
        else:
            root.destroy()

    root.after(100, refresh)
    try:
        root.mainloop()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # 2nd Ctrl+C from launch: no traceback
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
