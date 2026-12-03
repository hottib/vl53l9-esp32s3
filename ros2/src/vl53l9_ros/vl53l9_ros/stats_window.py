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
  param_nodes    nodes whose parameters the Settings window shows and edits
                 (default /vl53l9, /vl53l9_plane_1, /vl53l9_plane_2)
  pipeline_status_topic  JSON status of the driver's calibration / TNR blocks

Settings window: built from the nodes' parameter services (list / describe / get / set),
one section per node, grouped by prefix (calib., tnr., others). Values apply on Enter or when
the field loses focus; a rejected value turns the field red. External changes arrive via
/parameter_events. All service calls are asynchronous, the GUI never waits for them.
"""
import math
import json
import queue
import signal
import threading
import time
import tkinter as tk

import rclpy
from rcl_interfaces.msg import ParameterEvent, ParameterType
from rcl_interfaces.srv import DescribeParameters, GetParameters, ListParameters, SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python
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

        # ---- parameter access to the other nodes (Settings window) + pipeline status
        self.param_nodes = list(self.declare_parameter(
            'param_nodes', ['/vl53l9', '/vl53l9_plane_1', '/vl53l9_plane_2']).value)
        status_topic = self.declare_parameter(
            'pipeline_status_topic', '/vl53l9/pipeline_status').value
        self.events = queue.Queue()     # (kind, node, payload) for the Tk thread
        self._param_clients = {}
        for n in self.param_nodes:
            self._param_clients[n] = {
                'list': self.create_client(ListParameters, n + '/list_parameters'),
                'describe': self.create_client(DescribeParameters, n + '/describe_parameters'),
                'get': self.create_client(GetParameters, n + '/get_parameters'),
                'set': self.create_client(SetParameters, n + '/set_parameters'),
            }
        self.create_subscription(ParameterEvent, '/parameter_events', self._on_param_event, 50)
        self.pipeline = None
        self.t_pipeline = 0.0
        self.create_subscription(String, status_topic, self._on_pipeline, 10)

    # ------------------------------------------------ parameters (async only)
    def _on_pipeline(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.pipeline, self.t_pipeline = d, time.time()

    def pipeline_snapshot(self):
        with self.lock:
            return self.pipeline, self.t_pipeline

    def _on_param_event(self, ev):
        node = ev.node if ev.node.startswith('/') else '/' + ev.node
        if node not in self._param_clients:
            return
        for p in list(ev.new_parameters) + list(ev.changed_parameters):
            self.events.put(('value', node, (p.name, parameter_value_to_python(p.value))))

    def refresh_params(self, node):
        """list -> describe -> get, then ('loaded', node, [(name, descriptor, value)])."""
        c = self._param_clients[node]
        if not c['list'].service_is_ready():
            self.events.put(('unavailable', node, None))
            return
        req = ListParameters.Request()
        c['list'].call_async(req).add_done_callback(lambda f: self._on_list(node, f))

    def _on_list(self, node, fut):
        try:
            names = sorted(fut.result().result.names)
        except Exception as e:   # noqa: BLE001 - service went away
            self.events.put(('unavailable', node, str(e)))
            return
        req = DescribeParameters.Request(names=names)
        self._param_clients[node]['describe'].call_async(req).add_done_callback(
            lambda f: self._on_describe(node, names, f))

    def _on_describe(self, node, names, fut):
        try:
            descs = list(fut.result().descriptors)
        except Exception as e:   # noqa: BLE001
            self.events.put(('unavailable', node, str(e)))
            return
        req = GetParameters.Request(names=names)
        self._param_clients[node]['get'].call_async(req).add_done_callback(
            lambda f: self._on_get(node, names, descs, f))

    def _on_get(self, node, names, descs, fut):
        try:
            vals = [parameter_value_to_python(v) for v in fut.result().values]
        except Exception as e:   # noqa: BLE001
            self.events.put(('unavailable', node, str(e)))
            return
        self.events.put(('loaded', node, list(zip(names, descs, vals))))

    def set_param(self, node, name, ptype, value):
        """Async set; result arrives as ('set', node, (name, ok, reason))."""
        c = self._param_clients[node]['set']
        if not c.service_is_ready():
            self.events.put(('set', node, (name, False, 'node not available')))
            return
        try:
            msg = Parameter(name, Parameter.Type(ptype), value).to_parameter_msg()
        except (TypeError, ValueError) as e:
            self.events.put(('set', node, (name, False, str(e))))
            return
        fut = c.call_async(SetParameters.Request(parameters=[msg]))

        def done(f):
            try:
                r = f.result().results[0]
                self.events.put(('set', node, (name, r.successful, r.reason)))
            except Exception as e:   # noqa: BLE001
                self.events.put(('set', node, (name, False, str(e))))
        fut.add_done_callback(done)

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

# ---------------------------------------------------------------- settings UI
_SKIP = ('use_sim_time',)
_ARRAYS = (ParameterType.PARAMETER_BOOL_ARRAY, ParameterType.PARAMETER_INTEGER_ARRAY,
           ParameterType.PARAMETER_DOUBLE_ARRAY, ParameterType.PARAMETER_STRING_ARRAY)
_OK_BG, _BAD_BG = 'white', '#ffb0b0'
DRIVER = '/vl53l9'


def _fmt(v):
    if isinstance(v, (list, tuple)) or (hasattr(v, 'tolist') and not isinstance(v, str)):
        return ', '.join(_fmt(x) for x in list(v))
    if isinstance(v, float):
        return repr(v)
    return str(v)


def parse_value(ptype, text):
    """Entry text -> python value of the parameter type (ValueError if it does not fit)."""
    t = text.strip()
    if ptype == ParameterType.PARAMETER_INTEGER:
        return int(t)
    if ptype == ParameterType.PARAMETER_DOUBLE:
        return float(t)
    if ptype == ParameterType.PARAMETER_STRING:
        return text
    items = [x.strip() for x in t.split(',')] if t else []
    if ptype == ParameterType.PARAMETER_INTEGER_ARRAY:
        return [int(x) for x in items]
    if ptype == ParameterType.PARAMETER_DOUBLE_ARRAY:
        return [float(x) for x in items]
    if ptype == ParameterType.PARAMETER_BOOL_ARRAY:
        return [x.lower() in ('1', 'true', 'yes', 'on') for x in items]
    if ptype == ParameterType.PARAMETER_STRING_ARRAY:
        return items
    raise ValueError('unsupported parameter type')


# driver blocks in pipeline order (TN1641): (parameter prefix, title)
BLOCKS = (('calib', 'Calibration'), ('tnr', 'TNR'), ('r2p', 'Radial to perpendicular'),
          ('rate', 'Rate normalization'), ('conf', 'Confidence'), ('refl', 'Reflectance'))
_GROUP_ORDER = {p + '.': i for i, (p, _) in enumerate(BLOCKS)}


def _group(name):
    return name.split('.', 1)[0] + '.' if '.' in name else 'general'


def _group_key(g):
    return (_GROUP_ORDER.get(g, len(BLOCKS) + (g == 'general')), g)


class SettingsWindow:
    """Toplevel with the parameters of node.param_nodes, built from the parameter services."""

    def __init__(self, root, node):
        self.root, self.node = root, node
        self.top = None
        self.fields = {}      # (node, name) -> dict(type, var, widget, last)
        self.sections = {}    # node -> frame
        self.status = {}      # node -> label
        # prominent driver switches (shared variables with the generic fields)
        self.vars = {(DRIVER, p + '.enable'): tk.BooleanVar(value=(p == 'r2p'))
                     for p, _ in BLOCKS}
        self.vars[(DRIVER, 'tnr.flicker_enable')] = tk.BooleanVar(value=True)
        self.mode_var = tk.StringVar(value='flat_field')

    # ---- window
    def open(self):
        if self.top is not None and self.top.winfo_exists():
            self.top.deiconify()
            self.top.lift()
            return
        self.fields.clear()
        self.top = tk.Toplevel(self.root)
        self.top.title('VL53L9 settings')
        self.top.geometry('680x820')
        head = tk.Frame(self.top, padx=10, pady=8)
        head.pack(fill='x')
        big = ('TkDefaultFont', 12, 'bold')
        tk.Label(head, text='Pipeline blocks (in processing order):', anchor='w').grid(
            row=0, column=0, columnspan=3, sticky='w')
        for i, (prefix, title) in enumerate(BLOCKS):
            tk.Checkbutton(head, text=f'{i + 1}. {title}', font=big,
                           variable=self.vars[(DRIVER, prefix + '.enable')],
                           command=lambda n=prefix + '.enable': self._set_bool(DRIVER, n)).grid(
                row=1 + i // 3, column=i % 3, sticky='w', padx=(0, 14))
        tk.Checkbutton(head, text='TNR flicker correction',
                       variable=self.vars[(DRIVER, 'tnr.flicker_enable')],
                       command=lambda: self._set_bool(DRIVER, 'tnr.flicker_enable')).grid(
            row=3, column=0, columnspan=2, sticky='w')
        btns = tk.Frame(head)
        btns.grid(row=4, column=0, columnspan=3, sticky='w', pady=(6, 0))

        def trigger(name):
            return lambda: self.node.set_param(DRIVER, name, ParameterType.PARAMETER_BOOL, True)
        for text, name in (('Reset TNR memory', 'tnr.reset_memory'),
                           ('Capture flat-field', 'calib.capture_flatfield'),
                           ('Capture rate reference', 'rate.capture_reference'),
                           ('Calibrate reflectance', 'refl.capture_calibration')):
            tk.Button(btns, text=text, command=trigger(name)).pack(side='left', padx=(0, 6))
        tk.Button(btns, text='Refresh', command=self.refresh).pack(side='left')
        modes = tk.Frame(head)
        modes.grid(row=6, column=0, columnspan=3, sticky='w', pady=(4, 0))
        tk.Label(modes, text='Calibration mode:').pack(side='left')
        for val, text in (('flat_field', 'Flat-field'), ('otp', 'OTP (ST offsets)')):
            tk.Radiobutton(modes, text=text, value=val, variable=self.mode_var,
                           command=lambda: self.node.set_param(
                               DRIVER, 'calib.mode', ParameterType.PARAMETER_STRING,
                               self.mode_var.get())).pack(side='left', padx=(6, 0))
        tk.Label(head, text='Captures: keep the sensor still. Flat-field and rate reference: flat, '
                 'uniform wall / floor filling the view. Reflectance: target of known '
                 'reflectance (refl.ref_reflectance) in the centre. Rate and reflectance '
                 'need amplitude frames (firmware VL53L9_EMIT_AMPLITUDE 1).',
                 fg='grey', anchor='w', wraplength=600, justify='left').grid(
            row=7, column=0, columnspan=3, sticky='w')
        self.msg = tk.Label(head, text='', anchor='w', fg='red', wraplength=520, justify='left')
        self.msg.grid(row=5, column=0, columnspan=3, sticky='w', pady=(4, 0))

        # scrollable body
        body = tk.Frame(self.top)
        body.pack(fill='both', expand=True)
        canvas = tk.Canvas(body, highlightthickness=0)
        sb = tk.Scrollbar(body, orient='vertical', command=canvas.yview)
        self.inner = tk.Frame(canvas, padx=10)
        self.inner.bind('<Configure>',
                        lambda e: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.create_window((0, 0), window=self.inner, anchor='nw')
        canvas.configure(yscrollcommand=sb.set)
        canvas.pack(side='left', fill='both', expand=True)
        sb.pack(side='right', fill='y')

        def wheel(e):
            try:
                canvas.yview_scroll(-1 if (e.num == 4 or e.delta > 0) else 1, 'units')
            except tk.TclError:   # settings window closed
                pass
        for seq in ('<Button-4>', '<Button-5>', '<MouseWheel>'):
            self.top.bind_all(seq, wheel)

        self.sections.clear()
        for n in self.node.param_nodes:
            lf = tk.LabelFrame(self.inner, text=n, font=('TkDefaultFont', 11, 'bold'),
                               padx=6, pady=4)
            lf.pack(fill='x', pady=(8, 0))
            self.sections[n] = lf
            self.status[n] = tk.Label(lf, text='loading ...', fg='grey', anchor='w')
            self.status[n].pack(fill='x')
        self.refresh()

    def refresh(self):
        for n in self.node.param_nodes:
            if n in self.status and self.status[n].winfo_exists():
                self.status[n].config(text='loading ...', fg='grey')
            self.node.refresh_params(n)

    # ---- events from the ROS thread (called by the Tk refresh loop)
    def handle(self, kind, n, payload):
        if kind == 'value':
            name, value = payload
            self._show_value(n, name, value)
            return
        if self.top is None or not self.top.winfo_exists():
            return
        if kind == 'unavailable':
            self.status[n].config(text='node not available (press Refresh when it runs)',
                                  fg='red')
        elif kind == 'loaded':
            self._build(n, payload)
        elif kind == 'set':
            name, ok, reason = payload
            f = self.fields.get((n, name))
            if f is not None and f['entry'] is not None:
                f['entry'].config(bg=_OK_BG if ok else _BAD_BG)
            if not ok:
                self.msg.config(text=f'{n} {name}: {reason or "rejected"}')
                self._revert(n, name)
            else:
                self.msg.config(text='')

    def _build(self, n, items):
        lf = self.sections[n]
        for w in lf.winfo_children():
            if w is not self.status[n]:
                w.destroy()
        groups = {}
        for name, desc, value in items:
            if name in _SKIP or desc.read_only or desc.type in (
                    ParameterType.PARAMETER_NOT_SET, ParameterType.PARAMETER_BYTE_ARRAY):
                continue
            groups.setdefault(_group(name), []).append((name, desc, value))
        order = sorted(groups, key=_group_key)
        self.status[n].config(text=f'{sum(len(v) for v in groups.values())} parameters',
                              fg='dark green')
        for g in order:
            gf = tk.LabelFrame(lf, text=g, padx=4, pady=2)
            gf.pack(fill='x', pady=(4, 0))
            gf.columnconfigure(1, weight=1)
            for r, (name, desc, value) in enumerate(groups[g]):
                self._field(gf, r, n, name, desc, value)

    def _field(self, parent, r, n, name, desc, value):
        label = name.split('.', 1)[1] if '.' in name else name
        lab = tk.Label(parent, text=label, anchor='w')
        lab.grid(row=r, column=0, sticky='w', padx=(0, 8))
        if desc.description:
            _Tip(lab, desc.description)
        key = (n, name)
        if desc.type == ParameterType.PARAMETER_BOOL:
            var = self.vars.setdefault(key, tk.BooleanVar())
            var.set(bool(value))
            tk.Checkbutton(parent, variable=var,
                           command=lambda: self._set_bool(n, name)).grid(
                row=r, column=1, sticky='w')
            self.fields[key] = {'type': desc.type, 'var': var, 'entry': None, 'last': value}
            return
        var = tk.StringVar(value=_fmt(value))
        e = tk.Entry(parent, textvariable=var, width=28, bg=_OK_BG)
        e.grid(row=r, column=1, sticky='we')
        self.fields[key] = {'type': desc.type, 'var': var, 'entry': e, 'last': value}
        e.bind('<Return>', lambda ev: self._apply(n, name))
        e.bind('<KP_Enter>', lambda ev: self._apply(n, name))
        e.bind('<FocusOut>', lambda ev: self._apply(n, name, only_if_changed=True))

    def _set_bool(self, n, name):
        var = self.vars.get((n, name))
        if var is not None:
            self.node.set_param(n, name, ParameterType.PARAMETER_BOOL, bool(var.get()))

    def _apply(self, n, name, only_if_changed=False):
        f = self.fields.get((n, name))
        if f is None:
            return
        text = f['var'].get()
        if only_if_changed and text == _fmt(f['last']):
            return
        try:
            v = parse_value(f['type'], text)
        except ValueError as e:
            f['entry'].config(bg=_BAD_BG)
            self.msg.config(text=f'{n} {name}: {e}')
            return
        self.node.set_param(n, name, f['type'], v)

    def _revert(self, n, name):
        f = self.fields.get((n, name))
        if f is not None and f['entry'] is None:
            f['var'].set(bool(f['last']))   # checkbox: show the real value again

    def _show_value(self, n, name, value):
        key = (n, name)
        if key == (DRIVER, 'calib.mode'):
            self.mode_var.set(str(value))
        f = self.fields.get(key)
        alive = self.top is not None and self.top.winfo_exists()
        if f is not None and alive:
            f['last'] = value
            if f['entry'] is None:
                f['var'].set(bool(value))
            else:
                try:
                    editing = self.top.focus_get() is f['entry']
                except (KeyError, tk.TclError):
                    editing = False
                if not editing:
                    f['var'].set(_fmt(value))
                    f['entry'].config(bg=_OK_BG)
        elif key in self.vars:
            self.vars[key].set(bool(value))


class _Tip:
    """Minimal hover tooltip."""

    def __init__(self, widget, text):
        self.w, self.text, self.tip = widget, text, None
        widget.bind('<Enter>', self.show)
        widget.bind('<Leave>', self.hide)

    def show(self, _e):
        if self.tip:
            return
        x, y = self.w.winfo_rootx() + 20, self.w.winfo_rooty() + 20
        self.tip = tk.Toplevel(self.w)
        self.tip.wm_overrideredirect(True)
        self.tip.wm_geometry(f'+{x}+{y}')
        tk.Label(self.tip, text=self.text, bg='#ffffe0', relief='solid', bd=1,
                 wraplength=360, justify='left').pack()

    def hide(self, _e):
        if self.tip:
            self.tip.destroy()
            self.tip = None


def _ms(b):
    return f' [{b.get("ms", 0):.1f} ms]' if b.get('enable') else ''


def pipeline_text(d):
    """Display lines (one per block, pipeline order) from the driver's ~/pipeline_status."""
    c, t = d.get('calibration', {}), d.get('tnr', {})
    if c.get('mode') == 'flat_field':
        f = c.get('flatfield', {})
        on = 'ON' if c.get('enable') else 'off'
        if f.get('capturing'):
            cal = f'Flat-field capture: frame {f["capturing"][0]} / {f["capturing"][1]} - keep still'
        elif f.get('loaded'):
            cal = (f'Calibration {on} (flat-field {f.get("time", "")}): plane RMS '
                   f'{f.get("rms_before_mm")} -> {f.get("rms_after_mm")} mm at '
                   f'{f.get("plane_dist_mm")} mm, corr {f.get("corr_min_mm")}..'
                   f'{f.get("corr_max_mm")} mm')
        else:
            cal = f'Calibration {on} (flat-field): none captured yet'
        if f.get('last_capture', {}).get('ok') is False:
            cal += f'  (capture failed: {f["last_capture"].get("error")})'
        if f.get('warning'):
            cal += f'  ({f["warning"]})'
    elif c.get('loaded'):
        cal = (f'Calibration {"ON" if c.get("enable") else "off"}: loaded ({c.get("source")}), '
               f'packing {c.get("packing")}, global {c.get("global_mm")} mm, '
               f'zones {c.get("zone_min_mm")}..{c.get("zone_max_mm")} mm')
        if c.get('warning'):
            cal += f'  ({c["warning"]})'
    else:
        cal = f'Calibration {"ON" if c.get("enable") else "off"}: no OTP data yet'
    if t.get('enable'):
        tnr = (f'TNR ON (flicker {"on" if t.get("flicker_enable") else "off"}): mean counter '
               f'{t.get("mean_counter", 0):.1f} / {t.get("max_counter")}, '
               f'{t.get("frac_at_max", 0) * 100:.0f} % at max, '
               f'{t.get("motion_resets", 0)} motion resets')
    else:
        tnr = 'TNR off'
    if d.get('amplitude'):
        st = d.get('amplitude_stats') or {}
        tnr += ', amplitude used'
        if st:
            tnr += f' (p10 {st.get("p10")} / median {st.get("median")} / p90 {st.get("p90")})'
    lines = ['1. ' + cal + _ms(c), '2. ' + tnr + _ms(t)]
    r = d.get('r2p')
    if r is not None:
        if r.get('enable'):
            lines.append(f'3. Radial to perpendicular ON: centre {r.get("center_zones")} zones, '
                         f'median z {r.get("z_median_mm")} mm' + _ms(r))
        else:
            lines.append('3. Radial to perpendicular off (radial value used as depth)')
    ra = d.get('rate')
    if ra is not None:
        if not ra.get('enable'):
            txt = 'Rate normalization off'
        elif ra.get('capturing'):
            txt = f'Rate reference capture: frame {ra["capturing"][0]} / {ra["capturing"][1]} - keep still'
        elif ra.get('active'):
            txt = (f'Rate normalization ON ({ra.get("source")} reference '
                   f'{ra.get("ref_min")}..{ra.get("ref_max")}): median rate {ra.get("rate_median")} /ms')
        else:
            txt = f'Rate normalization ON but inactive: {ra.get("reason", "")}'
        lines.append('4. ' + txt + _ms(ra))
    cf = d.get('confidence', {})
    if not cf.get('enable'):
        txt = 'Confidence off (cloud all green)'
    else:
        txt = f'Confidence ON: mean {cf.get("mean") or 0:.2f}'
        if cf.get('signal'):
            txt += f' (signal from {cf["signal"]})'
        if cf.get('min_confidence'):
            txt += (f', {cf.get("frac_below_min", 0) * 100:.0f} % below '
                    f'{cf["min_confidence"]:.2f} dropped')
    lines.append('5. ' + txt + _ms(cf))
    rf = d.get('reflectance')
    if rf is not None:
        if not rf.get('enable'):
            txt = 'Reflectance off'
        elif rf.get('capturing'):
            txt = f'Reflectance calibration: frame {rf["capturing"][0]} / {rf["capturing"][1]} - keep still'
        elif rf.get('active'):
            txt = (f'Reflectance ON ({"calibrated" if rf.get("calibrated") else "NOT calibrated, relative"}): '
                   f'median {rf.get("median")}, {rf.get("below_min", 0)} below min, '
                   f'{rf.get("above_max", 0)} above max')
        else:
            txt = f'Reflectance ON but inactive: {rf.get("reason", "")}'
        lines.append('6. ' + txt + _ms(rf))
    return lines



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

    bar = tk.Frame(root)
    bar.grid(row=1, column=0, sticky='w', pady=(10, 0))
    btn = tk.Button(bar, text='Show details', command=toggle)
    btn.pack(side='left')
    settings = SettingsWindow(root, node)
    tk.Button(bar, text='Settings ...', command=settings.open).pack(side='left', padx=(8, 0))

    # ---- driver post-processing status (calibration / TNR)
    pipe = tk.Frame(root)
    pipe.grid(row=3, column=0, sticky='we', pady=(10, 0))
    pipe_lbl = tk.Label(pipe, text='no pipeline status', anchor='w', justify='left',
                        font=('TkDefaultFont', 10), fg='grey')
    pipe_lbl.pack(fill='x')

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
        pd, t_pd = node.pipeline_snapshot()
        if pd is None or now - t_pd > STALE_S:
            pipe_lbl.config(text='no pipeline status from the driver', fg='grey')
        else:
            try:
                txt = '\n'.join(pipeline_text(pd))
            except (TypeError, ValueError, KeyError):
                txt = 'pipeline status unreadable'
            pipe_lbl.config(text=txt, fg='black')
        for _ in range(200):
            try:
                kind, pn, payload = node.events.get_nowait()
            except queue.Empty:
                break
            settings.handle(kind, pn, payload)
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
