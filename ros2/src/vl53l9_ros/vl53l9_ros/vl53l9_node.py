"""ROS 2 driver node: VL53L9 frames from the ESP32-S3 serial stream -> PointCloud2.

The node reads the serial stream, feeds every frame through the host post-processing
pipeline (vl53l9_ros/pipeline, ST TN1641 block order) and publishes the result:

  Calibration (calib.*) -> TNR (tnr.*) -> Radial to perpendicular (r2p.*)
  -> Rate normalization (rate.*) -> Confidence (conf.*) -> Reflectance (refl.*)

Each block has its own enable parameter, live-settable parameters and an entry in
~/pipeline_status (enable, ms, key stats). All blocks except r2p are off by default.

Publishes
  ~/points           sensor_msgs/PointCloud2  organized (W x H), fields x y z range confidence
                                              reflectance rgb, NaN = invalid. rgb (packed
                                              0x00RRGGBB as float32, RViz Color Transformer RGB8)
                                              follows conf.color_mode
  ~/depth            sensor_msgs/Image        32FC1, perpendicular z in metres (r2p enabled) or
                                              the radial value (r2p bypass) (optional)
  ~/amplitude        sensor_msgs/Image        32FC1, raw amplitude (only with #A frames)
  ~/reflectance      sensor_msgs/Image        32FC1, reflectance (refl enabled and active)
  ~/temperature      sensor_msgs/Temperature  sensor die temperature (optional)
  ~/pipeline_status  std_msgs/String          JSON, one entry per block (2 Hz)

All parameters apply live (`ros2 param set /vl53l9 tnr.enable true`), except port, baud and
replay_file (restart only). Legacy names fov_h_deg, fov_v_deg and radial_distance are aliases
of r2p.fov_h_deg, r2p.fov_v_deg and r2p.enable and are kept in sync.

The OTP calibration ("#C" line, repeated by the firmware) is saved to calib.file and loaded
from there at start; #C lines from a replay_file are used but never saved.
"""
import json
import signal
import threading
import time

import numpy as np
import rclpy
from rcl_interfaces.msg import (FloatingPointRange, IntegerRange, ParameterDescriptor,
                                SetParametersResult)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2, PointField, Temperature
from std_msgs.msg import String

from vl53l9_ros.confidence import colormap, range_colormap
from vl53l9_ros.pipeline import FrameState, build_pipeline
from vl53l9_ros.protocol import parse_amp_line, parse_calib_line, parse_line, to_image_order

_FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name='range', offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name='confidence', offset=16, datatype=PointField.FLOAT32, count=1),
    PointField(name='reflectance', offset=20, datatype=PointField.FLOAT32, count=1),
    PointField(name='rgb', offset=24, datatype=PointField.FLOAT32, count=1),
]
_POINT_STEP = 28

_RESTART_ONLY = ('port', 'baud', 'replay_file')


def _frange(lo, hi, step=0.0):
    return [FloatingPointRange(from_value=float(lo), to_value=float(hi), step=float(step))]


def _irange(lo, hi):
    return [IntegerRange(from_value=int(lo), to_value=int(hi), step=1)]


def _descriptor(desc, rng, read_only=False):
    extra = {}
    if rng and rng[0] == 'float':
        extra['floating_point_range'] = _frange(rng[1], rng[2])
    elif rng and rng[0] == 'int':
        extra['integer_range'] = _irange(rng[1], rng[2])
    return ParameterDescriptor(description=desc, read_only=read_only, **extra)


# node-level parameters: name -> (default, description, range)
_PARAMS = {
    'port': ('/dev/ttyACM0', 'serial port (restart only)', None),
    'baud': (921600, 'baud rate, ignored on USB-Serial/JTAG (restart only)', None),
    'replay_file': ('', 'log file to replay instead of the port (restart only)', None),
    'replay_fps': (5.0, 'replay rate in frames/s', ('float', 0.1, 100)),
    'frame_id': ('vl53l9_optical_frame', 'frame of the cloud (optical: x right, y down)', None),
    'flip_vertical': (True, 'firmware row 0 is the bottom row (UM3683)', None),
    'flip_horizontal': (False, 'mirror columns', None),
    'min_range_m': (0.05, 'closer radial ranges are invalid', ('float', 0, 20)),
    'max_range_m': (8.0, 'further radial ranges are invalid', ('float', 0, 20)),
    'organized': (True, 'true: W x H cloud with NaN holes, false: only valid points', None),
    'publish_depth_image': (True, 'publish ~/depth', None),
    'publish_temperature': (True, 'publish ~/temperature', None),
    'echo_esp_log': (True, 'forward ESP log lines to the ROS log', None),
    # legacy aliases (kept in sync with the r2p.* parameters)
    'fov_h_deg': (55.0, 'alias of r2p.fov_h_deg', ('float', 1, 179)),
    'fov_v_deg': (42.0, 'alias of r2p.fov_v_deg', ('float', 1, 179)),
    'radial_distance': (True, 'alias of r2p.enable (true: value = distance along the ray)',
                        None),
}
_ALIASES = {'fov_h_deg': 'r2p.fov_h_deg', 'fov_v_deg': 'r2p.fov_v_deg',
            'radial_distance': 'r2p.enable'}

_ATTR = {   # node parameter -> attribute
    'replay_fps': 'replay_fps', 'frame_id': 'frame_id', 'flip_vertical': 'flip_v',
    'flip_horizontal': 'flip_h', 'min_range_m': 'min_m', 'max_range_m': 'max_m',
    'organized': 'organized', 'publish_depth_image': 'pub_depth',
    'publish_temperature': 'pub_temp', 'echo_esp_log': 'echo_log',
}


def _image(header, arr):
    img = Image()
    img.header = header
    img.height, img.width = arr.shape
    img.encoding = '32FC1'
    img.is_bigendian = False
    img.step = 4 * arr.shape[1]
    img.data = np.ascontiguousarray(arr, dtype=np.float32).tobytes()
    return img


def grey_colormap(v: np.ndarray, vmax: float) -> np.ndarray:
    """0..vmax -> black..white packed uint32, NaN -> dark red."""
    t = np.clip(np.nan_to_num(v / max(vmax, 1e-9), nan=-1.0), -1.0, 1.0)
    g = np.round(np.clip(t, 0, 1) * 255).astype(np.uint32)
    rgb = (g << 16) | (g << 8) | g
    return np.where(t < 0, np.uint32(0x600000), rgb).astype(np.uint32)


class Vl53l9Node(Node):

    def __init__(self):
        super().__init__('vl53l9')
        self._lock = threading.RLock()
        for name, (default, desc, rng) in _PARAMS.items():
            self.declare_parameter(name, default, _descriptor(desc, rng, name in _RESTART_ONLY))
        self.pipe = build_pipeline(log=self._log)
        for name, default, desc, rng in self.pipe.params():
            self.declare_parameter(name, default, _descriptor(desc, rng))
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.port, self.baud, self.replay_file = g('port'), g('baud'), g('replay_file')
        for name, attr in _ATTR.items():
            setattr(self, attr, g(name))
        # legacy alias given (e.g. old yaml) while the new name kept its default -> use alias
        for alias, target in _ALIASES.items():
            b, key = self.pipe.route(target)
            if g(alias) != _PARAMS[alias][0] and g(target) == b.PARAMS[key][0]:
                self.set_parameters([Parameter(target, value=g(alias))])
            elif g(alias) != g(target):
                self.set_parameters([Parameter(alias, value=g(target))])
        for name, *_ in self.pipe.params():
            b, key = self.pipe.route(name)
            b.p[key] = g(name)
        for b in self.pipe.blocks:
            b.on_change('__init__', None)
        self.pipe['calib'].replay = bool(self.replay_file)

        self.pc_pub = self.create_publisher(PointCloud2, '~/points', qos_profile_sensor_data)
        self.depth_pub = self.temp_pub = None
        self.amp_pub = self.create_publisher(Image, '~/amplitude', qos_profile_sensor_data)
        self.refl_pub = self.create_publisher(Image, '~/reflectance', qos_profile_sensor_data)
        self._amp_stats = None
        self._ensure_publishers()
        self.status_pub = self.create_publisher(String, '~/pipeline_status', 10)

        for b in self.pipe.blocks:
            if hasattr(b, 'load_files'):
                b.load_files()

        self._amp = None
        self._last_frame = None
        self._last_size = None
        self._frames = 0
        self._dropped = 0
        self.add_on_set_parameters_callback(self._on_set_params)

        self._stop = threading.Event()
        target = self._replay_loop if self.replay_file else self._serial_loop
        self._thread = threading.Thread(target=target, daemon=True)
        self._thread.start()
        self.create_timer(5.0, self._report)
        self.create_timer(0.5, self._publish_status)
        src = self.replay_file or f'{self.port} @ {self.baud}'
        self.get_logger().info(f'reading VL53L9 frames from {src}, publishing in {self.frame_id}; '
                               f'pipeline: {" -> ".join(self.pipe.order)}')

    def _log(self, level, msg):
        lg = self.get_logger()
        {'info': lg.info, 'warn': lg.warn, 'error': lg.error}.get(level, lg.info)(msg)

    # ----------------------------------------------------------- parameters
    def _ensure_publishers(self):
        if self.pub_depth and self.depth_pub is None:
            self.depth_pub = self.create_publisher(Image, '~/depth', qos_profile_sensor_data)
        if self.pub_temp and self.temp_pub is None:
            self.temp_pub = self.create_publisher(Temperature, '~/temperature', 10)

    def _on_set_params(self, params):
        new = {p.name: p.value for p in params}
        cur = lambda n: new[n] if n in new else self.get_parameter(n).value  # noqa: E731
        if cur('min_range_m') >= cur('max_range_m'):
            return SetParametersResult(successful=False,
                                       reason='min_range_m must be below max_range_m')
        for n, v in new.items():
            if n in _PARAMS or n == 'use_sim_time':
                continue
            b, key = self.pipe.route(n)
            if b is None:
                return SetParametersResult(successful=False, reason=f'unknown parameter {n}')
            why = b.validate(key, v)
            if why:
                return SetParametersResult(successful=False, reason=why)
        with self._lock:
            for n, v in new.items():
                if n in _ATTR:
                    setattr(self, _ATTR[n], v)
                    continue
                target = _ALIASES.get(n, n)
                b, key = self.pipe.route(target)
                if b is None:
                    continue
                b.set_param(key, v)
                # keep alias and new name equal
                other = target if n in _ALIASES else next(
                    (a for a, t in _ALIASES.items() if t == n), None)
                if other is not None and self.get_parameter(other).value != v:
                    self.pipe.pending.append((other, v))
            self._ensure_publishers()
        return SetParametersResult(successful=True)

    # ---------------------------------------------------------------- input
    def _serial_loop(self):
        import serial  # python3-serial
        waiting = False
        while not self._stop.is_set():
            try:
                ser = serial.Serial(self.port, self.baud, timeout=0.5)
            except serial.SerialException as e:
                if not waiting:
                    self.get_logger().warn(f'waiting for {self.port}: {e}')
                    waiting = True
                time.sleep(0.5)
                continue
            if waiting:
                self.get_logger().info(f'{self.port} connected')
                waiting = False
            buf = b''
            try:
                with ser:
                    ser.reset_input_buffer()
                    while not self._stop.is_set():
                        buf += ser.read(ser.in_waiting or 1)
                        while b'\n' in buf:
                            line, buf = buf.split(b'\n', 1)
                            self._handle_line(line.decode('ascii', errors='replace'))
                        if len(buf) > 65536:  # garbage without newline
                            buf = b''
            except (serial.SerialException, OSError) as e:
                self.get_logger().warn(f'{self.port} lost ({e}), reconnecting')
                waiting = True
                time.sleep(0.5)

    def _replay_loop(self):
        while not self._stop.is_set():
            with open(self.replay_file, encoding='ascii', errors='replace') as fh:
                for text in fh:
                    if self._stop.is_set():
                        return
                    if self._handle_line(text):
                        time.sleep(1.0 / max(self.replay_fps, 0.1))

    def _handle_line(self, text: str) -> bool:
        f = parse_line(text)
        if f is None:
            if '#C,' in text:
                data = parse_calib_line(text)
                if data is None:
                    self.get_logger().warn('malformed #C calibration line ignored')
                else:
                    with self._lock:
                        self.pipe['calib'].on_calib_line(data)
                return False
            if '#A,' in text:
                a = parse_amp_line(text)
                if a is not None:
                    self._amp = a
                return False
            t = text.strip()
            if t and self.echo_log and '#F,' not in t:
                self.get_logger().info(f'[esp] {t}')
            return False
        try:
            self._publish(f)
        except Exception as e:  # keep the reader thread alive
            self.get_logger().error(f'publish failed: {e}')
        return True

    # --------------------------------------------------------------- output
    def _publish(self, f):
        stamp = self.get_clock().now().to_msg()
        with self._lock:
            if self._last_frame is not None and f.frame > self._last_frame + 1:
                self._dropped += f.frame - self._last_frame - 1
            self._last_frame = f.frame
            self._frames += 1
            if self._last_size != (f.width, f.height):
                self._last_size = (f.width, f.height)
                self.get_logger().info(f'frame size {f.width}x{f.height}')
                self.pipe.reset_temporal()
            amp = self._amp
            amp = amp.amp if (amp is not None and amp.frame == f.frame
                              and amp.amp.shape == f.mm.shape) else None
            st = FrameState.from_frame(f, amp, flip_v=self.flip_v, flip_h=self.flip_h,
                                       min_range_mm=self.min_m * 1e3,
                                       max_range_mm=self.max_m * 1e3)
            st = self.pipe.run(st)
            if amp is not None:
                av = amp[f.mm > 0] if np.any(f.mm > 0) else amp.ravel()
                p10, p50, p90 = np.percentile(av, [10, 50, 90])
                self._amp_stats = {'min': int(av.min()), 'p10': int(p10), 'median': int(p50),
                                   'p90': int(p90), 'max': int(av.max())}
            img = lambda a: to_image_order(a, self.flip_v, self.flip_h)  # noqa: E731
            valid = img(st.valid)
            xyz = img(st.xyz) * 1e-3
            xyz[~valid] = np.nan
            rng = np.where(valid, img(st.radial) * 1e-3, np.nan).astype(np.float32)
            depth = np.where(valid, img(st.z) * 1e-3, np.nan).astype(np.float32)
            conf = np.where(valid, img(st.confidence), np.nan).astype(np.float32)
            refl = (np.where(valid, img(st.reflectance), np.nan).astype(np.float32)
                    if st.reflectance is not None else None)
            mode = self.pipe['conf'].p['color_mode']
            if mode == 'confidence':
                rgb = colormap(conf)
            elif mode == 'range':
                rgb = range_colormap(rng)
            elif mode == 'reflectance':
                rgb = (grey_colormap(refl, self.pipe['refl'].p['display_max'])
                       if refl is not None else np.full(rng.shape, 0x808080, dtype=np.uint32))
            else:
                rgb = np.full(rng.shape, 0xFFFFFF, dtype=np.uint32)
            amp_img = img(amp.astype(np.float32)) if amp is not None else None
            frame_id, organized = self.frame_id, self.organized
            depth_pub = self.depth_pub if self.pub_depth else None
            temp_pub = self.temp_pub if self.pub_temp else None

        pts = np.empty((f.height, f.width, 7), dtype=np.float32)
        pts[..., :3] = xyz
        pts[..., 3] = rng
        pts[..., 4] = conf
        pts[..., 5] = refl if refl is not None else np.nan
        pts[..., 6] = np.ascontiguousarray(rgb, dtype=np.uint32).view(np.float32)
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.fields = _FIELDS
        msg.is_bigendian = False
        msg.point_step = _POINT_STEP
        if organized:
            msg.height, msg.width = f.height, f.width
            msg.is_dense = False
            data = pts
        else:
            data = pts.reshape(-1, pts.shape[-1])
            data = data[np.isfinite(data[:, 3])]
            msg.height, msg.width = 1, data.shape[0]
            msg.is_dense = True
        msg.row_step = msg.point_step * msg.width
        msg.data = np.ascontiguousarray(data).tobytes()
        self.pc_pub.publish(msg)

        if amp_img is not None:
            self.amp_pub.publish(_image(msg.header, amp_img))
        if refl is not None:
            self.refl_pub.publish(_image(msg.header, refl))
        if depth_pub is not None:
            depth_pub.publish(_image(msg.header, depth))
        if temp_pub is not None:
            t = Temperature()
            t.header = msg.header
            t.temperature = float(f.temp_c)
            temp_pub.publish(t)

    def _publish_status(self):
        with self._lock:
            pending, self.pipe.pending = self.pipe.pending, []
        if pending:
            last = dict(pending)            # latest value per name
            self.set_parameters([Parameter(n, value=v) for n, v in last.items()])
        with self._lock:
            status = self.pipe.status()
            amp = self._amp
            status.update({
                'frame': self._last_frame,
                'size': self._last_size,
                'amplitude': amp is not None and amp.frame == self._last_frame,
                'amplitude_stats': self._amp_stats,
            })
        self.status_pub.publish(String(data=json.dumps(status)))

    def _report(self):
        if self._frames == 0:
            self.get_logger().warn('no frames received in the last 5 s')
        else:
            self.get_logger().info(
                f'{self._frames / 5.0:.1f} fps, last frame #{self._last_frame}, '
                f'{self._dropped} dropped (sensor counter)')
        self._frames = 0

    def destroy_node(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Vl53l9Node()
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
