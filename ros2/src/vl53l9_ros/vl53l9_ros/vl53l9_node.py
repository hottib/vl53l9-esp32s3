"""ROS 2 driver node: VL53L9 frames from the ESP32-S3 serial stream -> PointCloud2.

Publishes
  ~/points       sensor_msgs/PointCloud2  organized (W x H), fields x y z range, NaN = invalid
  ~/depth        sensor_msgs/Image        32FC1, range in metres (optional)
  ~/temperature  sensor_msgs/Temperature  sensor die temperature (optional)
"""
import threading
import time

import numpy as np
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2, PointField, Temperature

from vl53l9_ros.protocol import parse_line, project, to_image_order, zone_rays

_FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name='range', offset=12, datatype=PointField.FLOAT32, count=1),
]


class Vl53l9Node(Node):

    def __init__(self):
        super().__init__('vl53l9')
        p = self.declare_parameter
        self.port = p('port', '/dev/ttyACM0').value
        self.baud = p('baud', 921600).value
        self.replay_file = p('replay_file', '').value
        self.replay_fps = p('replay_fps', 5.0).value
        self.frame_id = p('frame_id', 'vl53l9_optical_frame').value
        self.fov_h = p('fov_h_deg', 55.0).value
        self.fov_v = p('fov_v_deg', 42.0).value
        self.radial = p('radial_distance', True).value
        self.flip_v = p('flip_vertical', True).value
        self.flip_h = p('flip_horizontal', False).value
        self.min_m = p('min_range_m', 0.05).value
        self.max_m = p('max_range_m', 8.0).value
        self.organized = p('organized', True).value
        self.pub_depth = p('publish_depth_image', True).value
        self.pub_temp = p('publish_temperature', True).value
        self.echo_log = p('echo_esp_log', True).value

        self.pc_pub = self.create_publisher(PointCloud2, '~/points', qos_profile_sensor_data)
        self.depth_pub = (self.create_publisher(Image, '~/depth', qos_profile_sensor_data)
                          if self.pub_depth else None)
        self.temp_pub = (self.create_publisher(Temperature, '~/temperature', 10)
                         if self.pub_temp else None)

        self._rays = None
        self._rays_key = None
        self._last_frame = None
        self._frames = 0
        self._dropped = 0
        self._stop = threading.Event()
        target = self._replay_loop if self.replay_file else self._serial_loop
        self._thread = threading.Thread(target=target, daemon=True)
        self._thread.start()
        self.create_timer(5.0, self._report)
        src = self.replay_file or f'{self.port} @ {self.baud}'
        self.get_logger().info(f'reading VL53L9 frames from {src}, publishing in {self.frame_id}')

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
        period = 1.0 / max(self.replay_fps, 0.1)
        while not self._stop.is_set():
            with open(self.replay_file, encoding='ascii', errors='replace') as fh:
                for text in fh:
                    if self._stop.is_set():
                        return
                    if self._handle_line(text):
                        time.sleep(period)

    def _handle_line(self, text: str) -> bool:
        f = parse_line(text)
        if f is None:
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
        if self._last_frame is not None and f.frame > self._last_frame + 1:
            self._dropped += f.frame - self._last_frame - 1
        self._last_frame = f.frame
        self._frames += 1

        key = (f.width, f.height)
        if self._rays_key != key:
            self._rays = zone_rays(f.width, f.height, self.fov_h, self.fov_v, self.radial)
            self._rays_key = key
            self.get_logger().info(f'frame size {f.width}x{f.height}')

        mm_img = to_image_order(f.mm, self.flip_v, self.flip_h)
        xyz, rng = project(mm_img, self._rays, self.min_m, self.max_m)

        pts = np.empty((f.height, f.width, 4), dtype=np.float32)
        pts[..., :3] = xyz
        pts[..., 3] = rng
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.fields = _FIELDS
        msg.is_bigendian = False
        msg.point_step = 16
        if self.organized:
            msg.height, msg.width = f.height, f.width
            msg.is_dense = False
            data = pts
        else:
            data = pts.reshape(-1, 4)
            data = data[np.isfinite(data[:, 3])]
            msg.height, msg.width = 1, data.shape[0]
            msg.is_dense = True
        msg.row_step = msg.point_step * msg.width
        msg.data = np.ascontiguousarray(data).tobytes()
        self.pc_pub.publish(msg)

        if self.depth_pub is not None:
            img = Image()
            img.header = msg.header
            img.height, img.width = f.height, f.width
            img.encoding = '32FC1'
            img.is_bigendian = False
            img.step = 4 * f.width
            img.data = np.ascontiguousarray(rng).tobytes()
            self.depth_pub.publish(img)

        if self.temp_pub is not None:
            t = Temperature()
            t.header = msg.header
            t.temperature = float(f.temp_c)
            self.temp_pub.publish(t)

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
