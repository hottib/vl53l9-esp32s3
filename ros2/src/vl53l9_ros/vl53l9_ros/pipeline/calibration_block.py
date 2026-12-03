"""Calibration block (TN1641 sec. 4): offset correction of the raw radial distance.

mode otp        ST OTP offsets (global S16 + 42x54 S6 map, calibration.py)
mode flat_field our flat-field correction captured on a flat surface (flatfield.py)
"""
import numpy as np

from vl53l9_ros.calibration import OtpCalibration, load_calib_file, save_calib_file
from vl53l9_ros.flatfield import FlatField, compute_flatfield
from vl53l9_ros.pipeline.base import Block, FrameCapture, FrameState


class CalibrationBlock(Block):
    NAME = 'calib'
    TITLE = 'Calibration'
    STATUS_KEY = 'calibration'
    TRIGGERS = ('capture_flatfield',)
    PARAMS = {
        'enable': (False, 'apply the calibration selected by calib.mode', None),
        'mode': ('flat_field', 'otp = ST OTP offsets (#C), flat_field = captured flat-field',
                 ('choice', ('otp', 'flat_field'))),
        'flatfield_file': ('~/.ros/vl53l9_flatfield.npy', 'flat-field correction file', None),
        'flatfield_frames': (30, 'frames averaged for a flat-field capture', ('int', 1, 1000)),
        'flatfield_max_mm': (100.0, 'zones needing a larger correction are left uncorrected',
                             ('float', 1, 1000)),
        'capture_flatfield': (False, 'set true to capture a flat-field now (resets itself)',
                              None),
        'packing': ('auto', 'S6 bit packing of the zone offsets: auto, lsb or msb',
                    ('choice', ('auto', 'lsb', 'msb'))),
        'sign': (-1.0, 'z_cal = z + sign * offset (-1 = subtract the offset)',
                 ('float', -1, 1)),
        'use_global': (True, 'apply the global offset', None),
        'use_zone': (True, 'apply the per-zone offsets', None),
        'file': ('~/.ros/vl53l9_otp_calib.bin',
                 'every received #C is saved here and loaded at start', None),
    }

    def __init__(self, pipe=None, **values):
        super().__init__(pipe, **values)
        self.otp = None
        self.flatfield = None
        self.capture = None
        self.last_capture = {}
        self._warned = ''
        self.replay = False

    # ---- data sources
    def load_files(self):
        data = load_calib_file(self.p['file'])
        if data is None:
            self.log('info', f'no OTP calibration in {self.p["file"]} yet (waits for #C)')
        else:
            self.set_otp(data, 'file')
        self.load_flatfield()

    def load_flatfield(self):
        self.flatfield = FlatField.load(self.p['flatfield_file'])
        if self.flatfield is None:
            self.log('info', f'no flat-field in {self.p["flatfield_file"]} yet')
        else:
            self.log('info', f'flat-field loaded: {self.flatfield.summary()}')

    def set_otp(self, data, source):
        try:
            cal = OtpCalibration(data, packing=self.p['packing'], source=source)
        except ValueError as e:
            self.log('error', f'bad calibration data: {e}')
            return
        self.otp = cal
        self._warned = ''
        if self.pipe is not None:
            self.pipe.reset_temporal()
        s = cal.summary()
        self.log('info', f'OTP ({source}): sensor {s["barcode"]}, global {s["global_mm"]} mm, '
                         f'packing {s["packing"]}, zones {s["zone_min_mm"]}..{s["zone_max_mm"]} mm, '
                         f'residual offset {s["residual_offset_spad"]} SPAD')

    def on_calib_line(self, data):
        """#C line from the firmware (repeated every N frames)."""
        if self.otp is not None and self.otp.data == data and self.otp.source != 'file':
            return
        if self.replay:   # a recording never overwrites the sensor's stored OTP
            self.set_otp(data, 'replay')
            return
        try:
            save_calib_file(self.p['file'], data)
        except OSError as e:
            self.log('warn', f'could not save {self.p["file"]}: {e}')
        self.set_otp(data, 'stream')

    def on_change(self, key, value):
        if key == 'capture_flatfield':
            if value:
                self.capture = FrameCapture(self.p['flatfield_frames'])
                self.log('info', f'flat-field capture: keep the sensor still on a flat surface '
                                 f'for {self.capture.n} frames')
            return
        if key == 'packing' and self.otp is not None:
            self.otp.set_packing(value)
        elif key == 'file':
            data = load_calib_file(value)
            if data is not None:
                self.set_otp(data, 'file')
        elif key == 'flatfield_file':
            self.load_flatfield()
        if key in ('enable', 'mode', 'packing', 'sign', 'use_global', 'use_zone',
                   'flatfield_file') and self.pipe is not None:
            self.pipe.reset_temporal()

    # ---- processing
    def _feed_capture(self, s: FrameState):
        if self.capture is None or not self.capture.add(mm=s.raw_mm):
            return
        cap, self.capture = self.capture, None
        self.request_param('capture_flatfield', False)
        rays = self.pipe['r2p'].rays_for(s, radial=True) if self.pipe else None
        try:
            corr, info = compute_flatfield(np.array(cap.maps['mm']), rays,
                                           self.p['flatfield_max_mm'])
        except ValueError as e:
            self.last_capture = {'ok': False, 'error': str(e)}
            self.log('error', f'flat-field capture failed: {e}')
            return
        ff = FlatField(corr, info)
        try:
            ff.save(self.p['flatfield_file'])
        except OSError as e:
            self.log('warn', f'could not save flat-field: {e}')
        self.flatfield = ff
        self.last_capture = {'ok': True}
        self.pipe.reset_temporal()
        self.log('info', f'flat-field captured: {info}')

    def bypass(self, s):
        self._feed_capture(s)
        return s

    def process(self, s):
        self._feed_capture(s)
        blk = None
        if self.p['mode'] == 'otp' and self.otp is not None:
            blk = self.otp
            s.radial = self.otp.apply(s.radial, self.p['sign'], self.p['use_global'],
                                      self.p['use_zone'])
        elif self.p['mode'] == 'flat_field' and self.flatfield is not None:
            blk = self.flatfield
            s.radial = self.flatfield.apply(s.radial)
        if blk is not None and blk.warning and blk.warning != self._warned:
            self.log('warn', blk.warning)
            self._warned = blk.warning
        s.valid = s.valid & (s.radial > 0)
        return s

    def status(self):
        d = self.otp.summary() if self.otp is not None else {'loaded': False}
        d.update({'enable': self.enabled, 'ms': round(self.last_ms, 2), 'mode': self.p['mode'],
                  'sign': self.p['sign'], 'use_global': self.p['use_global'],
                  'use_zone': self.p['use_zone'], 'file': self.p['file'],
                  'warning': self.otp.warning if self.otp is not None else ''})
        ff = self.flatfield.summary() if self.flatfield is not None else {'loaded': False}
        ff['file'] = self.p['flatfield_file']
        ff['warning'] = self.flatfield.warning if self.flatfield is not None else ''
        if self.capture is not None:
            ff['capturing'] = self.capture.progress
        ff['last_capture'] = self.last_capture
        d['flatfield'] = ff
        d['active'] = self.enabled and (
            (self.p['mode'] == 'otp' and self.otp is not None)
            or (self.p['mode'] == 'flat_field' and self.flatfield is not None))
        return d
