"""TNR block (TN1641 sec. 5): temporal noise reduction of the radial distance (tnr.py)."""
from vl53l9_ros.pipeline.base import Block
from vl53l9_ros.tnr import Tnr, TnrParams


class TnrBlock(Block):
    NAME = 'tnr'
    TITLE = 'TNR'
    STATUS_KEY = 'tnr'
    TRIGGERS = ('reset_memory',)
    PARAMS = {
        'enable': (False, 'temporal noise reduction (false = bypass)', None),
        'flicker_enable': (True, 'flicker correction: hold the shown candidate', None),
        'max_counter': (16, 'max samples in the running mean (and max score)', ('int', 1, 1000)),
        'std_factor_dist': (3.0, 'distance match gate in sigmas', ('float', 0, 100)),
        'std_factor_amp': (3.0, 'amplitude match gate in sqrt(amplitude) units',
                           ('float', 0, 100)),
        'noise_floor_mm': (2.0, 'minimum single-frame sigma (mm)', ('float', 0, 1000)),
        'noise_rel': (0.001, 'single-frame sigma relative to the distance', ('float', 0, 1)),
        'require_same_flag': (True, 'only match candidates with the same bit 15 (step)', None),
        'flicker_hysteresis': (2, 'score lead needed to switch the shown candidate',
                               ('int', 0, 1000)),
        'motion_min_counter': (4, 'min counter of the shown candidate for a motion pixel',
                               ('int', 1, 1000)),
        'motion_min_neighbors': (5, 'motion pixels in the 3x3 needed for a local reset',
                                 ('int', 1, 9)),
        'reset_memory': (False, 'set true to clear the TNR memory (resets itself to false)',
                         None),
    }

    def __init__(self, pipe=None, **values):
        super().__init__(pipe, **values)
        self.tnr = Tnr(TnrParams())
        self._sync()

    def _sync(self):
        for k in TnrParams.names():
            setattr(self.tnr.p, k, self.p['enable'] if k == 'tnr_enable' else self.p[k])

    def on_change(self, key, value):
        self._sync()
        if key == 'reset_memory':
            if value:
                self.tnr.reset_memory()
                self.request_param('reset_memory', False)
        elif key == 'enable':
            self.tnr.reset_memory()

    def reset(self):
        self.tnr.reset_memory()

    def process(self, s):
        s.radial, s.flag = self.tnr.process(s.radial, s.flag, s.amp)
        s.valid = s.valid & (s.radial > 0)
        return s

    def status(self):
        d = super().status()
        d.update(self.tnr.stats)
        d.update({'flicker_enable': self.p['flicker_enable'], 'max_counter': self.p['max_counter']})
        return d
