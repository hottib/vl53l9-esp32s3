"""Host post-processing pipeline in ST TN1641 block order (no ROS imports).

    Calibration -> TNR -> Radial to perpendicular -> Rate normalization -> Confidence
    -> Reflectance
"""
from vl53l9_ros.pipeline.base import Block, FrameCapture, FrameState, Pipeline
from vl53l9_ros.pipeline.calibration_block import CalibrationBlock
from vl53l9_ros.pipeline.confidence_block import COLOR_MODES, ConfidenceBlock
from vl53l9_ros.pipeline.r2p import R2PBlock, lens_rays
from vl53l9_ros.pipeline.rate import RateBlock
from vl53l9_ros.pipeline.reflectance import ReflectanceBlock
from vl53l9_ros.pipeline.tnr_block import TnrBlock

BLOCK_CLASSES = (CalibrationBlock, TnrBlock, R2PBlock, RateBlock, ConfidenceBlock,
                 ReflectanceBlock)


def build_pipeline(log=None, values=None) -> Pipeline:
    """values: {'tnr.max_counter': 8, ...} initial parameter values."""
    values = values or {}
    blocks = []
    for cls in BLOCK_CLASSES:
        own = {k.split('.', 1)[1]: v for k, v in values.items()
               if k.startswith(cls.NAME + '.') and k.split('.', 1)[1] in cls.PARAMS}
        blocks.append(cls(**own))
    pipe = Pipeline(blocks, log)
    for b in blocks:            # apply derived settings once (TNR / confidence parameter objects)
        b.on_change('__init__', None)
    return pipe


__all__ = ['Block', 'FrameCapture', 'FrameState', 'Pipeline', 'build_pipeline', 'BLOCK_CLASSES',
           'COLOR_MODES', 'lens_rays']
