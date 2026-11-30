# lumi_presence

Presence detection algorithm for the Infineon BGT60TR13C FMCW radar, used by [`lumi_radar`](../lumi_radar/README.md).

## Overview

The algorithm detects both macro and micro movements in a configurable range using the data acquired by the FMCW radar sensor.

The operation mode is configurable:

* Macro only
* Micro only
* Macro and micro
* Micro after macro

The minimum and maximum detection range can be configured, and the sensitivity of each mode can be adjusted through its threshold levels.

The component provides:

* Initialization of the presence detection algorithm
* Configuration of the algorithm parameters
* Detection of macro- and micro-movements
* Generation of presence detection events

## Usage

The component is header-only. Add it to the `REQUIRES` of the component that uses it:

```cmake
idf_component_register(
    ...
    REQUIRES lumi_presence
)
```

and include the header:

```c
#include "bgt60tr13_presence.h"
```

### Dependencies

* [`espressif/esp-dsp`](https://components.espressif.com/components/espressif/esp-dsp) `=1.3.5` (FFT and window functions: `dsps_fft2r_fc32`, `dsps_bit_rev_fc32`, `dsps_wind_hann_f32`), pulled in through `idf_component.yml`.
