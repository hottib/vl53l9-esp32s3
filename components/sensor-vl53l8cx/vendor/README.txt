# ST VL53L8CX ULD Vendor Files

Place the ST ULD API source files here. Download from:
  https://www.st.com/en/embedded-software/stsw-img040.html  (login required)

Required files (copy from the ULD package's Src/ and Inc/ folders):

  vl53l8cx_api.c
  vl53l8cx_api.h
  vl53l8cx_buffers.h        (large firmware blob header)
  vl53l8cx_plugin_motion_indicator.c   (optional)
  vl53l8cx_plugin_motion_indicator.h   (optional)
  vl53l8cx_plugin_detection_thresholds.c  (optional)
  vl53l8cx_plugin_detection_thresholds.h  (optional)
  vl53l8cx_plugin_xtalk.c  (optional)
  vl53l8cx_plugin_xtalk.h  (optional)

Do NOT copy platform.h or platform.c from the ST package —
those are already implemented for ESP32-S3 in ../platform/.

Once placed, rebuild with: idf.py build
The CMakeLists.txt picks up all *.c files via file(GLOB ...) automatically.
