# alt: idf_component_register(INCLUDE_DIRS ".")

# components/lumi_presence/CMakeLists.txt
#
# VORHER:
#   add_prebuilt_library(libprebuilt "xensiv-radar-presence.a" ...)
#   target_link_libraries(... INTERFACE libprebuilt)
#
# JETZT:
#   Nur noch Header-Verzeichnis + esp-dsp Dependency.
#   bgt60tr13_presence.h ist header-only (static inline) – keine .a nötig.
#   esp-dsp liefert: dsps_fft2r_fc32, dsps_bit_rev_fc32, dsps_wind_hann_f32

idf_component_register(
    INCLUDE_DIRS "."
    REQUIRES     espressif__esp-dsp
)
