/*
 * Compatibility shim: the pre-built presence library (xensiv-radar-presence.a,
 * since replaced by the header-only lumi_presence component) was compiled
 * targeting plain ESP32, so it calls dsps_fir_f32_ae32 directly.
 * On ESP32-S3 the ESP-DSP library disables that symbol (ae32_enabled=0)
 * and provides dsps_fir_f32_aes3 instead.  This file re-exposes
 * dsps_fir_f32_ae32 by forwarding to the AES3 implementation.
 */
#include "sdkconfig.h"

#ifdef CONFIG_IDF_TARGET_ESP32S3

#include "dsps_fir.h"

esp_err_t dsps_fir_f32_ae32(fir_f32_t *fir, const float *input, float *output, int len)
{
    return dsps_fir_f32_aes3(fir, input, output, len);
}

#endif /* CONFIG_IDF_TARGET_ESP32S3 */
