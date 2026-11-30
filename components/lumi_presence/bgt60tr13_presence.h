/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

/******************************************************************************
 * @file bgt60tr13_presence.h
 *
 * @brief Presence Detection (Macro + Micro) für Infineon BGT60TR13C
 *        auf ESP32 mit ESP-IDF. Reines C, header-only.
 *
 * Änderungen v3:
 *   - Linker-Fix: BGT60_TAG von `static const char*` auf `#define` geändert.
 *     `static const char*` in einem Header erzeugt bei mehreren Translation-
 *     Units (mehrere .c/.cpp die den Header includen) "multiple definition"-
 *     Linker-Fehler. #define hat keine Linkage und ist sicher.
 *   - BGT60_RANGE_RES_M (#define mit 1 GHz) vollständig entfernt.
 *     range_res_m wird jetzt ausschließlich aus cfg.f_start_hz/f_end_hz
 *     in _bgt60_calc_range_params() berechnet (range_res_m = c / (2*BW)).
 *     Damit stimmen Range-Bins und angezeigte Entfernungen immer mit der
 *     echten Sensor-Konfiguration überein.
 *   - active_bins werden bei jeder Änderung von f_start/f_end/max_range_m/
 *     min_range_bin/num_samples_per_chirp neu berechnet.
 *   - Default macro_threshold: 0.5 → 0.3 
 *   - Default micro_threshold: 0.5 → 0.2 
 *
 * API (identisch zu v1):
 *   bgt60_presence_set_malloc_free()
 *   bgt60_presence_alloc()
 *   bgt60_presence_set_callback()
 *   bgt60_presence_get_config()
 *   bgt60_presence_set_config()
 *   bgt60_presence_reset()
 *   bgt60_presence_get_bin_length()
 *   bgt60_presence_process_frame()
 *   bgt60_presence_get_state()
 *   bgt60_presence_free()
 ******************************************************************************/

#ifndef BGT60TR13_PRESENCE_H
#define BGT60TR13_PRESENCE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include "esp_log.h"

#include "dsps_fft2r.h"
#include "dsps_wind.h"


#ifdef __cplusplus
extern "C" {
#endif

#define BGT60_TAG "BGT60"

/*******************************************************************************
 * Physikalische Konstanten
 ******************************************************************************/
#define BGT60_SPEED_OF_LIGHT_MPS    3.0e8f

/* BGT60_RANGE_RES_M wurde entfernt – die Auflösung wird ausschließlich aus
 * cfg.f_start_hz / cfg.f_end_hz berechnet (siehe _bgt60_calc_range_params).
 * Damit ist kein hart codierter Wert mehr im Code. */

/** Maximale unterstützte num_samples_per_chirp (muss Zweierpotenz sein) */
#define BGT60_MAX_SAMPLES_PER_CHIRP  128u

/*******************************************************************************
 * Return-Codes
 ******************************************************************************/
#define BGT60_PRESENCE_OK           (0)
#define BGT60_PRESENCE_MEM_ERROR    (1)
#define BGT60_PRESENCE_CFG_ERROR    (2)

/*******************************************************************************
 * States
 ******************************************************************************/
typedef enum {
    BGT60_PRESENCE_STATE_ABSENCE        = 0,
    BGT60_PRESENCE_STATE_MACRO          = 1,
    BGT60_PRESENCE_STATE_MICRO          = 2,
    BGT60_PRESENCE_STATE_MACRO_IF_MICRO = 3
} bgt60_presence_state_t;

static inline const char *bgt60_presence_state_str(bgt60_presence_state_t s)
{
    switch (s) {
        case BGT60_PRESENCE_STATE_ABSENCE:        return "ABSENCE";
        case BGT60_PRESENCE_STATE_MACRO:          return "MACRO";
        case BGT60_PRESENCE_STATE_MICRO:          return "MICRO";
        case BGT60_PRESENCE_STATE_MACRO_IF_MICRO: return "MACRO_IF_MICRO";
        default:                                  return "UNKNOWN";
    }
}

/*******************************************************************************
 * Event-Struktur
 ******************************************************************************/
typedef struct {
    bgt60_presence_state_t state;
    int32_t                range_bin;
    float                  range_m;
    float                  macro_energy;
    float                  micro_energy;   /**< Bandpass-gefiltertes Atemsignal */
    uint32_t               timestamp;
} bgt60_presence_event_t;

/*******************************************************************************
 * Konfigurations-Struktur
 *
 * NEU: f_start_hz, f_end_hz ersetzen die hart codierte BGT60_BANDWIDTH_HZ.
 *      Damit wird range_res_m korrekt aus der echten Chirp-Konfiguration
 *      des Sensors berechnet und stimmt mit xensiv_bgt60trxx_conf überein.
 *
 * Typische Werte für BGT60TR13C:
 *   f_start_hz = 58.0e9f   (58 GHz)
 *   f_end_hz   = 63.5e9f   (63,5 GHz → Bandbreite 5,5 GHz → res ≈ 2,7 cm)
 *   oder für reduzierte BW:
 *   f_start_hz = 59.0e9f, f_end_hz = 61.0e9f (2 GHz → res ≈ 7,5 cm)
 *
 * NEU: frame_rate_hz – tatsächliche Framerate des Sensors [Hz].
 *      Wird benötigt um:
 *        (a) die alpha-Zeitkonstanten framerate-unabhängig als Sekunden
 *            zu konfigurieren (tau_slow_s etc.)
 *        (b) den IIR-Bandpassfilter für die Atemfrequenz korrekt zu
 *            skalieren (Koeffizient aus f_cutoff / f_frame)
 ******************************************************************************/
typedef struct {
    /* ── Chirp-Geometrie (bestimmt Range-Bins) ─────────────────────────── */
    float    f_start_hz;            /**< Startfrequenz des Chirps [Hz]       */
    float    f_end_hz;              /**< Stoppfrequenz des Chirps [Hz]       */

    /* ── Reichweite ─────────────────────────────────────────────────────── */
    float    max_range_m;           /**< Max. Erkennungsreichweite [m]       */
    uint8_t  min_range_bin;         /**< Nahfeld-Clutter-Skip                */

    /* ── Macro-Erkennung ────────────────────────────────────────────────── */
    float    macro_threshold;       /**< 0.0 sensitiv … 1.0 träge           */
    uint32_t macro_hold_time_ms;    /**< Haltezeit MACRO [ms]               */

    /* ── IIR-Zeitkonstanten (jetzt in Sekunden, framerate-unabhängig) ──── */
    float    tau_slow_s;            /**< Stationärer Hintergrund [s] (~10 s) */
    float    tau_fast_s;            /**< Kurzzeitige Bewegung    [s] (~0.1 s)*/

    /* ── Micro-Erkennung (Atemfrequenz-Bandpass) ────────────────────────── */
    float    micro_threshold;       /**< 0.0 sensitiv … 1.0 träge           */
    uint32_t micro_hold_time_ms;    /**< Haltezeit MICRO [ms]               */
    uint8_t  micro_confirm_frames;  /**< Frames bis Micro bestätigt wird    */
    /**
     * Atemfrequenz-Bandpass: 0.1 Hz – 0.5 Hz (6–30 Atemzüge/min).
     * Der Bandpass wird als Differenz zweier IIR-Tiefpässe realisiert:
     *   bp_signal = lp_low − lp_high
     *   lp_low:  Zeitkonstante tau_breath_low_s  (~2.0 s  → f_c ≈ 0.08 Hz)
     *   lp_high: Zeitkonstante tau_breath_high_s (~0.4 s  → f_c ≈ 0.4 Hz)
     * Das resultierende Bandpasssignal enthält nur den Atemfrequenzbereich.
     */
    float    tau_breath_low_s;      /**< Untere BP-Grenze  [s] (~2.0 s)     */
    float    tau_breath_high_s;     /**< Obere  BP-Grenze  [s] (~0.4 s)     */

    /* ── State-Machine-Timeouts ─────────────────────────────────────────── */
    uint32_t macro_if_micro_timeout_ms;

    /* ── Radar-Frame-Konfiguration ──────────────────────────────────────── */
    uint16_t num_samples_per_chirp; /**< Muss Zweierpotenz sein, max. 128   */
    uint16_t num_chirps_per_frame;
    float    frame_rate_hz;         /**< Tatsächliche Framerate [Hz]        */
} bgt60_presence_config_t;

/** Default-Konfiguration für BGT60TR13C mit typischer Chirp-Einstellung */
#define BGT60_PRESENCE_CONFIG_DEFAULT {             \
    .f_start_hz               = 58.0e9f,            \
    .f_end_hz                 = 63.5e9f,            \
    .max_range_m              = 3.0f,               \
    .min_range_bin            = 1,                  \
    .macro_threshold          = 2.f,               \
    .macro_hold_time_ms       = 1000,               \
    .tau_slow_s               = 10.0f,              \
    .tau_fast_s               = 0.1f,               \
    .micro_threshold          = 0.08f,              \
    .micro_hold_time_ms       = 3000,               \
    .micro_confirm_frames     = 3,                  \
    .tau_breath_low_s         = 2.0f,               \
    .tau_breath_high_s        = 0.4f,               \
    .macro_if_micro_timeout_ms = 3000,              \
    .num_samples_per_chirp    = 64,                 \
    .num_chirps_per_frame     = 32,                 \
    .frame_rate_hz            = 10.0f               \
}

/*******************************************************************************
 * IIR-Koeffizienten – werden aus Zeitkonstanten + Framerate berechnet.
 * alpha = exp(-T_frame / tau)
 * Je höher alpha, desto träger der Filter (langsamer Zeitkonstante).
 ******************************************************************************/
typedef struct {
    float alpha_slow;       /**< IIR stationärer Hintergrund               */
    float alpha_fast;       /**< IIR schnelle Bewegung                     */
    float alpha_bp_low;     /**< Atemband-Tiefpass untere Grenzfrequenz    */
    float alpha_bp_high;    /**< Atemband-Tiefpass obere Grenzfrequenz     */
} bgt60_iir_coeffs_t;

static inline bgt60_iir_coeffs_t _bgt60_calc_iir(const bgt60_presence_config_t *cfg)
{
    const float T = 1.0f / cfg->frame_rate_hz;
    bgt60_iir_coeffs_t c;
    c.alpha_slow    = expf(-T / cfg->tau_slow_s);
    c.alpha_fast    = expf(-T / cfg->tau_fast_s);
    c.alpha_bp_low  = expf(-T / cfg->tau_breath_low_s);
    c.alpha_bp_high = expf(-T / cfg->tau_breath_high_s);
    return c;
}

/*******************************************************************************
 * Interner Kontext
 ******************************************************************************/
typedef struct bgt60_presence_context_s {
    bgt60_presence_config_t   cfg;
    bgt60_iir_coeffs_t        iir;         /**< Berechnete IIR-Koeffizienten */
    bgt60_presence_state_t    state;

    /* ── Berechnete Range-Parameter (aus f_start/f_end/spc) ──────────────*/
    float    range_res_m;       /**< Entfernung pro Bin = c / (2 * BW)     */
    uint16_t active_bins;       /**< Anzahl ausgewerteter Bins              */
    uint16_t hw_max_bins;       /**< Hardware-Maximum (spc / 2)            */

    /* ── Zeitstempel für State-Machine ──────────────────────────────────*/
    uint32_t last_macro_time;
    uint32_t last_micro_time;
    uint32_t macro_if_micro_entry_time;
    uint8_t  micro_confirm_count;

    /* ── IIR-Filter-Arrays (Länge: active_bins) ──────────────────────────
     * slow_bg:     stationärer Hintergrund (Wände, Möbel)
     * fast_bg:     kurzfristige Magnetitude (Bewegung)
     * bp_low:      Tiefpass mit tau_breath_low (langsam)
     * bp_high:     Tiefpass mit tau_breath_high (schnell)
     * Bandpass = |bp_low − bp_high| → Atemfrequenzbereich               */
    float   *slow_bg;
    float   *fast_bg;
    float   *bp_low;
    float   *bp_high;

    /* ── Filter-Initialisierungs-Flag (Bias-Correction) ─────────────────
     * true  = Filter noch nicht initialisiert, erster Messwert wird direkt
     *         als Startwert gesetzt (verhindert langen Einschwingvorgang)
     * false = Normal-Betrieb                                              */
    bool     filter_initialized;

    /* ── Hann-Fenster + FFT-Puffer (im Kontext, nicht mehr statisch) ────*/
    float   *hann_window;       /**< Länge: num_samples_per_chirp           */
    float   *fft_buf;           /**< Länge: 2 * num_samples_per_chirp       */
    float   *mag_acc;           /**< Länge: num_samples_per_chirp / 2       */

    /* ── Peak für Event-Reporting ────────────────────────────────────────*/
    float    peak_macro_energy;
    float    peak_micro_energy;
    uint8_t  peak_bin;

    /* ── Allokator ───────────────────────────────────────────────────────*/
    void *(*fn_malloc)(size_t);
    void  (*fn_free)(void *);

    /* ── Callback ────────────────────────────────────────────────────────*/
    void   *callback;
    void   *callback_data;
} bgt60_presence_context_t;

typedef struct bgt60_presence_context_s *bgt60_presence_handle_t;

typedef void (*bgt60_presence_callback_t)(
    bgt60_presence_handle_t        handle,
    const bgt60_presence_event_t  *event,
    void                          *data
);

/*******************************************************************************
 * Globale Malloc/Free-Fallbacks
 ******************************************************************************/
static void *(*_bgt60_g_malloc)(size_t) = NULL;
static void  (*_bgt60_g_free)(void *)   = NULL;

static inline void bgt60_presence_set_malloc_free(
    void *(*fn_malloc)(size_t),
    void  (*fn_free)(void *))
{
    _bgt60_g_malloc = fn_malloc;
    _bgt60_g_free   = fn_free;
}

/*******************************************************************************
 * Interne Hilfsfunktion: Konfiguration validieren
 ******************************************************************************/
static inline int32_t _bgt60_validate_config(const bgt60_presence_config_t *cfg)
{
    if (!cfg) return BGT60_PRESENCE_CFG_ERROR;

    /* Frequenzen plausibel? */
    if (cfg->f_end_hz <= cfg->f_start_hz) {
        ESP_LOGE(BGT60_TAG, "f_end_hz muss > f_start_hz sein");
        return BGT60_PRESENCE_CFG_ERROR;
    }
    /* BGT60TR13C: 57–64 GHz */
    if (cfg->f_start_hz < 57.0e9f || cfg->f_end_hz > 64.5e9f) {
        ESP_LOGW(BGT60_TAG, "Frequenzbereich ausserhalb BGT60TR13C-Spezifikation");
    }

    /* num_samples_per_chirp: Zweierpotenz, max BGT60_MAX_SAMPLES_PER_CHIRP */
    uint16_t s = cfg->num_samples_per_chirp;
    if (s == 0 || s > BGT60_MAX_SAMPLES_PER_CHIRP || (s & (s - 1)) != 0) {
        ESP_LOGE(BGT60_TAG, "num_samples_per_chirp=%u muss Zweierpotenz <=128 sein", s);
        return BGT60_PRESENCE_CFG_ERROR;
    }

    /* Framerate plausibel */
    if (cfg->frame_rate_hz <= 0.0f || cfg->frame_rate_hz > 1000.0f) {
        ESP_LOGE(BGT60_TAG, "frame_rate_hz=%.1f ausserhalb [0..1000]", cfg->frame_rate_hz);
        return BGT60_PRESENCE_CFG_ERROR;
    }

    /* Zeitkonstanten: tau > 0 */
    if (cfg->tau_slow_s <= 0.0f || cfg->tau_fast_s <= 0.0f ||
        cfg->tau_breath_low_s <= 0.0f || cfg->tau_breath_high_s <= 0.0f) {
        ESP_LOGE(BGT60_TAG, "Alle tau-Parameter muessen > 0 sein");
        return BGT60_PRESENCE_CFG_ERROR;
    }

    /* Bandpass: low-Tau muss groesser als high-Tau sein
     * (groessere Zeitkonstante = niedrigere Grenzfrequenz) */
    if (cfg->tau_breath_low_s <= cfg->tau_breath_high_s) {
        ESP_LOGE(BGT60_TAG, "tau_breath_low_s muss > tau_breath_high_s sein");
        return BGT60_PRESENCE_CFG_ERROR;
    }

    return BGT60_PRESENCE_OK;
}

/*******************************************************************************
 * Interne Hilfsfunktion: Range-Parameter aus Chirp-Config berechnen
 *
 * range_res_m = c / (2 * BW)    mit BW = f_end - f_start
 * hw_max_bins = spc / 2          (nur positive Frequenzen der FFT)
 * max_bin     = min(max_range_m / range_res_m, hw_max_bins)
 * active_bins = max_bin - min_range_bin
 ******************************************************************************/
static inline void _bgt60_calc_range_params(bgt60_presence_context_t *ctx)
{
    const float bw = ctx->cfg.f_end_hz - ctx->cfg.f_start_hz;
    ctx->range_res_m  = BGT60_SPEED_OF_LIGHT_MPS / (2.0f * bw);
    ctx->hw_max_bins  = ctx->cfg.num_samples_per_chirp / 2u;

    uint16_t max_bin = (uint16_t)(ctx->cfg.max_range_m / ctx->range_res_m + 0.5f);
    if (max_bin > ctx->hw_max_bins) max_bin = ctx->hw_max_bins;

    ctx->active_bins = (max_bin > ctx->cfg.min_range_bin)
                     ? (uint16_t)(max_bin - ctx->cfg.min_range_bin) : 1u;

    ESP_LOGI(BGT60_TAG, "Range: BW=%.1f MHz, res=%.3f m, hw_max=%u Bins, "
             "active=%u Bins (%.2f m – %.2f m)",
             bw / 1e6f, ctx->range_res_m, ctx->hw_max_bins, ctx->active_bins,
             ctx->cfg.min_range_bin * ctx->range_res_m,
             (ctx->cfg.min_range_bin + ctx->active_bins) * ctx->range_res_m);
}

/*******************************************************************************
 * Interne Hilfsfunktion: Alle Heap-Buffer allokieren
 ******************************************************************************/
static inline int32_t _bgt60_alloc_buffers(bgt60_presence_context_t *ctx)
{
    const uint16_t bins = ctx->active_bins;
    const uint16_t spc  = ctx->cfg.num_samples_per_chirp;

    /* IIR-Arrays */
    ctx->slow_bg  = (float *)ctx->fn_malloc(bins * sizeof(float));
    ctx->fast_bg  = (float *)ctx->fn_malloc(bins * sizeof(float));
    ctx->bp_low   = (float *)ctx->fn_malloc(bins * sizeof(float));
    ctx->bp_high  = (float *)ctx->fn_malloc(bins * sizeof(float));

    /* FFT-Infrastruktur */
    ctx->hann_window = (float *)ctx->fn_malloc(spc * sizeof(float));
    ctx->fft_buf     = (float *)ctx->fn_malloc(2u * spc * sizeof(float));
    ctx->mag_acc     = (float *)ctx->fn_malloc((spc / 2u) * sizeof(float));

    if (!ctx->slow_bg || !ctx->fast_bg || !ctx->bp_low || !ctx->bp_high ||
        !ctx->hann_window || !ctx->fft_buf || !ctx->mag_acc) {
        /* Aufräumen bei Teilfehler */
        void (*ff)(void*) = ctx->fn_free;
        if (ctx->slow_bg)     ff(ctx->slow_bg);
        if (ctx->fast_bg)     ff(ctx->fast_bg);
        if (ctx->bp_low)      ff(ctx->bp_low);
        if (ctx->bp_high)     ff(ctx->bp_high);
        if (ctx->hann_window) ff(ctx->hann_window);
        if (ctx->fft_buf)     ff(ctx->fft_buf);
        if (ctx->mag_acc)     ff(ctx->mag_acc);
        ctx->slow_bg = ctx->fast_bg = ctx->bp_low = ctx->bp_high = NULL;
        ctx->hann_window = ctx->fft_buf = ctx->mag_acc = NULL;
        return BGT60_PRESENCE_MEM_ERROR;
    }

    memset(ctx->slow_bg,  0, bins * sizeof(float));
    memset(ctx->fast_bg,  0, bins * sizeof(float));
    memset(ctx->bp_low,   0, bins * sizeof(float));
    memset(ctx->bp_high,  0, bins * sizeof(float));

    /* Hann-Fenster + FFT-Tabelle sofort initialisieren */
    dsps_wind_hann_f32(ctx->hann_window, (int)spc);
    dsps_fft2r_init_fc32(NULL, (int)spc);

    ctx->filter_initialized = false;   /* Erster Frame löst Bias-Correction aus */
    return BGT60_PRESENCE_OK;
}

/*******************************************************************************
 * Interne Hilfsfunktion: Alle Buffer freigeben (ohne ctx selbst)
 ******************************************************************************/
static inline void _bgt60_free_buffers(bgt60_presence_context_t *ctx)
{
    void (*ff)(void*) = ctx->fn_free;
    if (ctx->slow_bg)     { ff(ctx->slow_bg);     ctx->slow_bg     = NULL; }
    if (ctx->fast_bg)     { ff(ctx->fast_bg);     ctx->fast_bg     = NULL; }
    if (ctx->bp_low)      { ff(ctx->bp_low);      ctx->bp_low      = NULL; }
    if (ctx->bp_high)     { ff(ctx->bp_high);     ctx->bp_high     = NULL; }
    if (ctx->hann_window) { ff(ctx->hann_window); ctx->hann_window = NULL; }
    if (ctx->fft_buf)     { ff(ctx->fft_buf);     ctx->fft_buf     = NULL; }
    if (ctx->mag_acc)     { ff(ctx->mag_acc);     ctx->mag_acc     = NULL; }
}

/*******************************************************************************
 * bgt60_presence_alloc
 ******************************************************************************/
static inline int32_t bgt60_presence_alloc(
    bgt60_presence_handle_t        *handle,
    const bgt60_presence_config_t  *config,
    void *(*fn_malloc)(size_t),
    void  (*fn_free)(void *))
{
    if (!handle || !config) return BGT60_PRESENCE_CFG_ERROR;
    if (!fn_malloc) fn_malloc = _bgt60_g_malloc;
    if (!fn_free)   fn_free   = _bgt60_g_free;
    if (!fn_malloc || !fn_free) return BGT60_PRESENCE_CFG_ERROR;

    int32_t vres = _bgt60_validate_config(config);
    if (vres != BGT60_PRESENCE_OK) return vres;

    bgt60_presence_context_t *ctx =
        (bgt60_presence_context_t *)fn_malloc(sizeof(bgt60_presence_context_t));
    if (!ctx) return BGT60_PRESENCE_MEM_ERROR;

    memset(ctx, 0, sizeof(bgt60_presence_context_t));
    ctx->cfg       = *config;
    ctx->fn_malloc = fn_malloc;
    ctx->fn_free   = fn_free;
    ctx->state     = BGT60_PRESENCE_STATE_ABSENCE;

    _bgt60_calc_range_params(ctx);
    ctx->iir = _bgt60_calc_iir(config);

    int32_t res = _bgt60_alloc_buffers(ctx);
    if (res != BGT60_PRESENCE_OK) { fn_free(ctx); return res; }

    *handle = ctx;

    ESP_LOGI(BGT60_TAG, "alloc OK | %.1f–%.1f GHz | res=%.3f m | "
             "%u bins | alpha_slow=%.4f alpha_fast=%.4f | "
             "bp_low=%.4f bp_high=%.4f",
             config->f_start_hz / 1e9f, config->f_end_hz / 1e9f,
             ctx->range_res_m, ctx->active_bins,
             ctx->iir.alpha_slow, ctx->iir.alpha_fast,
             ctx->iir.alpha_bp_low, ctx->iir.alpha_bp_high);
    return BGT60_PRESENCE_OK;
}

/*******************************************************************************
 * bgt60_presence_free
 ******************************************************************************/
static inline void bgt60_presence_free(bgt60_presence_handle_t handle)
{
    if (!handle) return;
    bgt60_presence_context_t *ctx = handle;
    _bgt60_free_buffers(ctx);
    ctx->fn_free(ctx);
}

/*******************************************************************************
 * bgt60_presence_set_callback
 ******************************************************************************/
static inline void bgt60_presence_set_callback(
    bgt60_presence_handle_t   handle,
    bgt60_presence_callback_t callback,
    void                     *data)
{
    if (!handle) return;
    bgt60_presence_context_t *ctx = handle;
    ctx->callback      = (void *)callback;
    ctx->callback_data = data;
}

/*******************************************************************************
 * bgt60_presence_get_config
 ******************************************************************************/
static inline int32_t bgt60_presence_get_config(
    bgt60_presence_handle_t   handle,
    bgt60_presence_config_t  *config)
{
    if (!handle || !config) return BGT60_PRESENCE_CFG_ERROR;
    *config = ((bgt60_presence_context_t *)handle)->cfg;
    return BGT60_PRESENCE_OK;
}

/*******************************************************************************
 * bgt60_presence_set_config
 * Bei Änderung von Frequenzgrenzen, spc oder min_range_bin: Buffer-Resize.
 * Bei Änderung von Zeitkonstanten oder Framerate: nur IIR-Koeffizienten neu.
 ******************************************************************************/
static inline int32_t bgt60_presence_set_config(
    bgt60_presence_handle_t        handle,
    const bgt60_presence_config_t *config)
{
    if (!handle || !config) return BGT60_PRESENCE_CFG_ERROR;

    int32_t vres = _bgt60_validate_config(config);
    if (vres != BGT60_PRESENCE_OK) return vres;

    bgt60_presence_context_t *ctx = handle;

    bool range_changed =
        (config->f_start_hz            != ctx->cfg.f_start_hz)  ||
        (config->f_end_hz              != ctx->cfg.f_end_hz)     ||
        (config->max_range_m           != ctx->cfg.max_range_m)  ||
        (config->min_range_bin         != ctx->cfg.min_range_bin)||
        (config->num_samples_per_chirp != ctx->cfg.num_samples_per_chirp);

    ctx->cfg = *config;
    ctx->iir = _bgt60_calc_iir(config);

    if (range_changed) {
        _bgt60_free_buffers(ctx);
        _bgt60_calc_range_params(ctx);
        int32_t res = _bgt60_alloc_buffers(ctx);
        if (res != BGT60_PRESENCE_OK) return res;

        ESP_LOGI(BGT60_TAG, "set_config: range resize auf %u bins, %.3f m/bin",
                 ctx->active_bins, ctx->range_res_m);
    } else {
        ESP_LOGI(BGT60_TAG, "set_config: IIR neu | alpha_slow=%.4f fast=%.4f "
                 "bp_low=%.4f bp_high=%.4f",
                 ctx->iir.alpha_slow, ctx->iir.alpha_fast,
                 ctx->iir.alpha_bp_low, ctx->iir.alpha_bp_high);
    }
    return BGT60_PRESENCE_OK;
}

/*******************************************************************************
 * bgt60_presence_reset
 ******************************************************************************/
static inline void bgt60_presence_reset(bgt60_presence_handle_t handle)
{
    if (!handle) return;
    bgt60_presence_context_t *ctx = handle;

    ctx->state                     = BGT60_PRESENCE_STATE_ABSENCE;
    ctx->last_macro_time           = 0;
    ctx->last_micro_time           = 0;
    ctx->macro_if_micro_entry_time = 0;
    ctx->micro_confirm_count       = 0;
    ctx->peak_macro_energy         = 0.0f;
    ctx->peak_micro_energy         = 0.0f;
    ctx->peak_bin                  = 0;
    ctx->filter_initialized        = false;  /* → nächster Frame: Bias-Correction */

    if (ctx->slow_bg) memset(ctx->slow_bg, 0, ctx->active_bins * sizeof(float));
    if (ctx->fast_bg) memset(ctx->fast_bg, 0, ctx->active_bins * sizeof(float));
    if (ctx->bp_low)  memset(ctx->bp_low,  0, ctx->active_bins * sizeof(float));
    if (ctx->bp_high) memset(ctx->bp_high, 0, ctx->active_bins * sizeof(float));
}

/*******************************************************************************
 * bgt60_presence_get_bin_length
 * Gibt die tatsächliche (berechnete) Entfernung pro Range-Bin zurück.
 ******************************************************************************/
static inline float bgt60_presence_get_bin_length(bgt60_presence_handle_t handle)
{
    if (!handle) return 0.0f;   /* Kein sinnvoller Fallback ohne Konfiguration */
    return ((bgt60_presence_context_t *)handle)->range_res_m;
}

/*******************************************************************************
 * bgt60_presence_get_state
 ******************************************************************************/
static inline bgt60_presence_state_t bgt60_presence_get_state(
    bgt60_presence_handle_t handle)
{
    if (!handle) return BGT60_PRESENCE_STATE_ABSENCE;
    return ((bgt60_presence_context_t *)handle)->state;
}

/*******************************************************************************
 * Interne State-Machine
 ******************************************************************************/
static inline void _bgt60_update_state_machine(
    bgt60_presence_context_t *ctx,
    int      macro_active,
    int      micro_active,
    uint32_t now_ms)
{
    switch (ctx->state) {

    case BGT60_PRESENCE_STATE_ABSENCE:
        if (macro_active) {
            ctx->state           = BGT60_PRESENCE_STATE_MACRO;
            ctx->last_macro_time = now_ms;
        }
        ctx->micro_confirm_count = 0;
        break;

    case BGT60_PRESENCE_STATE_MACRO:
        if (macro_active) {
            ctx->last_macro_time = now_ms;
        } else {
            ctx->state                     = BGT60_PRESENCE_STATE_MACRO_IF_MICRO;
            ctx->macro_if_micro_entry_time = now_ms;
            ctx->micro_confirm_count       = 0;
        }
        if ((now_ms - ctx->last_macro_time) >= ctx->cfg.macro_hold_time_ms)
            ctx->state = BGT60_PRESENCE_STATE_ABSENCE;
        break;

    case BGT60_PRESENCE_STATE_MACRO_IF_MICRO:
        if (macro_active) {
            ctx->state           = BGT60_PRESENCE_STATE_MACRO;
            ctx->last_macro_time = now_ms;
        } else if (micro_active) {
            ctx->micro_confirm_count++;
            ctx->last_micro_time = now_ms;
            if (ctx->micro_confirm_count >= ctx->cfg.micro_confirm_frames) {
                ctx->state               = BGT60_PRESENCE_STATE_MICRO;
                ctx->micro_confirm_count = 0;
            }
        } else {
            ctx->micro_confirm_count = 0;
            if ((now_ms - ctx->macro_if_micro_entry_time) >=
                    ctx->cfg.macro_if_micro_timeout_ms)
                ctx->state = BGT60_PRESENCE_STATE_ABSENCE;
        }
        break;

    case BGT60_PRESENCE_STATE_MICRO:
        if (macro_active) {
            ctx->state           = BGT60_PRESENCE_STATE_MACRO;
            ctx->last_macro_time = now_ms;
        } else if (micro_active) {
            ctx->last_micro_time = now_ms;
        } else {
            if ((now_ms - ctx->last_micro_time) >= ctx->cfg.micro_hold_time_ms)
                ctx->state = BGT60_PRESENCE_STATE_ABSENCE;
        }
        break;
    }

    if (ctx->callback) {
        bgt60_presence_event_t evt;
        evt.state        = ctx->state;
        evt.range_bin    = (int32_t)((uint32_t)ctx->peak_bin + ctx->cfg.min_range_bin);
        evt.range_m      = (float)evt.range_bin * ctx->range_res_m;
        evt.macro_energy = ctx->peak_macro_energy;
        evt.micro_energy = ctx->peak_micro_energy;
        evt.timestamp    = now_ms;
        ((bgt60_presence_callback_t)ctx->callback)(ctx, &evt, ctx->callback_data);
    }
}

/*******************************************************************************
 * bgt60_presence_process_frame
 *
 * Verarbeitungspfad:
 *
 *   ADC (uint16_t 12-bit)
 *     ↓  /2048 − 1  →  −1.0…+1.0  (DC-zentriert)
 *     ↓  × Hann-Fenster
 *     ↓  Range-FFT (dsps_fft2r_fc32, pro Chirp)
 *     ↓  Magnitude (sqrtf), nicht-kohärente Chirp-Mittelung
 *     ↓
 *     ├─ Macro: |fast_bg − slow_bg| > macro_thr
 *     │         slow/fast: IIR aus tau_slow_s / tau_fast_s
 *     │         (Bias-Correction beim 1. Frame: Startwert = Messwert)
 *     │
 *     └─ Micro (Atemfrequenz-Bandpass):
 *            lp_low  = IIR(mag, alpha_bp_low)   ← tau_breath_low_s  (träge)
 *            lp_high = IIR(mag, alpha_bp_high)  ← tau_breath_high_s (schnell)
 *            bp      = |lp_low − lp_high|        ← Differenz = Bandpass
 *            bp > micro_thr → micro_active
 *
 *     ↓  State-Machine
 *     ↓  Callback
 *
 * @param handle       Instanz-Handle
 * @param fifo_buf     uint16_t aus xensiv_bgt60trxx_get_fifo_data()
 * @param num_samples  NUM_SAMPLES_PER_FRAME (spc × cpf)
 * @param timestamp_ms xTaskGetTickCount() * portTICK_PERIOD_MS
 ******************************************************************************/
static inline int32_t bgt60_presence_process_frame(
    bgt60_presence_handle_t  handle,
    const uint16_t          *fifo_buf,
    uint32_t                 num_samples,
    uint32_t                 timestamp_ms)
{
    if (!handle || !fifo_buf) return BGT60_PRESENCE_CFG_ERROR;
    bgt60_presence_context_t *ctx = handle;

    const uint32_t spc = ctx->cfg.num_samples_per_chirp;
    const uint32_t cpf = ctx->cfg.num_chirps_per_frame;

    /* ── Schwellwert-Mapping (0…1 → physikalische Energie-Differenz) ──────
     *
     * Macro:
     *   0.0 → 0.05  (sehr sensitiv)
     *   0.5 → 0.30  (Standard)
     *   1.0 → 2.00  (sehr träge)
     *
     * Micro (Bandpass-Amplitude nach Atemfrequenz-Filterung):
     *   0.0 → 0.001  (sehr sensitiv – schwacher Atemzug reicht)
     *   0.5 → 0.010  (Standard) ???????????????????????????
     *   1.0 → 0.050  (träge) ???????????????????????????????
     *
     * HINWEIS: Micro-Schwellen sind jetzt deutlich kleiner als in v1,
     * weil das Bandpasssignal nur den Atemfrequenzanteil enthält und
     * damit schon von Natur aus kleiner ist als das Breitband-Differenz-
     * signal der alten micro_bg-Methode.                                 */
    //const float macro_thr = 0.05f + ctx->cfg.macro_threshold * 1.95f;
    //const float micro_thr = 0.001f + ctx->cfg.micro_threshold * 0.049f;
    //printf("macro_thr: %f, micro_thr: %f\n", ctx->cfg.macro_threshold, ctx->cfg.micro_threshold);

    const float macro_thr = ctx->cfg.macro_threshold;
    const float micro_thr = ctx->cfg.micro_threshold;
    /* ── Magnitude-Akkumulator nullen ─────────────────────────────────────*/
    memset(ctx->mag_acc, 0, (spc / 2u) * sizeof(float));

    /* ── Pro-Chirp: Normalisierung → Hann → FFT → Magnitude → Akkumulieren */
    for (uint32_t chirp = 0; chirp < cpf; chirp++) {

        for (uint32_t n = 0; n < spc; n++) {
            const uint32_t idx = chirp * spc + n;
            const float sample = (idx < num_samples)
                ? ((float)fifo_buf[idx] / 2048.0f - 1.0f)
                : 0.0f;
            ctx->fft_buf[2u * n]      = sample * ctx->hann_window[n]; /* Re */
            ctx->fft_buf[2u * n + 1u] = 0.0f;                         /* Im */
        }

        dsps_fft2r_fc32(ctx->fft_buf, (int)spc);
        dsps_bit_rev_fc32(ctx->fft_buf, (int)spc);

        for (uint32_t b = 0; b < spc / 2u; b++) {
            const float re = ctx->fft_buf[2u * b];
            const float im = ctx->fft_buf[2u * b + 1u];
            ctx->mag_acc[b] += sqrtf(re * re + im * im);
        }
    }

    const float inv_cpf = 1.0f / (float)cpf;

    ctx->peak_macro_energy = 0.0f;
    ctx->peak_micro_energy = 0.0f;
    ctx->peak_bin          = 0;

    int macro_active = 0;
    int micro_active = 0;

    /* ── Pro Range-Bin: IIR-Filter + Detection ─────────────────────────────*/
    for (uint16_t b = 0; b < ctx->active_bins; b++) {
        const uint32_t abs_bin = (uint32_t)b + ctx->cfg.min_range_bin;
        const float mag = ctx->mag_acc[abs_bin] * inv_cpf;

        /* ── Bias-Correction (erster Frame) ───────────────────────────────
         * Statt mit 0 zu starten und hunderte Frames einzuschwingen, werden
         * alle Filter direkt mit dem ersten Messwert initialisiert.
         * Danach verhält sich der Filter normal.
         * filter_initialized wird nach dem ersten vollständigen Bin-Durchlauf
         * auf true gesetzt (nach der Schleife). Bei b==0 ist er noch false
         * für alle Bins gleichzeitig → korrekt.                            */
        if (!ctx->filter_initialized) {
            ctx->slow_bg[b] = mag;
            ctx->fast_bg[b] = mag;
            ctx->bp_low[b]  = mag;
            ctx->bp_high[b] = mag;
            /* Noch kein Detection-Ergebnis aus dem ersten Frame */
            continue;
        }

        /* ── IIR-Filter aktualisieren ────────────────────────────────────*/
        ctx->slow_bg[b] = ctx->iir.alpha_slow * ctx->slow_bg[b]
                        + (1.0f - ctx->iir.alpha_slow) * mag;
        ctx->fast_bg[b] = ctx->iir.alpha_fast * ctx->fast_bg[b]
                        + (1.0f - ctx->iir.alpha_fast) * mag;

        /* ── Macro-Signal: Differenz schnell vs. langsam ─────────────────*/
        const float macro_sig = fabsf(ctx->fast_bg[b] - ctx->slow_bg[b]);

        /* ── Micro/Atem-Bandpass ──────────────────────────────────────────
         * Zwei IIR-Tiefpässe mit unterschiedlicher Grenzfrequenz:
         *   bp_low  folgt der Atembasislinie   (langsam, f_c ≈ 1/tau_breath_low)
         *   bp_high folgt kurzfristigen Änderungen (schnell, f_c ≈ 1/tau_breath_high)
         *
         * Beide werden auf die aktuelle Magnitude angewendet.
         * Das Differenzsignal enthält nur Frequenzanteile im Bereich
         * [f_c_low … f_c_high] = Atemfrequenzband (0.1–0.5 Hz).
         *
         * Da beide Filter auf dasselbe Eingangssignal angewendet werden,
         * ist die Differenz amplitudenmäßig klein – daher niedrigere
         * micro_thr-Werte als in v1 notwendig.                            */
        ctx->bp_low[b]  = ctx->iir.alpha_bp_low  * ctx->bp_low[b]
                        + (1.0f - ctx->iir.alpha_bp_low)  * mag;
        ctx->bp_high[b] = ctx->iir.alpha_bp_high * ctx->bp_high[b]
                        + (1.0f - ctx->iir.alpha_bp_high) * mag;

        const float micro_sig = fabsf(ctx->bp_low[b] - ctx->bp_high[b]);

        /* ── Peak-Tracking ───────────────────────────────────────────────*/
        if (macro_sig > ctx->peak_macro_energy) {
            ctx->peak_macro_energy = macro_sig;
            ctx->peak_bin          = (uint8_t)b;
        }
        if (micro_sig > ctx->peak_micro_energy)
            ctx->peak_micro_energy = micro_sig;

        /* ── Schwellenvergleich ───────────────────────────────────────────*/
        if (macro_sig > macro_thr) macro_active = 1;
        if (micro_sig > micro_thr) micro_active  = 1;
    }

    /* Erster Frame abgeschlossen → ab nächstem Frame normal filtern */
    if (!ctx->filter_initialized) {
        ctx->filter_initialized = true;
        return BGT60_PRESENCE_OK;   /* Kein Detection-Output aus erstem Frame */
    }

    _bgt60_update_state_machine(ctx, macro_active, micro_active, timestamp_ms);
    return BGT60_PRESENCE_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* BGT60TR13_PRESENCE_H */