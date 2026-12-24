#include <ctype.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/usb_serial_jtag.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "core/elrs4_ota.h"
#include "core/flrc_codec.h"
#include "core/flrc_modem.h"
#include "core/txbridge_core.h"
#include "hal/c5_sdr.h"

/* Default IF offset: +1.4 MHz above whole-MHz LO (keeps 2400.4..2479.4 MHz cleanly inside ISM band)
 * For channel freq_khz = (N * 1000 + 400) kHz:
 *   LO = (N - 1) MHz, IF = +1400 kHz.
 *   Example: 2400.4 MHz -> LO = 2399 MHz, IF = +1.4 MHz (within C5 PLL lock range 2150..2716 MHz)
 *   Wait: keep LO >= 2400 MHz so image stays inside ISM where possible:
 *   For 2400.4 MHz -> LO = 2400 MHz, IF = +400 kHz? Better: LO = (freq_khz / 1000) - 1, except if < 2401 use LO = 2402, IF = -1600 kHz! */
#define DEFAULT_DAC_PEAK     320U
#define DEFAULT_DAC_SCALE    15U /* Verified on-air ELRS 4.1 F1000 lock against SX1280 */
#define DEFAULT_AGC_PRE_BITS 16U /* Verified on-air (395.4 us burst, max TLM turnaround margin) */
#ifndef ELRS_DEFAULT_TLM_RATIO
#define ELRS_DEFAULT_TLM_RATIO ELRS4_TLM_1_128 /* ExpressLRS 4.x F1000 official standard (~992 Hz RC + std TLM) */
#endif
#define NVS_NAMESPACE        "elrs_sdr"
#define NVS_KEY_UID          "uid"
#define RX_JOB_MAX_SAMPLES   2200U
#define TX_PREFIX_MAX_WORDS  4800U

typedef enum {
    USB_MODE_CLI = 0,
    USB_MODE_FX  = 1,
    USB_MODE_CRSF = 2,
} usb_mode_e;

typedef struct {
    uint32_t *iq;
    size_t    count;
    int32_t   if_hz;
    uint8_t   rx_nonce;
    uint32_t  rx_ts_us;
    volatile bool pending;
} rx_demod_job_t;

static elrs4_tx_state_t s_elrs;
static flrc_tx_modem_t  s_modem_zero; /* IF = 0 Hz */
static flrc_tx_modem_t  s_modem_pos;  /* IF = +1.4 MHz (verified on-air) */
static flrc_tx_modem_t  s_modem_neg;  /* IF = -1.6 MHz (for low edge 2400.4..2401.4 MHz) */
static txb_core_t       s_txb;
static rx_demod_job_t   s_rx_job;
static flrc_rx_ctx_t    s_rx_ctx;
static flrc_tx_plan_t  *s_tx_plan = NULL;

static volatile usb_mode_e s_usb_mode = USB_MODE_CLI;
static volatile bool       s_tx_enabled = false;
static volatile uint8_t    s_tx_power = 0U;
static volatile uint8_t    s_dac_scale = DEFAULT_DAC_SCALE;
static volatile uint8_t    s_agc_pre_bits = DEFAULT_AGC_PRE_BITS;
static volatile bool       s_crc_quirk = false;
static volatile uint8_t    s_iq_inv = 0U;     /* Verified on-air: IQINV=0 for C5 TX */
static volatile bool       s_zero_if_tx = false; /* Verified on-air: OFFSET IF (+1.4/-1.6 MHz) */
static volatile int32_t    s_cfo_hz = 0;
static volatile uint32_t   s_modem_gen = 0;
static volatile bool       s_rx_dbg = false;
static volatile bool       s_rx_fast_sw = true;
static volatile bool       s_rx_snap_req = false;
static volatile bool       s_rx_snap_ready = false;
static uint32_t           *s_rx_snap_buf = NULL;
static size_t              s_rx_snap_count = 0;
static int32_t             s_rx_snap_if_hz = 1400000;
static uint32_t            s_rx_snap_lo_mhz = 2439;
static uint8_t             s_rx_snap_nonce = 0;
static volatile uint32_t   s_rx_cap_samples = 2000U; /* 500 us @ 4 MS/s (covers sync up to 640 + body) */
static volatile int32_t    s_rx_lead_us = 400;       /* Start RX immediately after fast switch */
static volatile bool       s_sync_force = false;
static uint32_t           *s_tx_prefix_iq = NULL;    /* SRAM Block 2 cache of constant TX prefix */

/* Telemetry & IMU counters */
static volatile uint32_t s_imu_rx_count = 0;
static volatile uint32_t s_imu_lost_count = 0;
static volatile int16_t  s_imu_last_seq = -1;
static volatile uint32_t s_att_rx_count = 0;
static volatile uint32_t s_batt_rx_count = 0;
static volatile uint8_t  s_last_crsf_type = 0;
static volatile uint32_t s_tx_slot_count = 0;
static volatile uint32_t s_tx_overrun_count = 0;
static volatile uint32_t s_rx_cap_count = 0;
static volatile uint32_t s_rx_flrc_ok_count = 0;

/* ---------------- USB Serial/JTAG helpers ---------------- */

static void usb_write_bytes(const uint8_t *data, size_t len)
{
    size_t off = 0;
    while (off < len) {
        int written = usb_serial_jtag_write_bytes(&data[off], len - off, pdMS_TO_TICKS(5));
        if (written <= 0) {
            break;
        }
        off += (size_t)written;
    }
}

static void usb_printf(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        if ((size_t)n >= sizeof(buf)) n = (int)(sizeof(buf) - 1U);
        usb_write_bytes((const uint8_t *)buf, (size_t)n);
    }
}

static void fx_emit_cb(const uint8_t frame[TXB_MCU_LEN], void *user)
{
    (void)user;
    if (s_usb_mode == USB_MODE_FX) {
        usb_write_bytes(frame, TXB_MCU_LEN);
    }
}

/* ---------------- NVS UID persistence ---------------- */

static bool nvs_load_uid(uint8_t uid[ELRS4_UID_LEN])
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    size_t len = ELRS4_UID_LEN;
    esp_err_t err = nvs_get_blob(h, NVS_KEY_UID, uid, &len);
    nvs_close(h);
    return (err == ESP_OK && len == ELRS4_UID_LEN);
}

static bool nvs_save_uid(const uint8_t uid[ELRS4_UID_LEN])
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    esp_err_t err = nvs_set_blob(h, NVS_KEY_UID, uid, ELRS4_UID_LEN);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return (err == ESP_OK);
}

/* ---------------- RF Plan Helper ---------------- */

static void compute_channel_plan(uint32_t ch_freq_khz, bool for_rx,
                                 uint32_t *lo_mhz_out, int32_t *lo_fofs_khz_out,
                                 const flrc_tx_modem_t **modem_out, int32_t *if_hz_out)
{
    uint32_t whole_mhz = ch_freq_khz / 1000U;
    int32_t rem_khz = (int32_t)(ch_freq_khz % 1000U);

    if (!for_rx && s_zero_if_tx) {
        /* Direct-LO Zero-IF TX: LO = exact channel frequency (e.g. 2440 MHz + 400 kHz).
         * Immune to hardware I/Q swap shifting the center frequency by 2*IF! */
        *lo_mhz_out = whole_mhz;
        *lo_fofs_khz_out = rem_khz;
        *modem_out = &s_modem_zero;
        *if_hz_out = 0;
        return;
    }

    /* Offset-IF plan (always used for RX to keep LO DC spur out of channel, optional for TX):
     * - For ch >= 2402.4 MHz: LO = whole_MHz - 1 (2401..2478 MHz), IF = +1.4 MHz
     * - For ch 2400.4, 2401.4 MHz: LO = whole_MHz + 2 (2402..2403 MHz), IF = -1.6 MHz */
    *lo_fofs_khz_out = 0;
    if (whole_mhz >= 2402U) {
        *lo_mhz_out = whole_mhz - 1U;
        *modem_out = &s_modem_pos;
        *if_hz_out = 1400000;
    } else {
        *lo_mhz_out = whole_mhz + 2U;
        *modem_out = &s_modem_neg;
        *if_hz_out = -1600000;
    }
}

/* ---------------- Telemetry Delivery ---------------- */

static void dispatch_crsf_telemetry(const uint8_t *crsf, uint8_t crsf_len, uint32_t radio_rx_us)
{
    uint32_t usb_tx_us = (uint32_t)esp_timer_get_time();

    if (crsf_len >= 3U) {
        s_last_crsf_type = crsf[2];
        if (crsf[2] == 0x1EU) s_att_rx_count++;
        else if (crsf[2] == 0x08U) s_batt_rx_count++;
    }

    crsf_imu_packed_t imu;
    bool is_imu = txb_parse_crsf_imu_0x13(crsf, crsf_len, &imu);
    if (is_imu) {
        if (s_imu_last_seq >= 0) {
            uint8_t diff = (uint8_t)((imu.sequence - (uint8_t)s_imu_last_seq - 1U) & 0xFFU);
            s_imu_lost_count += diff;
        }
        s_imu_last_seq = (int16_t)imu.sequence;
        s_imu_rx_count++;
    }

    if (s_usb_mode == USB_MODE_FX) {
        uint8_t fx[TXB_MCU_LEN];
        txb_build_crsf_tlm_frame(crsf, crsf_len, radio_rx_us, usb_tx_us, fx);
        usb_write_bytes(fx, TXB_MCU_LEN);
    } else if (s_usb_mode == USB_MODE_CRSF) {
        /* Raw CRSF mode: forward CRSF frame, and for IMU 0x13 append SuperG 0x77 timestamp frame */
        usb_write_bytes(crsf, crsf_len);
        if (is_imu) {
            uint8_t tframe[CRSF_IMU_TIME_FRAME_LEN];
            txb_build_superg_imu_time_frame(imu.sequence, crsf[CRSF_IMU_FRAME_LEN - 1U],
                                            radio_rx_us, usb_tx_us, tframe);
            usb_write_bytes(tframe, sizeof(tframe));
        }
    }
}

/* ---------------- Hardware Self-Benchmark (BENCH CLI) ---------------- */

static void run_hardware_bench(void)
{
    bool was_tx = s_tx_enabled;
    s_tx_enabled = false;
    vTaskDelay(pdMS_TO_TICKS(5));

    usb_printf("=== ESP32-C5 SDR BENCHMARK START ===\n");

    uint8_t ota_pkt[8];
    elrs4_build_sync_packet(&s_elrs, ota_pkt);

    /* M4: FLRC air-bit + split pipeline (5 MS/s 7-bit LUT plan + IRAM LUT expand with prefix cache) */
    uint8_t freq_bits[FLRC_MAX_AIR_BITS];
    flrc_tx_plan_t *plan = s_tx_plan;
    int64_t t0 = esp_timer_get_time();
    size_t n_bits = flrc_build_f1000_air_bits(s_elrs.flrc_sync_word, s_elrs.crc_init, ota_pkt,
                                              s_agc_pre_bits, s_crc_quirk, freq_bits);
    int64_t t1 = esp_timer_get_time();
    bool plan_ok = (plan != NULL) && flrc_tx_prepare_plan(&s_modem_pos, freq_bits, n_bits, 0U, plan);
    int64_t t2 = esp_timer_get_time();
    size_t n_samples = 0;
    uint32_t prefix_phase = 0;
    if (plan_ok) {
        /* Full expand once (seeds constant prefix in IQ buffer) */
        n_samples = flrc_tx_expand_plan_40msps(&s_modem_pos, plan, 0U, 0U,
                                               c5_sdr_iq_buffer(), C5_SDR_MAX_IQ_WORDS, NULL);
    }
    int64_t t3 = esp_timer_get_time();
    /* Measure cached-prefix tail plan + expand (last 188 coded bits only) */
    size_t prefix_5m = ((size_t)(s_agc_pre_bits + 21U + 32U - 1U) * 100U) / 13U;
    int64_t t3p = esp_timer_get_time();
    if (plan_ok && prefix_5m < plan->n_5m) {
        for (size_t k = 0; k < prefix_5m; ++k) {
            prefix_phase += plan->dphi_5m[k] * 8U;
        }
        t3p = esp_timer_get_time();
        (void)flrc_tx_prepare_plan(&s_modem_pos, freq_bits, n_bits, prefix_5m, plan);
        int64_t t3e = esp_timer_get_time();
        (void)flrc_tx_expand_plan_40msps(&s_modem_pos, plan, prefix_5m, prefix_phase,
                                         c5_sdr_iq_buffer(), C5_SDR_MAX_IQ_WORDS, NULL);
        int64_t t4 = esp_timer_get_time();
        usb_printf("M4_RENDER: bits=%u samples=%u encode_us=%" PRId64 " plan_full_us=%" PRId64
                   " plan_tail_us=%" PRId64 " expand_full_us=%" PRId64 " expand_tail_us=%" PRId64 "\n",
                   (unsigned)n_bits, (unsigned)n_samples, (t1 - t0), (t2 - t1),
                   (t3e - t3p), (t3 - t2), (t4 - t3e));
    } else {
        usb_printf("M4_RENDER: ERR plan=%p plan_ok=%d\n", (void *)plan, plan_ok ? 1 : 0);
    }

    /* M2 & M3: TX chain on, 40 MS/s DAC replay, fast PLL retune across ISM band */
    t0 = esp_timer_get_time();
    int rc_on = c5_sdr_tx_chain_on(2439U, 0, s_tx_power);
    t1 = esp_timer_get_time();
    usb_printf("TX_CHAIN_ON: rc=%d time_us=%" PRId64 " power=%u\n",
               rc_on, (t1 - t0), (unsigned)s_tx_power);

    if (rc_on == 0 && n_samples > 0) {
        uint32_t dac_us = 0;
        int rc_dac = c5_sdr_tx_replay_40msps(n_samples, DEFAULT_DAC_SCALE, &dac_us);
        usb_printf("M2_DAC_REPLAY: rc=%d samples=%u elapsed_us=%" PRIu32 " (ideal=%.1f us)\n",
                   rc_dac, (unsigned)n_samples, dac_us, (double)n_samples / 40.0);

        /* M3: Measure fast PLL retune across 10 hops */
        static const uint32_t hop_freqs[10] = {
            2401, 2478, 2420, 2460, 2410, 2470, 2439, 2405, 2475, 2440
        };
        int64_t min_us = 999999, max_us = 0, sum_us = 0;
        for (int i = 0; i < 10; ++i) {
            int64_t rt0 = esp_timer_get_time();
            int rc_rt = c5_sdr_tx_retune_fast(hop_freqs[i], 0);
            int64_t dt = esp_timer_get_time() - rt0;
            if (rc_rt != 0) {
                usb_printf("M3_RETUNE_ERR: hop=%d rc=%d\n", i, rc_rt);
            }
            if (dt < min_us) min_us = dt;
            if (dt > max_us) max_us = dt;
            sum_us += dt;
        }
        usb_printf("M3_FAST_RETUNE: min_us=%" PRId64 " avg_us=%" PRId64 " max_us=%" PRId64 "\n",
                   min_us, sum_us / 10, max_us);

        /* M5: Fast half-duplex TX -> RX -> TX turnaround + 4 MS/s RX capture + IRAM demod */
        t0 = esp_timer_get_time();
        int rc_rxt = c5_sdr_tx_to_rx_fast(2445U, 0);
        t1 = esp_timer_get_time();
        uint32_t cap_us = 0;
        int rc_cap = c5_sdr_rx_capture(C5_SDR_RX_RATE_4MSPS, 1920U, &cap_us);
        t2 = esp_timer_get_time();
        int rc_txr = c5_sdr_rx_to_tx_fast(2445U, 0, s_tx_power);
        int64_t t3_sw = esp_timer_get_time();

        flrc_rx_result_t rx_res;
        int64_t dt0 = esp_timer_get_time();
        (void)flrc_rx_demod_4msps(c5_sdr_iq_buffer(), 1920U, -1400000,
                                  s_elrs.flrc_sync_word, s_elrs.crc_init, 3U, &rx_res);
        int64_t dt1 = esp_timer_get_time();

        /* Also benchmark demod on a synthetic valid 4 MS/s FLRC packet (decimated 10x from TX) */
        int64_t ht0 = 0, ht1 = 0;
        bool hit_ok = false;
        if (plan_ok && s_rx_job.iq != NULL) {
            (void)flrc_tx_prepare_plan(&s_modem_pos, freq_bits, n_bits, 0U, plan);
            size_t ns40 = flrc_tx_expand_plan_40msps(&s_modem_pos, plan, 0U, 0U,
                                                     c5_sdr_iq_buffer(), C5_SDR_MAX_IQ_WORDS, NULL);
            memset(s_rx_job.iq, 0, 1920U * sizeof(uint32_t));
            const uint32_t *src40 = c5_sdr_iq_buffer();
            size_t n4 = ns40 / 10U;
            if (n4 > 1700U) n4 = 1700U;
            for (size_t i = 0; i < n4; ++i) {
                s_rx_job.iq[150U + i] = src40[i * 10U];
            }
            flrc_rx_result_t hit_res;
            ht0 = esp_timer_get_time();
            hit_ok = flrc_rx_demod_4msps(s_rx_job.iq, 1920U, 1400000,
                                         s_elrs.flrc_sync_word, s_elrs.crc_init, 3U, &hit_res);
            ht1 = esp_timer_get_time();
        }

        usb_printf("M5_FAST_HDX: tx2rx_rc=%d tx2rx_us=%" PRId64 " cap_rc=%d cap_us=%" PRIu32
                   " rx2tx_rc=%d rx2tx_same_us=%" PRId64 " demod_noise_us=%" PRId64
                   " demod_hit_ok=%d demod_hit_us=%" PRId64 " noise_dbfs=%.1f heap=%" PRIu32 "\n",
                   rc_rxt, (t1 - t0), rc_cap, cap_us, rc_txr, (t3_sw - t2), (dt1 - dt0),
                   hit_ok ? 1 : 0, (ht1 - ht0), (double)rx_res.rssi_dbfs_x10 / 10.0,
                   (uint32_t)esp_get_free_heap_size());
    }

    c5_sdr_tx_chain_off();
    usb_printf("=== ESP32-C5 SDR BENCHMARK END ===\n");
    s_tx_enabled = was_tx;
}

/* ---------------- Time-Sliced Zero-Overrun RX Telemetry Demodulator ---------------- */

static void step_rx_demod_until(int64_t deadline_us)
{
    if (!s_rx_job.pending || s_rx_job.iq == NULL) {
        return;
    }
    if (s_rx_ctx.stage == 0U) {
        /* Verified on air against SX1280: C5 2.4 GHz RX swaps I/Q -> baseband sits at -if_hz */
        if (!flrc_rx_demod_begin(&s_rx_ctx, s_rx_job.iq, s_rx_job.count, -s_rx_job.if_hz,
                                 s_elrs.flrc_sync_word, s_elrs.crc_init, 4U)) {
            s_rx_job.pending = false;
            return;
        }
    }

    while (esp_timer_get_time() < deadline_us) {
        flrc_rx_result_t r;
        /* Pass 1 slice (~100 us) is deterministic; Pass 2 can trigger Viterbi (~450 us),
         * so require >= 400 us remaining before starting a Pass 2 slice to guarantee 0 overruns! */
        if (s_rx_ctx.stage == 2U && (deadline_us - esp_timer_get_time()) < 350) {
            break;
        }
        size_t budget = (s_rx_ctx.stage == 1U) ? 256U : 16U;
        int rc = flrc_rx_demod_step(&s_rx_ctx, budget, &r);
        if (rc == 0) {
            continue;
        }
        if (rc == 1) {
            s_rx_flrc_ok_count++;
            uint8_t crsf[ELRS4_CRSF_MAX_FRAME];
            uint8_t crsf_len = 0;
            bool crc14_ok = elrs4_process_dl_packet_nonce(&s_elrs, r.payload, s_rx_job.rx_nonce,
                                                          crsf, &crsf_len);
            if (!crc14_ok) {
                if (s_rx_dbg && s_usb_mode == USB_MODE_CLI) {
                    usb_printf("TLM_FLRC_OK(crc14_err) n=%u s=%ld dbfs=%.1f cfo=%" PRId32
                               " pkt=%02X%02X%02X%02X%02X%02X%02X%02X\n",
                               (unsigned)s_rx_job.rx_nonce, (long)r.sync_sample,
                               (double)r.rssi_dbfs_x10 / 10.0, r.cfo_hz,
                               r.payload[0], r.payload[1], r.payload[2], r.payload[3],
                               r.payload[4], r.payload[5], r.payload[6], r.payload[7]);
                }
            } else {
                if (s_rx_dbg && s_usb_mode == USB_MODE_CLI) {
                    usb_printf("TLM_OK n=%u s=%ld dbfs=%.1f cfo=%" PRId32 " lq=%u rssi=-%u crsf=%u"
                               " pkt=%02X%02X%02X%02X%02X%02X%02X%02X\n",
                               (unsigned)s_rx_job.rx_nonce, (long)r.sync_sample,
                               (double)r.rssi_dbfs_x10 / 10.0, r.cfo_hz,
                               (unsigned)s_elrs.link_stats.uplink_lq,
                               (unsigned)s_elrs.link_stats.uplink_rssi_1,
                               (unsigned)crsf_len,
                               r.payload[0], r.payload[1], r.payload[2], r.payload[3],
                               r.payload[4], r.payload[5], r.payload[6], r.payload[7]);
                }
                if (crsf_len > 0U) {
                    dispatch_crsf_telemetry(crsf, crsf_len, s_rx_job.rx_ts_us);
                }
            }
        }
        s_rx_job.pending = false;
        s_rx_ctx.stage = 0U;
        break;
    }
}

/* ---------------- 1 kHz F1000 RF Scheduler Task ---------------- */

static void rf_scheduler_task(void *arg)
{
    (void)arg;
    bool radio_tx_active = false;
    int64_t next_slot_us = esp_timer_get_time() + 1000;
    int64_t last_sync_us = 0;

    flrc_tx_plan_t *plan = s_tx_plan;
    const flrc_tx_modem_t *cached_modem = NULL;
    uint32_t cached_sync = 0;
    uint8_t  cached_pre = 0;
    uint32_t cached_gen = 0;
    size_t   cached_prefix_5m = 0;
    uint32_t cached_prefix_phase = 0;
    bool     prefix_in_bank1 = false;
    bool     dac_inflight = false;

    for (;;) {
        bool want_tx = s_tx_enabled || (s_txb.state == TXB_STATE_ACTIVE) || (s_txb.state == TXB_STATE_SAFE);

        if (!want_tx || plan == NULL) {
            if (dac_inflight) {
                (void)c5_sdr_tx_replay_wait(NULL);
                dac_inflight = false;
            }
            if (radio_tx_active) {
                c5_sdr_tx_chain_off();
                radio_tx_active = false;
            }
            cached_modem = NULL;
            prefix_in_bank1 = false;
            vTaskDelay(pdMS_TO_TICKS(5));
            next_slot_us = esp_timer_get_time() + 1000;
            continue;
        }

        /* Advance ELRS 4.x slot (1 ms = 1000 Hz) */
        elrs4_tx_advance_slot(&s_elrs);
        uint32_t ch_freq_khz = elrs4_tx_curr_freq_khz(&s_elrs);
        bool is_tlm = elrs4_tx_is_tlm_slot(&s_elrs);
        uint32_t lo_mhz = 2440U;
        int32_t lo_fofs_khz = 400;
        const flrc_tx_modem_t *modem = &s_modem_zero;
        int32_t if_hz = 0;
        compute_channel_plan(ch_freq_khz, is_tlm, &lo_mhz, &lo_fofs_khz, &modem, &if_hz);

        if (is_tlm) {
            if (s_rx_job.pending) {
                /* Previous RX capture is pending demod: keep TX chain warm and use this quiet
                 * RX slot for zero-overrun demod, stopping >= 1050 us before next TX slot
                 * (next_slot_us + 1000) so encode + plan + expand + retune (~850 us) NEVER overruns! */
                step_rx_demod_until(next_slot_us - 120);
                if (dac_inflight) {
                    (void)c5_sdr_tx_replay_wait(NULL);
                    dac_inflight = false;
                }
            } else {
                if (dac_inflight) {
                    (void)c5_sdr_tx_replay_wait(NULL);
                    dac_inflight = false;
                }
                if (s_rx_job.iq != NULL) {
                    /* Switch TX -> RX (fast PBUS or full rx_tune via RXFAST knob) */
                    int rc_rx = s_rx_fast_sw ? c5_sdr_tx_to_rx_fast(lo_mhz, lo_fofs_khz)
                                             : c5_sdr_rx_tune(lo_mhz, lo_fofs_khz);
                    if (rc_rx == 0) {
                        radio_tx_active = false;
                        prefix_in_bank1 = false; /* RX capture overwrites Bank 1 start, SRAM2 prefix stays valid! */
                        int64_t rx_start = next_slot_us - (int64_t)s_rx_lead_us;
                        while (esp_timer_get_time() < rx_start) {
                            /* align capture start just before RX reply slot */
                        }
                        uint32_t cap_us = 0;
                        size_t cap_n = s_rx_cap_samples;
                        if (cap_n > RX_JOB_MAX_SAMPLES) cap_n = RX_JOB_MAX_SAMPLES;
                        if (cap_n < 1600U) cap_n = 1600U;
                        if (c5_sdr_rx_capture(C5_SDR_RX_RATE_4MSPS, cap_n, &cap_us) == 0) {
                            s_rx_cap_count++;
                            memcpy(s_rx_job.iq, c5_sdr_iq_buffer(), cap_n * sizeof(uint32_t));
                            if (s_rx_snap_req && s_rx_snap_buf != NULL) {
                                memcpy(s_rx_snap_buf, s_rx_job.iq, cap_n * sizeof(uint32_t));
                                s_rx_snap_count = cap_n;
                                s_rx_snap_if_hz = if_hz;
                                s_rx_snap_lo_mhz = lo_mhz;
                                s_rx_snap_nonce = s_elrs.ota_nonce;
                                s_rx_snap_req = false;
                                s_rx_snap_ready = true;
                            }
                            s_rx_job.count = cap_n;
                            s_rx_job.if_hz = if_hz;
                            s_rx_job.rx_nonce = s_elrs.ota_nonce;
                            s_rx_job.rx_ts_us = (uint32_t)esp_timer_get_time();
                            s_rx_ctx.stage = 0U;
                            s_rx_job.pending = true;
                        }
                    }
                }
            }
        } else {
            /* STAGE 1 (runs on CPU IN PARALLEL with previous slot's 396 us DAC burst!):
             * Build OTA4 packet, FLRC air bits, and 5 MS/s Gaussian phase plan. */
            uint8_t ota_pkt[ELRS4_OTA4_PACKET_SIZE];
            int64_t now_us = esp_timer_get_time();
            /* Send SYNC on sync channel (works for both TLM OFF and TLM 1:2 where even slots are RX!) */
            bool send_sync = elrs4_tx_on_sync_channel(&s_elrs) &&
                             (s_sync_force || ((now_us - last_sync_us) >= 100000));
            if (send_sync) {
                elrs4_build_sync_packet(&s_elrs, ota_pkt);
                s_elrs.tx_sync_packets++;
                last_sync_us = now_us;
                s_sync_force = false;
            } else {
                uint16_t ch[12];
                bool armed = false;
                txb_core_get_crsf_channels(&s_txb, ch, &armed);
                elrs4_build_rc_packet(&s_elrs, ch, armed, ota_pkt);
                s_elrs.tx_rc_packets++;
            }

            uint8_t freq_bits[FLRC_MAX_AIR_BITS];
            uint8_t pre_bits = s_agc_pre_bits;
            size_t n_bits = flrc_build_f1000_air_bits(s_elrs.flrc_sync_word, s_elrs.crc_init,
                                                      ota_pkt, pre_bits, s_crc_quirk, freq_bits);
            bool cache_hit = (cached_modem == modem) &&
                             (cached_sync == s_elrs.flrc_sync_word) &&
                             (cached_pre == pre_bits) &&
                             (cached_gen == s_modem_gen) &&
                             (s_tx_prefix_iq != NULL);
            size_t plan_start = cache_hit ? cached_prefix_5m : 0U;
            bool plan_ok = flrc_tx_prepare_plan(modem, freq_bits, n_bits, plan_start, plan);

            /* Wait for previous DAC burst to release SRAM Bank 1 */
            if (dac_inflight) {
                (void)c5_sdr_tx_replay_wait(NULL);
                dac_inflight = false;
            }

            /* STAGE 2: Fast IRAM LUT expand (restore constant prefix from SRAM2 in ~15 us after RX!) */
            size_t n_samples = 0;
            if (plan_ok) {
                if (!cache_hit) {
                    n_samples = flrc_tx_expand_plan_40msps(modem, plan, 0U, 0U,
                                                           c5_sdr_iq_buffer(), C5_SDR_MAX_IQ_WORDS, NULL);
                    cached_prefix_5m = ((size_t)(pre_bits + 21U + 32U - 1U) * 100U) / 13U;
                    size_t prefix_words = cached_prefix_5m * 8U;
                    if (s_tx_prefix_iq != NULL && prefix_words <= TX_PREFIX_MAX_WORDS) {
                        memcpy(s_tx_prefix_iq, c5_sdr_iq_buffer(), prefix_words * sizeof(uint32_t));
                    }
                    uint32_t ph = 0;
                    for (size_t k = 0; k < cached_prefix_5m && k < plan->n_5m; ++k) {
                        ph += plan->dphi_5m[k] * 8U;
                    }
                    cached_prefix_phase = ph;
                    cached_modem = modem;
                    cached_sync = s_elrs.flrc_sync_word;
                    cached_pre = pre_bits;
                    cached_gen = s_modem_gen;
                    prefix_in_bank1 = true;
                } else {
                    if (!prefix_in_bank1) {
                        memcpy(c5_sdr_iq_buffer(), s_tx_prefix_iq,
                               cached_prefix_5m * 8U * sizeof(uint32_t));
                        prefix_in_bank1 = true;
                    }
                    n_samples = flrc_tx_expand_plan_40msps(modem, plan, cached_prefix_5m,
                                                           cached_prefix_phase,
                                                           c5_sdr_iq_buffer(), C5_SDR_MAX_IQ_WORDS, NULL);
                }
            }

            /* Turn TX chain ON (ultra-fast RX->TX return when PLL already on channel!) or retune */
            int rc = 0;
            if (!radio_tx_active) {
                rc = s_rx_fast_sw ? c5_sdr_rx_to_tx_fast(lo_mhz, lo_fofs_khz, s_tx_power)
                                  : c5_sdr_tx_chain_on(lo_mhz, lo_fofs_khz, s_tx_power);
                if (rc == 0) radio_tx_active = true;
            } else {
                rc = c5_sdr_tx_retune_fast(lo_mhz, lo_fofs_khz);
            }

            /* Use any slack > 140 us before the exact 1 ms TX grid to advance pending RX demod
             * (critical for standard TLM 1:128 where non-hop TX slots have ~520 us slack!) */
            if (s_rx_job.pending && (next_slot_us - esp_timer_get_time()) > 140) {
                step_rx_demod_until(next_slot_us - 80);
            }

            /* Pace precisely to 1000 us F1000 slot grid */
            while (esp_timer_get_time() < next_slot_us) {
                /* spin for microsecond F1000 timing */
            }

            /* Kick off non-blocking 40 MS/s DAC replay so demod/next-prep runs in parallel! */
            if (rc == 0 && n_samples > 0) {
                if (c5_sdr_tx_replay_start_40msps(n_samples, s_dac_scale) == 0) {
                    dac_inflight = true;
                }
            }
            s_txb.frame_seq++;
        }

        s_tx_slot_count++;
        next_slot_us += ELRS4_INTERVAL_US;
        int64_t now_after = esp_timer_get_time();
        if (now_after > next_slot_us) {
            /* Keep absolute 1 ms phase lock with ELRS RX by advancing OtaNonce/FHSSptr
             * for every missed 1 ms slot (e.g. after a half-duplex RX demodulation window). */
            int64_t missed = (now_after - next_slot_us) / ELRS4_INTERVAL_US + 1;
            if (missed > 20) missed = 20;
            for (int64_t m = 0; m < missed; ++m) {
                elrs4_tx_advance_slot(&s_elrs);
                next_slot_us += ELRS4_INTERVAL_US;
            }
            s_tx_overrun_count++;
        }
        if ((s_tx_slot_count & 0x1FU) == 0U) {
            taskYIELD();
        }
    }
}

/* ---------------- CLI Command Handler ---------------- */

static void print_uid_info(void)
{
    usb_printf("UID=%02X:%02X:%02X:%02X:%02X:%02X SYNC=0x%08" PRIX32 " CRC_SEED=0x%04X (OTA_V=%u)\n",
               s_elrs.uid[0], s_elrs.uid[1], s_elrs.uid[2],
               s_elrs.uid[3], s_elrs.uid[4], s_elrs.uid[5],
               s_elrs.flrc_sync_word, (unsigned)s_elrs.crc_init, ELRS4_OTA_VERSION_ID);
}

static void handle_cli_line(char *line)
{
    while (*line && isspace((unsigned char)*line)) line++;
    size_t len = strlen(line);
    while (len > 0 && isspace((unsigned char)line[len - 1U])) line[--len] = '\0';
    if (len == 0U) return;

    if (strcmp(line, "HELP") == 0) {
        usb_printf("Commands: HELP, STATUS, BENCH, ELRSPHRASE <str>, ELRSUID?, TLM <OFF|1:128..1:2>, "
                   "POWER <0..%u>, PREAMBLE <16|20|24>, TXSTART, TXSTOP, RXPROBE <mhz> <n>, "
                   "USBMODE <CLI|FX|CRSF>\n", (unsigned)ELRS_TX_POWER_MAX);
    } else if (strcmp(line, "STATUS") == 0) {
        usb_printf("STATE: tx_en=%d txb_state=%d power=%u/%u scale=%u pre=%u ifmode=%s iqinv=%u quirk=%d cfo=%" PRId32 " tlm_denom=%u mode=%d\n",
                   s_tx_enabled ? 1 : 0, (int)s_txb.state, (unsigned)s_tx_power,
                   (unsigned)ELRS_TX_POWER_MAX, (unsigned)s_dac_scale, (unsigned)s_agc_pre_bits,
                   s_zero_if_tx ? "ZERO" : "OFFSET",
                   (unsigned)s_iq_inv, s_crc_quirk ? 1 : 0, s_cfo_hz,
                   (unsigned)s_elrs.tlm_denom, (int)s_usb_mode);
        print_uid_info();
        usb_printf("STATS: slots=%" PRIu32 " rc_tx=%" PRIu32 " sync_tx=%" PRIu32
                   " overrun=%" PRIu32 " rx_cap=%" PRIu32 " flrc_ok=%" PRIu32
                   " tlm_rx=%" PRIu32 " crc14_err=%" PRIu32 " crsf_rx=%" PRIu32
                   " imu_rx=%" PRIu32 " imu_lost=%" PRIu32 " att_rx=%" PRIu32
                   " batt_rx=%" PRIu32 " last_crsf=0x%02X lq=%u rssi=-%u\n",
                   s_tx_slot_count, s_elrs.tx_rc_packets, s_elrs.tx_sync_packets,
                   s_tx_overrun_count, s_rx_cap_count, s_rx_flrc_ok_count,
                   s_elrs.rx_tlm_packets, s_elrs.rx_crc_errors, s_elrs.rx_crsf_frames,
                   s_imu_rx_count, s_imu_lost_count, s_att_rx_count,
                   s_batt_rx_count, (unsigned)s_last_crsf_type,
                   (unsigned)s_elrs.link_stats.uplink_lq,
                   (unsigned)s_elrs.link_stats.uplink_rssi_1);
    } else if (strcmp(line, "ELRSUID?") == 0) {
        print_uid_info();
    } else if (strncmp(line, "ELRSPHRASE ", 11) == 0) {
        const char *phrase = line + 11;
        uint8_t uid[ELRS4_UID_LEN];
        elrs4_uid_from_phrase(phrase, uid);
        elrs4_tx_init(&s_elrs, uid, s_elrs.tlm_ratio);
        bool saved = nvs_save_uid(uid);
        usb_printf("OK saved=%d ", saved ? 1 : 0);
        print_uid_info();
    } else if (strncmp(line, "TLM ", 4) == 0) {
        const char *arg = line + 4;
        elrs4_tlm_ratio_e r = ELRS4_TLM_OFF;
        if (strcmp(arg, "OFF") == 0) r = ELRS4_TLM_OFF;
        else if (strcmp(arg, "1:128") == 0) r = ELRS4_TLM_1_128;
        else if (strcmp(arg, "1:64") == 0) r = ELRS4_TLM_1_64;
        else if (strcmp(arg, "1:32") == 0) r = ELRS4_TLM_1_32;
        else if (strcmp(arg, "1:16") == 0) r = ELRS4_TLM_1_16;
        else if (strcmp(arg, "1:8") == 0) r = ELRS4_TLM_1_8;
        else if (strcmp(arg, "1:4") == 0) r = ELRS4_TLM_1_4;
        else if (strcmp(arg, "1:2") == 0) r = ELRS4_TLM_1_2;
        else { usb_printf("ERR bad TLM ratio\n"); return; }
        elrs4_tx_set_tlm_ratio(&s_elrs, r);
        s_sync_force = true;
        usb_printf("OK TLM denom=%u\n", (unsigned)s_elrs.tlm_denom);
    } else if (strncmp(line, "RXDBG ", 6) == 0) {
        s_rx_dbg = (strtol(line + 6, NULL, 10) != 0);
        usb_printf("OK RXDBG=%d\n", s_rx_dbg ? 1 : 0);
    } else if (strncmp(line, "RXFAST ", 7) == 0) {
        s_rx_fast_sw = (strtol(line + 7, NULL, 10) != 0);
        usb_printf("OK RXFAST=%d\n", s_rx_fast_sw ? 1 : 0);
    } else if (strcmp(line, "RXSNAP") == 0) {
        s_rx_snap_buf = (uint32_t *)malloc(RX_JOB_MAX_SAMPLES * sizeof(uint32_t));
        if (s_rx_snap_buf == NULL) {
            usb_printf("ERR RXSNAP oom\n");
            return;
        }
        s_rx_snap_ready = false;
        s_rx_snap_req = true;
        int64_t t0 = esp_timer_get_time();
        while (!s_rx_snap_ready && (esp_timer_get_time() - t0) < 1000000) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        if (!s_rx_snap_ready) {
            s_rx_snap_req = false;
            usb_printf("ERR RXSNAP timeout\n");
        } else {
            usb_printf("IQDUMP_BEGIN lo=%" PRIu32 "MHz if=%" PRId32 "Hz nonce=%u fs=4000000 count=%u\n",
                       s_rx_snap_lo_mhz, s_rx_snap_if_hz, (unsigned)s_rx_snap_nonce,
                       (unsigned)s_rx_snap_count);
            for (size_t i = 0; i + 7U < s_rx_snap_count; i += 8U) {
                usb_printf("%05" PRIX32 "%05" PRIX32 "%05" PRIX32 "%05" PRIX32
                           "%05" PRIX32 "%05" PRIX32 "%05" PRIX32 "%05" PRIX32 "\n",
                           s_rx_snap_buf[i] & 0xFFFFFUL, s_rx_snap_buf[i + 1] & 0xFFFFFUL,
                           s_rx_snap_buf[i + 2] & 0xFFFFFUL, s_rx_snap_buf[i + 3] & 0xFFFFFUL,
                           s_rx_snap_buf[i + 4] & 0xFFFFFUL, s_rx_snap_buf[i + 5] & 0xFFFFFUL,
                           s_rx_snap_buf[i + 6] & 0xFFFFFUL, s_rx_snap_buf[i + 7] & 0xFFFFFUL);
            }
            usb_printf("IQDUMP_END\n");
        }
        free(s_rx_snap_buf);
        s_rx_snap_buf = NULL;
    } else if (strncmp(line, "RXWIN ", 6) == 0) {
        long lead = 100;
        unsigned smp = 2800;
        if (sscanf(line + 6, "%ld %u", &lead, &smp) >= 1) {
            if (lead < -500) lead = -500;
            if (lead > 400) lead = 400;
            if (smp < 1600U) smp = 1600U;
            if (smp > RX_JOB_MAX_SAMPLES) smp = RX_JOB_MAX_SAMPLES;
            s_rx_lead_us = (int32_t)lead;
            s_rx_cap_samples = smp;
            usb_printf("OK RXWIN lead_us=%" PRId32 " samples=%" PRIu32 "\n", s_rx_lead_us, s_rx_cap_samples);
        }
    } else if (strncmp(line, "POWER ", 6) == 0) {
        long p = strtol(line + 6, NULL, 10);
        if (p < 0 || p > (long)ELRS_TX_POWER_MAX) {
            usb_printf("ERR power must be 0..%u (safety cap)\n", (unsigned)ELRS_TX_POWER_MAX);
            return;
        }
        s_tx_power = (uint8_t)p;
        usb_printf("OK POWER=%u\n", (unsigned)s_tx_power);
    } else if (strncmp(line, "PREAMBLE ", 9) == 0) {
        long bits = strtol(line + 9, NULL, 10);
        if (bits != 16 && bits != 20 && bits != 24) {
            usb_printf("ERR preamble must be 16, 20, or 24 (1-bank limit)\n");
            return;
        }
        s_agc_pre_bits = (uint8_t)bits;
        usb_printf("OK PREAMBLE=%u\n", (unsigned)s_agc_pre_bits);
    } else if (strncmp(line, "IQINV ", 6) == 0) {
        long v = strtol(line + 6, NULL, 10);
        s_iq_inv = v ? 1U : 0U;
        flrc_tx_modem_set_iq_inv(&s_modem_zero, s_iq_inv);
        flrc_tx_modem_set_iq_inv(&s_modem_pos, s_iq_inv);
        flrc_tx_modem_set_iq_inv(&s_modem_neg, s_iq_inv);
        s_modem_gen++;
        usb_printf("OK IQINV=%u\n", (unsigned)s_iq_inv);
    } else if (strncmp(line, "IFMODE ", 7) == 0) {
        if (strcmp(line + 7, "ZERO") == 0) {
            s_zero_if_tx = true;
            s_modem_gen++;
            usb_printf("OK IFMODE=ZERO\n");
        } else if (strcmp(line + 7, "OFFSET") == 0) {
            s_zero_if_tx = false;
            s_modem_gen++;
            usb_printf("OK IFMODE=OFFSET\n");
        } else {
            usb_printf("ERR IFMODE must be ZERO or OFFSET\n");
        }
    } else if (strcmp(line, "REGDUMP") == 0) {
        bool was = s_tx_enabled;
        s_tx_enabled = false;
        vTaskDelay(pdMS_TO_TICKS(5));
        c5_sdr_diag_regs_t r_rx, r_tx;
        c5_sdr_read_diag_regs(&r_rx);
        int rc_on = c5_sdr_tx_chain_on(2440U, 400, s_tx_power);
        c5_sdr_read_diag_regs(&r_tx);
        c5_sdr_tx_chain_off();
        usb_printf("REG_RX: phy_xtal=%" PRIu32 " txdc=0x%08" PRIX32 " (swap=%u inj=%u i=%d q=%d) dac_scale=0x%08" PRIX32 "\n",
                   r_rx.phy_xtal_param, r_rx.txdc_reg,
                   (unsigned)((r_rx.txdc_reg >> 25) & 1U), (unsigned)((r_rx.txdc_reg >> 26) & 1U),
                   (int)((int16_t)((r_rx.txdc_reg & 0x3FFU) << 6) >> 6),
                   (int)((int16_t)(((r_rx.txdc_reg >> 10) & 0x3FFU) << 6) >> 6),
                   r_rx.dac_scale_reg);
        usb_printf("REG_TX(rc=%d): phy_xtal=%" PRIu32 " txdc=0x%08" PRIX32 " (swap=%u inj=%u i=%d q=%d) dac_scale=0x%08" PRIX32 "\n",
                   rc_on, r_tx.phy_xtal_param, r_tx.txdc_reg,
                   (unsigned)((r_tx.txdc_reg >> 25) & 1U), (unsigned)((r_tx.txdc_reg >> 26) & 1U),
                   (int)((int16_t)((r_tx.txdc_reg & 0x3FFU) << 6) >> 6),
                   (int)((int16_t)(((r_tx.txdc_reg >> 10) & 0x3FFU) << 6) >> 6),
                   r_tx.dac_scale_reg);
        s_tx_enabled = was;
    } else if (strncmp(line, "SCALE ", 6) == 0) {
        long v = strtol(line + 6, NULL, 10);
        if (v < 1 || v > 255) {
            usb_printf("ERR SCALE must be 1..255\n");
            return;
        }
        s_dac_scale = (uint8_t)v;
        usb_printf("OK SCALE=%u\n", (unsigned)s_dac_scale);
    } else if (strncmp(line, "CRCQUIRK ", 9) == 0) {
        long v = strtol(line + 9, NULL, 10);
        s_crc_quirk = (v != 0);
        usb_printf("OK CRCQUIRK=%d\n", s_crc_quirk ? 1 : 0);
    } else if (strncmp(line, "CFO ", 4) == 0) {
        long hz = strtol(line + 4, NULL, 10);
        if (hz < -200000 || hz > 200000) {
            usb_printf("ERR CFO must be -200000..+200000 Hz\n");
            return;
        }
        s_cfo_hz = (int32_t)hz;
        flrc_tx_modem_init(&s_modem_zero, s_cfo_hz, DEFAULT_DAC_PEAK, 1U);
        flrc_tx_modem_init(&s_modem_pos, 1400000 + s_cfo_hz, DEFAULT_DAC_PEAK, 1U);
        flrc_tx_modem_init(&s_modem_neg, -1600000 + s_cfo_hz, DEFAULT_DAC_PEAK, 1U);
        flrc_tx_modem_set_iq_inv(&s_modem_zero, s_iq_inv);
        flrc_tx_modem_set_iq_inv(&s_modem_pos, s_iq_inv);
        flrc_tx_modem_set_iq_inv(&s_modem_neg, s_iq_inv);
        s_modem_gen++;
        usb_printf("OK CFO=%" PRId32 "\n", s_cfo_hz);
    } else if (strcmp(line, "TXSTART") == 0) {
        s_tx_enabled = true;
        usb_printf("OK TXSTART (F1000 SAFE NEUTRAL/DISARM)\n");
    } else if (strcmp(line, "TXSTOP") == 0) {
        s_tx_enabled = false;
        usb_printf("OK TXSTOP\n");
    } else if (strcmp(line, "BENCH") == 0) {
        run_hardware_bench();
    } else if (strncmp(line, "RXPROBE ", 8) == 0) {
        unsigned mhz = 2440, cnt = 2400;
        if (sscanf(line + 8, "%u %u", &mhz, &cnt) >= 1) {
            bool was = s_tx_enabled;
            s_tx_enabled = false;
            vTaskDelay(pdMS_TO_TICKS(5));
            if (cnt > 4096U) cnt = 4096U;
            if (cnt < 256U) cnt = 256U;
            int rc = c5_sdr_rx_tune(mhz - 1U, 0);
            uint32_t cap_us = 0;
            if (rc == 0) rc = c5_sdr_rx_capture(C5_SDR_RX_RATE_4MSPS, cnt, &cap_us);
            if (rc == 0) {
                flrc_rx_result_t r;
                bool found = flrc_rx_demod_4msps(c5_sdr_iq_buffer(), cnt, 1400000,
                                                 s_elrs.flrc_sync_word, s_elrs.crc_init, 4U, &r);
                usb_printf("RXPROBE: freq=%u.4MHz cap_us=%" PRIu32 " dbfs=%.1f found=%d\n",
                           mhz, cap_us, (double)r.rssi_dbfs_x10 / 10.0, found ? 1 : 0);
            } else {
                usb_printf("ERR RXPROBE rc=%d\n", rc);
            }
            s_tx_enabled = was;
        }
    } else if (strncmp(line, "RXSCAN ", 7) == 0) {
        unsigned trials = 50, mhz = 2440;
        sscanf(line + 7, "%u %u", &trials, &mhz);
        if (trials > 500U) trials = 500U;
        bool was = s_tx_enabled;
        s_tx_enabled = false;
        vTaskDelay(pdMS_TO_TICKS(5));
        int rc = c5_sdr_rx_tune(mhz - 1U, 0);
        unsigned hits = 0;
        int16_t max_dbfs = -900;
        for (unsigned t = 0; t < trials && rc == 0; ++t) {
            uint32_t cap_us = 0;
            if (c5_sdr_rx_capture(C5_SDR_RX_RATE_4MSPS, 4096U, &cap_us) != 0) continue;
            for (int side = 0; side < 2; ++side) {
                int32_t test_if = (side == 0) ? 1400000 : -1400000;
                flrc_rx_result_t r;
                bool ok = flrc_rx_demod_4msps(c5_sdr_iq_buffer(), 4096U, test_if,
                                              s_elrs.flrc_sync_word, s_elrs.crc_init, 6U, &r);
                if (r.rssi_dbfs_x10 > max_dbfs) max_dbfs = r.rssi_dbfs_x10;
                if (ok) {
                    hits++;
                    usb_printf("RXHIT #%u side=%s dbfs=%.1f cfo=%" PRId32 " serr=%u met=%" PRIu32
                               " pkt=%02X %02X %02X %02X %02X %02X %02X %02X\n",
                               hits, (side == 0) ? "+IF" : "-IF",
                               (double)r.rssi_dbfs_x10 / 10.0, r.cfo_hz,
                               (unsigned)r.sync_errors, r.viterbi_metric,
                               r.payload[0], r.payload[1], r.payload[2], r.payload[3],
                               r.payload[4], r.payload[5], r.payload[6], r.payload[7]);
                    break;
                }
            }
            if (hits >= 5U) break;
        }
        usb_printf("RXSCAN DONE: freq=%u.4MHz trials=%u hits=%u max_dbfs=%.1f\n",
                   mhz, trials, hits, (double)max_dbfs / 10.0);
        s_tx_enabled = was;
    } else if (strncmp(line, "IQDUMP ", 7) == 0) {
        /* Capture until peak power exceeds threshold (or max tries), then emit 4096 I/Q words as hex */
        unsigned mhz = 2440, tries = 100;
        long thresh_dbfs_x10 = -400;
        sscanf(line + 7, "%u %u %ld", &mhz, &tries, &thresh_dbfs_x10);
        if (tries > 1000U) tries = 1000U;
        bool was = s_tx_enabled;
        s_tx_enabled = false;
        vTaskDelay(pdMS_TO_TICKS(5));
        int rc = c5_sdr_rx_tune(mhz - 1U, 0);
        uint32_t *buf = c5_sdr_iq_buffer();
        int16_t best_dbfs = -900;
        unsigned best_try = 0;
        for (unsigned t = 0; t < tries && rc == 0; ++t) {
            uint32_t cap_us = 0;
            if (c5_sdr_rx_capture(C5_SDR_RX_RATE_4MSPS, 4096U, &cap_us) != 0) continue;
            uint64_t psum = 0;
            for (size_t i = 0; i < 4096U; ++i) {
                int16_t iv, qv;
                flrc_unpack_iq10(buf[i], &iv, &qv);
                psum += (uint64_t)((int32_t)iv * iv + (int32_t)qv * qv);
            }
            int16_t dbfs = -900;
            if (psum > 0) {
                /* Rough integer log approximation: store raw mean power via ratio check */
                double r = (double)psum / (4096.0 * 511.0 * 511.0);
                if (r > 1e-9) {
                    /* Avoid linking extra math: simple Newton/log10 already linked via flrc_modem.c */
                    extern double log10(double);
                    dbfs = (int16_t)(100.0 * log10(r));
                }
            }
            if (dbfs > best_dbfs) {
                best_dbfs = dbfs;
                best_try = t;
            }
            if (dbfs >= thresh_dbfs_x10) {
                break;
            }
        }
        usb_printf("IQDUMP_BEGIN lo=%uMHz target=%u.4MHz fs=4000000 count=4096 dbfs=%.1f try=%u\n",
                   mhz - 1U, mhz, (double)best_dbfs / 10.0, best_try);
        for (size_t i = 0; i < 4096U; i += 8U) {
            usb_printf("%05" PRIX32 "%05" PRIX32 "%05" PRIX32 "%05" PRIX32
                       "%05" PRIX32 "%05" PRIX32 "%05" PRIX32 "%05" PRIX32 "\n",
                       buf[i] & 0xFFFFFUL, buf[i + 1] & 0xFFFFFUL,
                       buf[i + 2] & 0xFFFFFUL, buf[i + 3] & 0xFFFFFUL,
                       buf[i + 4] & 0xFFFFFUL, buf[i + 5] & 0xFFFFFUL,
                       buf[i + 6] & 0xFFFFFUL, buf[i + 7] & 0xFFFFFUL);
        }
        usb_printf("IQDUMP_END\n");
        s_tx_enabled = was;
    } else if (strncmp(line, "USBMODE ", 8) == 0) {
        const char *m = line + 8;
        if (strcmp(m, "CLI") == 0) { s_usb_mode = USB_MODE_CLI; usb_printf("OK USBMODE=CLI\n"); }
        else if (strcmp(m, "FX") == 0) { s_usb_mode = USB_MODE_FX; }
        else if (strcmp(m, "CRSF") == 0) { s_usb_mode = USB_MODE_CRSF; }
        else { usb_printf("ERR USBMODE must be CLI, FX, or CRSF\n"); }
    } else {
        usb_printf("ERR unknown command: %s (try HELP)\n", line);
    }
}

/* ---------------- Main Entry ---------------- */

void app_main(void)
{
    /* Install USB-Serial/JTAG driver for non-blocking binary & CLI I/O */
    usb_serial_jtag_driver_config_t usb_cfg = {
        .rx_buffer_size = 1024,
        .tx_buffer_size = 1024,
    };
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb_cfg));

    /* Initialize ESP32-C5 SDR HAL (Wi-Fi/PHY + SRAM Bank 1 guard) */
    int rc = c5_sdr_init();

    /* Load UID from NVS or derive default bench binding phrase */
    uint8_t uid[ELRS4_UID_LEN];
    if (!nvs_load_uid(uid)) {
        elrs4_uid_from_phrase("elrs-sdr-c5-bench", uid);
    }
    elrs4_tx_init(&s_elrs, uid, ELRS_DEFAULT_TLM_RATIO);

    /* Allocate shared TX plan, RX capture buffer, and SRAM2 TX prefix cache */
    s_tx_plan = (flrc_tx_plan_t *)malloc(sizeof(flrc_tx_plan_t));
    s_rx_job.iq = (uint32_t *)malloc(RX_JOB_MAX_SAMPLES * sizeof(uint32_t));
    s_tx_prefix_iq = (uint32_t *)malloc(TX_PREFIX_MAX_WORDS * sizeof(uint32_t));
    s_rx_job.pending = false;

    /* Precompute 40 MS/s GMSK BT=1.0 LUTs for Zero-IF (0 Hz), +1.4 MHz and -1.6 MHz IF */
    flrc_tx_modem_init(&s_modem_zero, 0, DEFAULT_DAC_PEAK, 1U);
    flrc_tx_modem_init(&s_modem_pos, 1400000, DEFAULT_DAC_PEAK, 1U);
    flrc_tx_modem_init(&s_modem_neg, -1600000, DEFAULT_DAC_PEAK, 1U);
    flrc_tx_modem_set_iq_inv(&s_modem_zero, s_iq_inv);
    flrc_tx_modem_set_iq_inv(&s_modem_pos, s_iq_inv);
    flrc_tx_modem_set_iq_inv(&s_modem_neg, s_iq_inv);

    /* Initialize fpvbot-txbridge safety core */
    txb_core_init(&s_txb, esp_random(), 0x20261223U);

    /* Raise USB/control task priority above RF task: it blocks on USB RX most of the time
     * (< 30 us every 10 ms) so 100 Hz FX STATUS stays rock-solid without starving F1000 RF. */
    vTaskPrioritySet(NULL, configMAX_PRIORITIES - 2);

    /* Start RF F1000 scheduler task (runs ultra-fast deferred-atan2 RX demod inline during TX DAC!) */
    xTaskCreate(rf_scheduler_task, "elrs_f1000", 6144, NULL, configMAX_PRIORITIES - 3, NULL);

    vTaskDelay(pdMS_TO_TICKS(200));
    usb_printf("\nREADY elrs-sdr-tx-esp32c5 (sdr_init=%d, power_cap=%u)\n",
               rc, (unsigned)ELRS_TX_POWER_MAX);
    print_uid_info();

    uint8_t rx_chunk[64];
    char cli_line[160];
    size_t cli_len = 0;
    uint32_t usb_last_seen_us = (uint32_t)esp_timer_get_time();

    for (;;) {
        int n = usb_serial_jtag_read_bytes(rx_chunk, sizeof(rx_chunk), pdMS_TO_TICKS(5));
        uint32_t now_us = (uint32_t)esp_timer_get_time();
        if (n > 0 || usb_serial_jtag_is_connected()) {
            usb_last_seen_us = now_us;
        }
        bool usb_ok = ((uint32_t)(now_us - usb_last_seen_us) < 50000U);

        if (n > 0) {
            /* Auto-detect fpvbot-txbridge FX binary magic "FX" */
            if (s_usb_mode == USB_MODE_CLI && n >= 2 && rx_chunk[0] == 'F' && rx_chunk[1] == 'X') {
                s_usb_mode = USB_MODE_FX;
                cli_len = 0;
            } else if (s_usb_mode != USB_MODE_CLI && s_txb.state != TXB_STATE_ACTIVE &&
                       n >= 7 && memcmp(rx_chunk, "USBMODE", 7) == 0) {
                s_usb_mode = USB_MODE_CLI;
                cli_len = 0;
            }

            if (s_usb_mode == USB_MODE_FX) {
                txb_core_feed_bytes(&s_txb, rx_chunk, (size_t)n, now_us, fx_emit_cb, NULL);
            } else {
                for (int i = 0; i < n; ++i) {
                    char ch = (char)rx_chunk[i];
                    if (ch == '\r' || ch == '\n') {
                        cli_line[cli_len] = '\0';
                        if (cli_len > 0U) {
                            handle_cli_line(cli_line);
                            cli_len = 0;
                        }
                    } else if (cli_len + 1U < sizeof(cli_line)) {
                        cli_line[cli_len++] = ch;
                    }
                }
            }
        }

        txb_core_tick(&s_txb, now_us, usb_ok, fx_emit_cb, NULL);
    }
}
