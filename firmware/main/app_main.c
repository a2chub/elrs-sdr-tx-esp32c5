#include <ctype.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/usb_serial_jtag.h"
#include "esp_random.h"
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
#define DEFAULT_DAC_SCALE    15U
#define DEFAULT_AGC_PRE_BITS 24U
#define NVS_NAMESPACE        "elrs_sdr"
#define NVS_KEY_UID          "uid"

typedef enum {
    USB_MODE_CLI = 0,
    USB_MODE_FX  = 1,
    USB_MODE_CRSF = 2,
} usb_mode_e;

static elrs4_tx_state_t s_elrs;
static flrc_tx_modem_t  s_modem_pos; /* IF = +1.4 MHz */
static flrc_tx_modem_t  s_modem_neg; /* IF = -1.6 MHz (for low edge 2400.4..2401.4 MHz) */
static txb_core_t       s_txb;

static volatile usb_mode_e s_usb_mode = USB_MODE_CLI;
static volatile bool       s_tx_enabled = false;
static volatile uint8_t    s_tx_power = 0U;
static volatile uint8_t    s_agc_pre_bits = DEFAULT_AGC_PRE_BITS;
static volatile bool       s_crc_quirk = false;

/* Telemetry & IMU counters */
static volatile uint32_t s_imu_rx_count = 0;
static volatile uint32_t s_imu_lost_count = 0;
static volatile int16_t  s_imu_last_seq = -1;
static volatile uint32_t s_tx_slot_count = 0;
static volatile uint32_t s_tx_overrun_count = 0;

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

static void compute_channel_plan(uint32_t ch_freq_khz, uint32_t *lo_mhz_out,
                                 const flrc_tx_modem_t **modem_out, int32_t *if_hz_out)
{
    /* Standard ISM2G4 channels are 2400.4 .. 2479.4 MHz (offset .4 MHz):
     * - For ch >= 2402.4 MHz: LO = whole_MHz - 1 (2401..2478 MHz), IF = +1.4 MHz
     * - For ch 2400.4, 2401.4 MHz: LO = whole_MHz + 2 (2402..2403 MHz), IF = -1.6 MHz
     * This keeps both LO and channel strictly inside 2400..2483.5 MHz ISM band! */
    uint32_t whole_mhz = ch_freq_khz / 1000U;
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

    /* M4: FLRC air-bit + split pipeline (5 MS/s plan + IRAM LUT expand with prefix cache) */
    uint8_t freq_bits[FLRC_MAX_AIR_BITS];
    flrc_tx_plan_t *plan = (flrc_tx_plan_t *)malloc(sizeof(flrc_tx_plan_t));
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
    /* Measure cached-prefix tail expand (last 188 coded bits only: skip first 580 5-MS/s ticks) */
    size_t prefix_5m = ((size_t)(s_agc_pre_bits + 21U + 32U - 1U) * 100U) / 13U;
    if (plan_ok && prefix_5m < plan->n_5m) {
        for (size_t k = 0; k < prefix_5m; ++k) {
            prefix_phase += plan->dphi_5m[k] * 8U;
        }
        (void)flrc_tx_expand_plan_40msps(&s_modem_pos, plan, prefix_5m, prefix_phase,
                                         c5_sdr_iq_buffer(), C5_SDR_MAX_IQ_WORDS, NULL);
    }
    int64_t t4 = esp_timer_get_time();
    free(plan);
    usb_printf("M4_RENDER: bits=%u samples=%u encode_us=%" PRId64 " plan_5m_us=%" PRId64
               " expand_full_us=%" PRId64 " expand_tail_us=%" PRId64 "\n",
               (unsigned)n_bits, (unsigned)n_samples, (t1 - t0), (t2 - t1), (t3 - t2), (t4 - t3));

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

        /* M5: TX -> RX turnaround + 4 MS/s RX capture (2400 samples = 600 us) + demod time */
        t0 = esp_timer_get_time();
        int rc_rxt = c5_sdr_rx_tune(2439U, 0);
        t1 = esp_timer_get_time();
        uint32_t cap_us = 0;
        int rc_cap = c5_sdr_rx_capture(C5_SDR_RX_RATE_4MSPS, 2400U, &cap_us);
        t2 = esp_timer_get_time();

        flrc_rx_result_t rx_res;
        int64_t dt0 = esp_timer_get_time();
        (void)flrc_rx_demod_4msps(c5_sdr_iq_buffer(), 2400U, 1400000,
                                  s_elrs.flrc_sync_word, s_elrs.crc_init, 4U, &rx_res);
        int64_t dt1 = esp_timer_get_time();

        usb_printf("M5_TX_TO_RX: tune_rc=%d tune_us=%" PRId64 " cap_rc=%d cap_us=%" PRIu32
                   " demod_us=%" PRId64 " noise_dbfs=%.1f\n",
                   rc_rxt, (t1 - t0), rc_cap, cap_us, (dt1 - dt0),
                   (double)rx_res.rssi_dbfs_x10 / 10.0);
    }

    c5_sdr_tx_chain_off();
    usb_printf("=== ESP32-C5 SDR BENCHMARK END ===\n");
    s_tx_enabled = was_tx;
}

/* ---------------- 1 kHz F1000 RF Scheduler Task ---------------- */

static void rf_scheduler_task(void *arg)
{
    (void)arg;
    bool radio_tx_active = false;
    int64_t next_slot_us = esp_timer_get_time() + 1000;
    int64_t last_sync_us = 0;

    /* Heap-allocated 5 MS/s plan buffer (lives in SRAM Block 2, never overlaps Block 1) */
    flrc_tx_plan_t *plan = (flrc_tx_plan_t *)malloc(sizeof(flrc_tx_plan_t));
    const flrc_tx_modem_t *cached_modem = NULL;
    uint32_t cached_sync = 0;
    uint8_t  cached_pre = 0;
    size_t   cached_prefix_5m = 0;
    uint32_t cached_prefix_phase = 0;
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
            vTaskDelay(pdMS_TO_TICKS(5));
            next_slot_us = esp_timer_get_time() + 1000;
            continue;
        }

        /* Advance ELRS 4.x slot (1 ms = 1000 Hz) */
        elrs4_tx_advance_slot(&s_elrs);
        uint32_t ch_freq_khz = elrs4_tx_curr_freq_khz(&s_elrs);
        uint32_t lo_mhz = 2439U;
        const flrc_tx_modem_t *modem = &s_modem_pos;
        int32_t if_hz = 1400000;
        compute_channel_plan(ch_freq_khz, &lo_mhz, &modem, &if_hz);

        bool is_tlm = elrs4_tx_is_tlm_slot(&s_elrs);

        if (is_tlm) {
            if (dac_inflight) {
                (void)c5_sdr_tx_replay_wait(NULL);
                dac_inflight = false;
            }
            /* Downlink telemetry RX slot (half-duplex capture at 4 MS/s) */
            if (radio_tx_active) {
                c5_sdr_tx_chain_off();
                radio_tx_active = false;
            }
            cached_modem = NULL; /* RX capture overwrites IQ_BUFFER */
            if (c5_sdr_rx_tune(lo_mhz, 0) == 0) {
                uint32_t cap_us = 0;
                if (c5_sdr_rx_capture(C5_SDR_RX_RATE_4MSPS, 2400U, &cap_us) == 0) {
                    uint32_t rx_ts = (uint32_t)esp_timer_get_time();
                    flrc_rx_result_t r;
                    if (flrc_rx_demod_4msps(c5_sdr_iq_buffer(), 2400U, if_hz,
                                            s_elrs.flrc_sync_word, s_elrs.crc_init, 4U, &r)) {
                        uint8_t crsf[ELRS4_CRSF_MAX_FRAME];
                        uint8_t crsf_len = 0;
                        if (elrs4_process_dl_packet(&s_elrs, r.payload, crsf, &crsf_len) && crsf_len > 0U) {
                            dispatch_crsf_telemetry(crsf, crsf_len, rx_ts);
                        }
                    }
                }
            }
        } else {
            /* STAGE 1 (runs on CPU IN PARALLEL with previous slot's 408 us DAC burst!):
             * Build OTA4 packet, FLRC air bits, and 5 MS/s Gaussian phase plan. */
            uint8_t ota_pkt[ELRS4_OTA4_PACKET_SIZE];
            int64_t now_us = esp_timer_get_time();
            bool send_sync = elrs4_tx_on_sync_channel(&s_elrs) &&
                             ((now_us - last_sync_us) >= 125000);
            if (send_sync) {
                elrs4_build_sync_packet(&s_elrs, ota_pkt);
                s_elrs.tx_sync_packets++;
                last_sync_us = now_us;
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
                             (cached_pre == pre_bits);
            size_t plan_start = cache_hit ? cached_prefix_5m : 0U;
            bool plan_ok = flrc_tx_prepare_plan(modem, freq_bits, n_bits, plan_start, plan);

            /* Wait for previous DAC burst to release SRAM Bank 1 */
            if (dac_inflight) {
                (void)c5_sdr_tx_replay_wait(NULL);
                dac_inflight = false;
            }

            /* STAGE 2: Fast IRAM LUT expand (reuse constant prefix if same modem/UID/preamble) */
            size_t n_samples = 0;
            if (plan_ok) {
                if (!cache_hit) {
                    n_samples = flrc_tx_expand_plan_40msps(modem, plan, 0U, 0U,
                                                           c5_sdr_iq_buffer(), C5_SDR_MAX_IQ_WORDS, NULL);
                    cached_prefix_5m = ((size_t)(pre_bits + 21U + 32U - 1U) * 100U) / 13U;
                    uint32_t ph = 0;
                    for (size_t k = 0; k < cached_prefix_5m && k < plan->n_5m; ++k) {
                        ph += plan->dphi_5m[k] * 8U;
                    }
                    cached_prefix_phase = ph;
                    cached_modem = modem;
                    cached_sync = s_elrs.flrc_sync_word;
                    cached_pre = pre_bits;
                } else {
                    n_samples = flrc_tx_expand_plan_40msps(modem, plan, cached_prefix_5m,
                                                           cached_prefix_phase,
                                                           c5_sdr_iq_buffer(), C5_SDR_MAX_IQ_WORDS, NULL);
                }
            }

            /* Turn TX chain ON or fast-retune PLL */
            int rc = 0;
            if (!radio_tx_active) {
                rc = c5_sdr_tx_chain_on(lo_mhz, 0, s_tx_power);
                if (rc == 0) radio_tx_active = true;
            } else {
                rc = c5_sdr_tx_retune_fast(lo_mhz, 0);
            }

            /* Pace precisely to 1000 us F1000 slot grid */
            while (esp_timer_get_time() < next_slot_us) {
                /* spin for microsecond F1000 timing */
            }

            /* Kick off non-blocking 40 MS/s DAC replay so Stage 1 of NEXT slot runs in parallel! */
            if (rc == 0 && n_samples > 0) {
                if (c5_sdr_tx_replay_start_40msps(n_samples, DEFAULT_DAC_SCALE) == 0) {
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
        usb_printf("STATE: tx_en=%d txb_state=%d power=%u/%u pre=%u tlm_denom=%u mode=%d\n",
                   s_tx_enabled ? 1 : 0, (int)s_txb.state, (unsigned)s_tx_power,
                   (unsigned)ELRS_TX_POWER_MAX, (unsigned)s_agc_pre_bits,
                   (unsigned)s_elrs.tlm_denom, (int)s_usb_mode);
        print_uid_info();
        usb_printf("STATS: slots=%" PRIu32 " rc_tx=%" PRIu32 " sync_tx=%" PRIu32
                   " overrun=%" PRIu32 " tlm_rx=%" PRIu32 " crsf_rx=%" PRIu32
                   " imu_rx=%" PRIu32 " imu_lost=%" PRIu32 "\n",
                   s_tx_slot_count, s_elrs.tx_rc_packets, s_elrs.tx_sync_packets,
                   s_tx_overrun_count, s_elrs.rx_tlm_packets, s_elrs.rx_crsf_frames,
                   s_imu_rx_count, s_imu_lost_count);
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
        usb_printf("OK TLM denom=%u\n", (unsigned)s_elrs.tlm_denom);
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
    elrs4_tx_init(&s_elrs, uid, ELRS4_TLM_1_8);

    /* Precompute 40 MS/s GMSK BT=1.0 LUTs for +1.4 MHz and -1.6 MHz IF */
    flrc_tx_modem_init(&s_modem_pos, 1400000, DEFAULT_DAC_PEAK, 1U);
    flrc_tx_modem_init(&s_modem_neg, -1600000, DEFAULT_DAC_PEAK, 1U);

    /* Initialize fpvbot-txbridge safety core */
    txb_core_init(&s_txb, esp_random(), 0x20261223U);

    /* Raise USB/control task priority above RF task: it blocks on USB RX most of the time
     * (< 30 us every 10 ms) so 100 Hz FX STATUS stays rock-solid without starving F1000 RF. */
    vTaskPrioritySet(NULL, configMAX_PRIORITIES - 2);

    /* Start RF F1000 scheduler task */
    xTaskCreate(rf_scheduler_task, "elrs_f1000", 6144, NULL, configMAX_PRIORITIES - 3, NULL);

    vTaskDelay(pdMS_TO_TICKS(200));
    usb_printf("\nREADY elrs-sdr-tx-esp32c5 (sdr_init=%d, power_cap=%u)\n",
               rc, (unsigned)ELRS_TX_POWER_MAX);
    print_uid_info();

    uint8_t rx_chunk[64];
    char cli_line[160];
    size_t cli_len = 0;

    for (;;) {
        int n = usb_serial_jtag_read_bytes(rx_chunk, sizeof(rx_chunk), pdMS_TO_TICKS(5));
        uint32_t now_us = (uint32_t)esp_timer_get_time();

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

        txb_core_tick(&s_txb, now_us, usb_serial_jtag_is_connected(), fx_emit_cb, NULL);
    }
}
