#include "flrc_modem.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define MODEM_IRAM IRAM_ATTR
#else
#define MODEM_IRAM
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* 1024-entry signed Q15 cosine/sine table for fast LUT and RX downconversion */
static int16_t s_cos_q15[1024];
static int16_t s_sin_q15[1024];
static bool s_trig_ready = false;

static void ensure_trig_tables(void)
{
    if (s_trig_ready) {
        return;
    }
    for (int i = 0; i < 1024; ++i) {
        double ang = (2.0 * M_PI * (double)i) / 1024.0;
        long c = lround(cos(ang) * 32767.0);
        long s = lround(sin(ang) * 32767.0);
        if (c > 32767) c = 32767;
        if (c < -32767) c = -32767;
        if (s > 32767) s = 32767;
        if (s < -32767) s = -32767;
        s_cos_q15[i] = (int16_t)c;
        s_sin_q15[i] = (int16_t)s;
    }
    s_trig_ready = true;
}

void flrc_tx_modem_init(flrc_tx_modem_t *m, int32_t if_hz, uint16_t dac_peak, uint8_t bt_mode)
{
    ensure_trig_tables();
    if (dac_peak > 511U) dac_peak = 511U;
    if (dac_peak == 0U) dac_peak = 1U;

    m->if_hz = if_hz;
    m->dac_peak = dac_peak;
    m->bt_mode = bt_mode;

    for (int i = 0; i < 256; ++i) {
        int idx1024 = i * 4;
        int32_t iv = ((int32_t)s_cos_q15[idx1024] * (int32_t)dac_peak + 16384) >> 15;
        int32_t qv = ((int32_t)s_sin_q15[idx1024] * (int32_t)dac_peak + 16384) >> 15;
        if (iv > 511) iv = 511;
        if (iv < -512) iv = -512;
        if (qv > 511) qv = 511;
        if (qv < -512) qv = -512;
        m->iq_lut[i] = flrc_pack_iq10((int16_t)iv, (int16_t)qv);
    }
}

/*
 * Stage 1 (CPU-parallel during previous DAC replay): compute 5 MS/s BT=1.0 Gaussian phase steps.
 */
MODEM_IRAM bool flrc_tx_prepare_plan(const flrc_tx_modem_t *m,
                                     const uint8_t *freq_bits, size_t n_bits,
                                     size_t start_5m, flrc_tx_plan_t *plan)
{
    if (m == NULL || freq_bits == NULL || plan == NULL || n_bits == 0U) {
        return false;
    }

    size_t total_40m = (n_bits * 800U + 6U) / 13U;
    size_t n_5m = (total_40m + 7U) / 8U;
    size_t n_out = n_5m * 8U;
    if (n_out > FLRC_TX_MAX_SAMPLES || n_5m > 2048U || n_5m < 8U) {
        return false;
    }
    if (start_5m > n_5m) {
        start_5m = 0U;
    }

    const int32_t dphase_if = (int32_t)(((int64_t)m->if_hz * 4294967296LL) / (int64_t)FLRC_TX_FS_HZ);
    const int32_t dphase_df_unit = 68157;

    /* Only need NRZ samples from max(0, start_5m - 3) to n_5m + 2 for 7-tap Gaussian FIR */
    int8_t nrz_pad[2056];
    int8_t *nrz = &nrz_pad[3];

    size_t nrz_begin = (start_5m >= 3U) ? (start_5m - 3U) : 0U;
    uint32_t total_num = (uint32_t)nrz_begin * 13U;
    size_t bit_idx = total_num / 100U;
    uint32_t acc_num = total_num % 100U;
    const size_t last_bit = n_bits - 1U;
    if (bit_idx > last_bit) bit_idx = last_bit;

    for (size_t k = nrz_begin; k < n_5m; ++k) {
        nrz[k] = freq_bits[bit_idx] ? 1 : -1;
        acc_num += 13U;
        if (acc_num >= 100U) {
            acc_num -= 100U;
            if (bit_idx < last_bit) {
                ++bit_idx;
            }
        }
    }
    if (nrz_begin == 0U) {
        nrz[-3] = nrz[-2] = nrz[-1] = nrz[0];
    }
    nrz[n_5m] = nrz[n_5m + 1U] = nrz[n_5m + 2U] = nrz[n_5m - 1U];

    uint32_t *dphi = plan->dphi_5m;
    if (m->bt_mode == 0U) {
        const uint32_t dphi_pos = (uint32_t)(dphase_if + 256 * dphase_df_unit);
        const uint32_t dphi_neg = (uint32_t)(dphase_if - 256 * dphase_df_unit);
        for (size_t k = start_5m; k < n_5m; ++k) {
            dphi[k] = (nrz[k] > 0) ? dphi_pos : dphi_neg;
        }
    } else {
        for (size_t k = start_5m; k < n_5m; ++k) {
            int32_t shaped_q8 = 3  * ((int32_t)nrz[k - 3] + (int32_t)nrz[k + 3])
                              + 21 * ((int32_t)nrz[k - 2] + (int32_t)nrz[k + 2])
                              + 61 * ((int32_t)nrz[k - 1] + (int32_t)nrz[k + 1])
                              + 86 * (int32_t)nrz[k];
            dphi[k] = (uint32_t)(dphase_if + shaped_q8 * dphase_df_unit);
        }
    }

    plan->n_5m = n_5m;
    plan->n_out = n_out;
    return true;
}

/*
 * Stage 2 (fast IRAM write to SRAM Bank 1): expand 5 MS/s phase steps into 40 MS/s packed I/Q words.
 * Supports skipping an already-rendered constant prefix (start_5m > 0) for ~30% extra speedup!
 */
MODEM_IRAM size_t flrc_tx_expand_plan_40msps(const flrc_tx_modem_t *m,
                                             const flrc_tx_plan_t *plan,
                                             size_t start_5m, uint32_t start_phase,
                                             uint32_t *out_iq_words, size_t max_samples,
                                             uint32_t *end_phase_out)
{
    if (m == NULL || plan == NULL || out_iq_words == NULL || plan->n_out > max_samples) {
        return 0;
    }

    uint32_t phase = start_phase;
    const uint32_t *lut = m->iq_lut;
    const uint32_t *dphi = plan->dphi_5m;
    const size_t n_5m = plan->n_5m;
    uint32_t *dst = out_iq_words + start_5m * 8U;

    for (size_t k = start_5m; k < n_5m; ++k) {
        uint32_t u_dphi = dphi[k];
        phase += u_dphi; dst[0] = lut[phase >> 24];
        phase += u_dphi; dst[1] = lut[phase >> 24];
        phase += u_dphi; dst[2] = lut[phase >> 24];
        phase += u_dphi; dst[3] = lut[phase >> 24];
        phase += u_dphi; dst[4] = lut[phase >> 24];
        phase += u_dphi; dst[5] = lut[phase >> 24];
        phase += u_dphi; dst[6] = lut[phase >> 24];
        phase += u_dphi; dst[7] = lut[phase >> 24];
        dst += 8;
    }

    /* Smooth 32-sample (0.8 us) linear amplitude ramp at edges */
    const size_t ramp = 32U;
    const size_t n_out = plan->n_out;
    if (n_out > 2U * ramp) {
        if (start_5m == 0U) {
            for (size_t i = 0; i < ramp; ++i) {
                int16_t iv, qv;
                int32_t gain = (int32_t)(i + 1U);
                flrc_unpack_iq10(out_iq_words[i], &iv, &qv);
                out_iq_words[i] = flrc_pack_iq10((int16_t)((iv * gain) >> 5),
                                                 (int16_t)((qv * gain) >> 5));
            }
        }
        for (size_t i = 0; i < ramp; ++i) {
            int16_t iv, qv;
            int32_t gain = (int32_t)(i + 1U);
            size_t tail_i = n_out - 1U - i;
            flrc_unpack_iq10(out_iq_words[tail_i], &iv, &qv);
            out_iq_words[tail_i] = flrc_pack_iq10((int16_t)((iv * gain) >> 5),
                                                  (int16_t)((qv * gain) >> 5));
        }
    }

    if (end_phase_out != NULL) {
        *end_phase_out = phase;
    }
    return n_out;
}

size_t flrc_tx_render_40msps(const flrc_tx_modem_t *m,
                             const uint8_t *freq_bits, size_t n_bits,
                             uint32_t *out_iq_words, size_t max_samples)
{
    flrc_tx_plan_t plan;
    if (!flrc_tx_prepare_plan(m, freq_bits, n_bits, 0U, &plan)) {
        return 0;
    }
    return flrc_tx_expand_plan_40msps(m, &plan, 0U, 0U, out_iq_words, max_samples, NULL);
}

/* ---------------- All-Integer Fast 4 MS/s RX FLRC F1000 Demodulator ---------------- */

#define RX_MAX_SAMPLES 4096U

static int16_t *s_rx_disc = NULL;

static int16_t *ensure_rx_disc(void)
{
    if (s_rx_disc == NULL) {
        s_rx_disc = (int16_t *)malloc(RX_MAX_SAMPLES * sizeof(int16_t));
    }
    return s_rx_disc;
}

/* Fast integer atan2(y, x) returning Q14 angle where +/- 16384 == +/- pi (zero float).
 * Uses octant reduction + 2nd-order rational approximation accurate to < 0.005 rad. */
MODEM_IRAM static inline int16_t fast_atan2_q14(int32_t y, int32_t x)
{
    int32_t ax = (x < 0) ? -x : x;
    int32_t ay = (y < 0) ? -y : y;
    int32_t angle;

    if (ax == 0 && ay == 0) {
        return 0;
    }

    /* Scale down if operands risk overflow in 32-bit shift */
    while ((ax | ay) > 0x0007FFFF) {
        ax >>= 2;
        ay >>= 2;
    }

    if (ax >= ay) {
        /* 0 .. pi/4 (0 .. 4096): r = ay / ax in [0..4096] */
        int32_t r = (ay << 12) / (ax ? ax : 1);
        /* atan(u) ≈ u * (pi/4 + 0.273*(1-u)) -> in Q14: r * (4096 + ((1424 * (4096 - r)) >> 12)) >> 12 */
        angle = (r * (4096 + ((1424 * (4096 - r)) >> 12))) >> 12;
    } else {
        int32_t r = (ax << 12) / (ay ? ay : 1);
        int32_t a = (r * (4096 + ((1424 * (4096 - r)) >> 12))) >> 12;
        angle = 8192 - a;
    }

    if (x < 0) {
        angle = 16384 - angle;
    }
    return (int16_t)((y < 0) ? -angle : angle);
}

/* Q16 samples per symbol at 4 MS/s / 650 kbps = 4,000,000 * 65536 / 650,000 = 403,298.46 */
#define RX_SPS_Q16 403298U

static bool try_decode_at_q16(const int16_t *disc, size_t n_samples,
                              uint32_t start_q16,
                              uint32_t sync_word_on_air, uint16_t crc_seed16,
                              uint8_t sync_tol, uint8_t alt, uint8_t inv,
                              int32_t *out_cfo_hz, uint8_t *out_sync_err,
                              uint8_t out_payload[FLRC_PAYLOAD_BYTES],
                              uint32_t *out_metric)
{
    enum { MARKER_BITS = FLRC_PREAMBLE_21_BITS + FLRC_SYNC_BITS }; /* 53 */
    const size_t total_bits = MARKER_BITS + FLRC_CODED_BITS;       /* 241 */

    uint32_t end_idx = (start_q16 + (uint32_t)(total_bits - 1U) * RX_SPS_Q16) >> 16;
    if ((start_q16 >> 16) < 2U || end_idx + 2U >= (uint32_t)n_samples) {
        return false;
    }

    uint8_t exp_marker[MARKER_BITS];
    size_t mp = 0;
    for (int b = (int)FLRC_PREAMBLE_21_BITS - 1; b >= 0; --b) {
        exp_marker[mp++] = (uint8_t)((FLRC_PREAMBLE_21 >> b) & 1UL);
    }
    for (int b = 31; b >= 0; --b) {
        exp_marker[mp++] = (uint8_t)((sync_word_on_air >> b) & 1UL);
    }

    int32_t disc_sum = 0;
    int16_t raw_sym[MARKER_BITS + FLRC_CODED_BITS];
    uint32_t p_q16 = start_q16;
    for (size_t k = 0; k < total_bits; ++k) {
        size_t i0 = (size_t)(p_q16 >> 16);
        int32_t frac = (int32_t)((p_q16 >> 8) & 0xFFU);
        int32_t v = ((int32_t)disc[i0] * (256 - frac) + (int32_t)disc[i0 + 1U] * frac) >> 8;
        raw_sym[k] = (int16_t)v;
        if (k < MARKER_BITS) {
            disc_sum += v;
        }
        p_q16 += RX_SPS_Q16;
    }
    int16_t dc = (int16_t)(disc_sum / (int32_t)MARKER_BITS);

    uint8_t freq_marker[MARKER_BITS];
    for (size_t k = 0; k < MARKER_BITS; ++k) {
        freq_marker[k] = (raw_sym[k] - dc) >= 0 ? 1U : 0U;
    }

    uint8_t dec_marker[MARKER_BITS];
    uint8_t best_err = 255U;
    for (uint8_t init_prev = 0; init_prev < 2U; ++init_prev) {
        flrc_msk_decode(freq_marker, MARKER_BITS, dec_marker, alt, inv, init_prev);
        uint8_t err = 0;
        for (size_t k = 0; k < MARKER_BITS; ++k) {
            if (dec_marker[k] != exp_marker[k]) {
                ++err;
            }
        }
        if (err < best_err) {
            best_err = err;
        }
    }

    if (best_err > sync_tol) {
        return false;
    }

    /* Known last bit of sync word seeds differential MSK decoder for coded body */
    uint8_t prev = exp_marker[MARKER_BITS - 1U];

    int32_t abs_sum = 0;
    for (size_t k = 0; k < MARKER_BITS; ++k) {
        int32_t v = raw_sym[k] - dc;
        abs_sum += (v < 0) ? -v : v;
    }
    int32_t scale = abs_sum / (int32_t)MARKER_BITS;
    if (scale < 16) scale = 16;

    int8_t coded_soft[FLRC_CODED_BITS];
    for (size_t k = 0; k < FLRC_CODED_BITS; ++k) {
        size_t idx = MARKER_BITS + k;
        int32_t v = raw_sym[idx] - dc;
        if (inv) v = -v;
        uint8_t f_hard = (v >= 0) ? 1U : 0U;
        uint8_t d_hard = (uint8_t)(prev ^ f_hard ^ (uint8_t)((idx + alt) & 1U));

        int32_t mag = ((v < 0 ? -v : v) * 96) / scale;
        if (mag > 127) mag = 127;
        if (mag < 1) mag = 1;
        coded_soft[k] = d_hard ? (int8_t)mag : (int8_t)(-mag);
        prev = d_hard;
    }

    uint32_t metric = 0;
    if (!flrc_decode_f1000_body(sync_word_on_air, crc_seed16, coded_soft, out_payload, &metric)) {
        return false;
    }

    if (out_cfo_hz != NULL) {
        *out_cfo_hz = (int32_t)(((int64_t)dc * (int64_t)FLRC_RX_FS_HZ) / 32768LL);
    }
    if (out_sync_err != NULL) {
        *out_sync_err = best_err;
    }
    if (out_metric != NULL) {
        *out_metric = metric;
    }
    return true;
}

bool flrc_rx_demod_4msps(const uint32_t *iq_words, size_t n_samples,
                         int32_t if_hz, uint32_t sync_word_on_air,
                         uint16_t crc_seed16, uint8_t sync_tol,
                         flrc_rx_result_t *res)
{
    ensure_trig_tables();
    memset(res, 0, sizeof(*res));
    int16_t *rx_disc = ensure_rx_disc();
    if (iq_words == NULL || n_samples < 1600U || rx_disc == NULL) {
        return false;
    }
    if (n_samples > RX_MAX_SAMPLES) {
        n_samples = RX_MAX_SAMPLES;
    }

    int32_t dphi_mix = (int32_t)(((int64_t)(-if_hz) * 4294967296LL) / (int64_t)FLRC_RX_FS_HZ);
    uint32_t mix_phase = 0;

    int32_t hist_i[5] = {0}, hist_q[5] = {0};
    int32_t sum_i = 0, sum_q = 0;
    size_t h_idx = 0;
    int32_t prev_i = 0, prev_q = 0;
    uint64_t pwr_sum = 0;

    for (size_t n = 0; n < n_samples; ++n) {
        int16_t raw_i, raw_q;
        flrc_unpack_iq10(iq_words[n], &raw_i, &raw_q);
        pwr_sum += (uint64_t)((int32_t)raw_i * raw_i + (int32_t)raw_q * raw_q);

        uint32_t idx = mix_phase >> 22;
        int32_t c = s_cos_q15[idx];
        int32_t s = s_sin_q15[idx];
        mix_phase += (uint32_t)dphi_mix;

        int32_t bb_i = ((int32_t)raw_i * c - (int32_t)raw_q * s) >> 15;
        int32_t bb_q = ((int32_t)raw_i * s + (int32_t)raw_q * c) >> 15;

        sum_i += bb_i - hist_i[h_idx];
        sum_q += bb_q - hist_q[h_idx];
        hist_i[h_idx] = bb_i;
        hist_q[h_idx] = bb_q;
        if (++h_idx == 5U) h_idx = 0;

        int32_t fi = sum_i;
        int32_t fq = sum_q;

        if (n > 0U) {
            /* fi, fq <= 5 * 512 = 2560 -> product <= 1.3e7, fits int32 cleanly! */
            int32_t re = fi * prev_i + fq * prev_q;
            int32_t im = fq * prev_i - fi * prev_q;
            rx_disc[n] = fast_atan2_q14(im, re);
        } else {
            rx_disc[0] = 0;
        }
        prev_i = fi;
        prev_q = fq;
    }

    double rms_ratio = (double)pwr_sum / ((double)n_samples * 511.0 * 511.0);
    if (rms_ratio > 1e-9) {
        res->rssi_dbfs_x10 = (int16_t)(100.0 * log10(rms_ratio));
    } else {
        res->rssi_dbfs_x10 = -900;
    }

    /* Build expected 53-bit precoded marker (bits 1..52 = 52 bits) */
    enum { MARKER_BITS = FLRC_PREAMBLE_21_BITS + FLRC_SYNC_BITS };
    uint8_t exp_data[MARKER_BITS];
    size_t mp = 0;
    for (int b = (int)FLRC_PREAMBLE_21_BITS - 1; b >= 0; --b) {
        exp_data[mp++] = (uint8_t)((FLRC_PREAMBLE_21 >> b) & 1UL);
    }
    for (int b = 31; b >= 0; --b) {
        exp_data[mp++] = (uint8_t)((sync_word_on_air >> b) & 1UL);
    }

    int8_t pat[2][MARKER_BITS];
    for (uint8_t alt = 0; alt < 2U; ++alt) {
        uint8_t fbits[MARKER_BITS];
        flrc_msk_precode(exp_data, MARKER_BITS, fbits, alt);
        for (size_t k = 0; k < MARKER_BITS; ++k) {
            pat[alt][k] = fbits[k] ? 1 : -1;
        }
    }

    const size_t body_span = (size_t)(((uint64_t)(MARKER_BITS + FLRC_CODED_BITS) * RX_SPS_Q16) >> 16) + 4U;
    if (n_samples <= body_span + 8U) {
        return false;
    }
    size_t max_start = n_samples - body_span;

    int off[MARKER_BITS];
    for (size_t k = 0; k < MARKER_BITS; ++k) {
        off[k] = (int)((k * RX_SPS_Q16 + 32768U) >> 16);
    }

    /* Fast coarse scan with 2-sample stride (since 1 symbol = 6.15 samples, 2-sample stride
     * always lands within +/- 1 sample of symbol center, then fine search checks +/- 1.5 samples). */
    const int thresh = 52 - 2 * ((int)sync_tol + 4);
    for (size_t s = 4U; s < max_start; s += 2U) {
        for (uint8_t alt = 0; alt < 2U; ++alt) {
            int score = 0;
            const int8_t *p = pat[alt];
            for (size_t k = 1U; k < MARKER_BITS; ++k) {
                int16_t v = rx_disc[s + (size_t)off[k]];
                score += (v >= 0) ? (int)p[k] : -(int)p[k];
            }
            int abs_score = (score < 0) ? -score : score;
            if (abs_score >= thresh) {
                uint8_t inv = (score < 0) ? 1U : 0U;
                for (int step = -3; step <= 3; ++step) {
                    int32_t refined_q16 = (int32_t)(s << 16) + step * 32768;
                    if (refined_q16 < 0) continue;
                    int32_t cfo = 0;
                    uint8_t serr = 0;
                    uint32_t metric = 0;
                    uint8_t payload[FLRC_PAYLOAD_BYTES];
                    if (try_decode_at_q16(rx_disc, n_samples, (uint32_t)refined_q16,
                                          sync_word_on_air, crc_seed16, sync_tol,
                                          alt, inv, &cfo, &serr, payload, &metric)) {
                        res->found = true;
                        memcpy(res->payload, payload, FLRC_PAYLOAD_BYTES);
                        res->sync_sample = (int32_t)((refined_q16 + 32768) >> 16);
                        res->cfo_hz = cfo;
                        res->sync_errors = serr;
                        res->viterbi_metric = metric;
                        return true;
                    }
                }
            }
        }
    }

    return false;
}
