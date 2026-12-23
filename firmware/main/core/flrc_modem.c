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

/* 1024-entry signed Q15 cosine/sine table + 256-entry reciprocal & popcount LUTs */
static int16_t  s_cos_q15[1024];
static int16_t  s_sin_q15[1024];
static uint16_t s_recip256[256];
static uint8_t  s_pop8[256];
static bool     s_trig_ready = false;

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
    for (int i = 0; i < 256; ++i) {
        long v = lround((65536.0 * 256.0) / (256.0 + (double)i + 0.5));
        if (v > 65535) v = 65535;
        s_recip256[i] = (uint16_t)v;
        uint8_t x = (uint8_t)i;
        uint8_t c = 0;
        while (x) {
            c += (uint8_t)(x & 1U);
            x >>= 1;
        }
        s_pop8[i] = c;
    }
    s_trig_ready = true;
}

static void rebuild_tx_lut(flrc_tx_modem_t *m)
{
    for (int i = 0; i < 256; ++i) {
        int idx1024 = i * 4;
        int32_t iv = ((int32_t)s_cos_q15[idx1024] * (int32_t)m->dac_peak + 16384) >> 15;
        int32_t qv = ((int32_t)s_sin_q15[idx1024] * (int32_t)m->dac_peak + 16384) >> 15;
        if (m->iq_inv) {
            qv = -qv;
        }
        if (iv > 511) iv = 511;
        if (iv < -512) iv = -512;
        if (qv > 511) qv = 511;
        if (qv < -512) qv = -512;
        m->iq_lut[i] = flrc_pack_iq10((int16_t)iv, (int16_t)qv);
    }

    /* Precompute 128-entry 7-tap Gaussian BT=1.0 phase-step LUT (bit6=k-3 .. bit0=k+3) */
    const int32_t dphase_if = (int32_t)(((int64_t)m->if_hz * 4294967296LL) / (int64_t)FLRC_TX_FS_HZ);
    const int32_t dphase_df_unit = 68157;
    for (uint32_t w = 0; w < 128U; ++w) {
        int32_t b[7];
        for (int j = 0; j < 7; ++j) {
            b[j] = ((w >> (6 - j)) & 1U) ? 1 : -1;
        }
        int32_t shaped_q8;
        if (m->bt_mode == 0U) {
            shaped_q8 = 256 * b[3];
        } else {
            shaped_q8 = 3  * (b[0] + b[6])
                      + 21 * (b[1] + b[5])
                      + 61 * (b[2] + b[4])
                      + 86 * b[3];
        }
        m->dphi_lut[w] = (uint32_t)(dphase_if + shaped_q8 * dphase_df_unit);
    }
}

void flrc_tx_modem_init(flrc_tx_modem_t *m, int32_t if_hz, uint16_t dac_peak, uint8_t bt_mode)
{
    ensure_trig_tables();
    if (dac_peak > 511U) dac_peak = 511U;
    if (dac_peak == 0U) dac_peak = 1U;

    m->if_hz = if_hz;
    m->dac_peak = dac_peak;
    m->bt_mode = bt_mode;
    m->iq_inv = 0U;
    rebuild_tx_lut(m);
}

void flrc_tx_modem_set_iq_inv(flrc_tx_modem_t *m, uint8_t iq_inv)
{
    ensure_trig_tables();
    m->iq_inv = iq_inv ? 1U : 0U;
    rebuild_tx_lut(m);
}

/*
 * Stage 1 (ultra-fast 7-bit LUT sliding window): compute 5 MS/s BT=1.0 Gaussian phase steps.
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

    const size_t last_bit = n_bits - 1U;
    const uint32_t *dphi_lut = m->dphi_lut;
    uint32_t *dphi = plan->dphi_5m;

    /* Seed 7-bit sliding window at k = start_5m: bits [6..0] = nrz[k-3..k+3] */
    uint32_t win = 0U;
    for (int j = -3; j <= 3; ++j) {
        int idx_5m = (int)start_5m + j;
        size_t bidx;
        if (idx_5m <= 0) {
            bidx = 0U;
        } else if ((size_t)idx_5m >= n_5m) {
            bidx = last_bit;
        } else {
            bidx = ((size_t)idx_5m * 13U) / 100U;
            if (bidx > last_bit) bidx = last_bit;
        }
        win = (win << 1) | (uint32_t)(freq_bits[bidx] & 1U);
    }

    /* Advance future tap (k + 4) with Bresenham 13/100 ratio (zero divides in inner loop!) */
    size_t lead_5m = start_5m + 4U;
    uint32_t lead_num = (uint32_t)lead_5m * 13U;
    size_t bit_idx = lead_num / 100U;
    uint32_t acc_num = lead_num % 100U;
    if (bit_idx > last_bit) bit_idx = last_bit;

    dphi[start_5m] = dphi_lut[win & 0x7FU];
    size_t body_end = (n_5m > 3U) ? (n_5m - 3U) : n_5m;

    for (size_t k = start_5m + 1U; k < body_end; ++k) {
        uint32_t next_b = (uint32_t)(freq_bits[bit_idx] & 1U);
        win = ((win << 1) | next_b) & 0x7FU;
        dphi[k] = dphi_lut[win];

        acc_num += 13U;
        if (acc_num >= 100U) {
            acc_num -= 100U;
            if (bit_idx < last_bit) {
                ++bit_idx;
            }
        }
    }

    uint32_t tail_b = (uint32_t)(freq_bits[last_bit] & 1U);
    for (size_t k = (start_5m + 1U > body_end) ? (start_5m + 1U) : body_end; k < n_5m; ++k) {
        win = ((win << 1) | tail_b) & 0x7FU;
        dphi[k] = dphi_lut[win];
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

/* ---------------- Ultra-Fast Deferred-atan2 4 MS/s RX FLRC F1000 Demodulator ---------------- */

#ifdef ESP_PLATFORM
#define RX_MAX_SAMPLES 2400U
#else
#define RX_MAX_SAMPLES 4096U
#endif

static int16_t *s_rx_fi  = NULL;
static int16_t *s_rx_fq  = NULL;
static uint8_t *s_rx_sgn = NULL;

static bool ensure_rx_scratch(void)
{
    if (s_rx_fi == NULL) {
        s_rx_fi  = (int16_t *)malloc(RX_MAX_SAMPLES * sizeof(int16_t));
        s_rx_fq  = (int16_t *)malloc(RX_MAX_SAMPLES * sizeof(int16_t));
        s_rx_sgn = (uint8_t *)malloc(RX_MAX_SAMPLES * sizeof(uint8_t));
    }
    return (s_rx_fi != NULL && s_rx_fq != NULL && s_rx_sgn != NULL);
}

/* Fast 32-bit MSB index (0..31 for x > 0) without libgcc __clzsi2 call */
MODEM_IRAM static inline int fast_msb32(uint32_t x)
{
    int r = 0;
    if (x >= (1UL << 16)) { x >>= 16; r += 16; }
    if (x >= (1UL << 8))  { x >>= 8;  r += 8;  }
    if (x >= (1UL << 4))  { x >>= 4;  r += 4;  }
    if (x >= (1UL << 2))  { x >>= 2;  r += 2;  }
    if (x >= (1UL << 1))  { r += 1; }
    return r;
}

/* Fast 32-bit popcount via 256-entry byte LUT (zero libgcc __popcountsi2 call) */
MODEM_IRAM static inline int popcnt32_lut(uint32_t x)
{
    return (int)s_pop8[x & 0xFFU]
         + (int)s_pop8[(x >> 8) & 0xFFU]
         + (int)s_pop8[(x >> 16) & 0xFFU]
         + (int)s_pop8[x >> 24];
}

/* Division-free integer atan2(y, x) returning Q14 angle (+/- 16384 == +/- pi). */
MODEM_IRAM static inline int32_t fast_ratio_q12(uint32_t num, uint32_t den)
{
    int msb = fast_msb32(den);
    uint32_t top;
    uint32_t num_s;
    if (msb >= 8) {
        int sh = msb - 8;
        top = den >> sh;
        num_s = (sh >= 4) ? (num >> (sh - 4)) : (num << (4 - sh));
    } else {
        int sh = 8 - msb;
        top = den << sh;
        num_s = num << (sh + 4);
    }
    int32_t r = (int32_t)((num_s * (uint32_t)s_recip256[top - 256U]) >> 16);
    return (r > 4096) ? 4096 : r;
}

MODEM_IRAM static inline int16_t fast_atan2_q14(int32_t y, int32_t x)
{
    uint32_t ax = (uint32_t)((x < 0) ? -x : x);
    uint32_t ay = (uint32_t)((y < 0) ? -y : y);
    if ((ax | ay) == 0U) {
        return 0;
    }

    int32_t angle;
    if (ax >= ay) {
        int32_t r = fast_ratio_q12(ay, ax);
        angle = (r * (4096 + ((1424 * (4096 - r)) >> 12))) >> 12;
    } else {
        int32_t r = fast_ratio_q12(ax, ay);
        int32_t a = (r * (4096 + ((1424 * (4096 - r)) >> 12))) >> 12;
        angle = 8192 - a;
    }

    if (x < 0) {
        angle = 16384 - angle;
    }
    return (int16_t)((y < 0) ? -angle : angle);
}

/* On-demand FM discriminator at sample index n >= 1 from filtered (fi, fq) */
MODEM_IRAM static inline int16_t disc_at(const int16_t *fi, const int16_t *fq, size_t n)
{
    int32_t i1 = fi[n], q1 = fq[n];
    int32_t i0 = fi[n - 1U], q0 = fq[n - 1U];
    int32_t re = i1 * i0 + q1 * q0;
    int32_t im = q1 * i0 - i1 * q0;
    return fast_atan2_q14(im, re);
}

/* Fast 32-bit integer approx of 100 * log10(pwr_acc / (n_samples * 511^2)) in 0.1 dBFS */
MODEM_IRAM static int16_t fast_dbfs_x10(uint32_t pwr_acc, size_t n_samples)
{
    if (pwr_acc == 0U || n_samples == 0U) {
        return -900;
    }
    uint32_t mean_pwr = pwr_acc / (uint32_t)n_samples;
    if (mean_pwr == 0U) {
        return -900;
    }
    int log2_int = fast_msb32(mean_pwr);
    uint32_t frac = (log2_int >= 4) ? ((mean_pwr >> (log2_int - 4)) & 0xFU) : 0U;
    int32_t db_x10 = (log2_int * 301 + (int32_t)frac * 19) / 10 - 542;
    if (db_x10 < -900) db_x10 = -900;
    if (db_x10 > 0) db_x10 = 0;
    return (int16_t)db_x10;
}

/* Q16 samples per symbol at 4 MS/s / 650 kbps = 4,000,000 * 65536 / 650,000 = 403,298.46 */
#define RX_SPS_Q16 403298U

/* Fast SyncWord hard-decision check using on-demand atan2 (only 64 atan2 calls per candidate!) */
MODEM_IRAM static uint8_t eval_sync_at_q16(const int16_t *fi, const int16_t *fq,
                                           uint32_t start_q16, uint32_t pat_u32, uint8_t inv,
                                           int16_t *out_dc, int16_t out_sync_syms[FLRC_SYNC_BITS])
{
    int32_t disc_sum = 0;
    uint32_t p_q16 = start_q16;
    for (size_t k = 0; k < FLRC_SYNC_BITS; ++k) {
        size_t i0 = (size_t)(p_q16 >> 16);
        int32_t frac = (int32_t)((p_q16 >> 8) & 0xFFU);
        int32_t d0 = disc_at(fi, fq, i0);
        int32_t d1 = disc_at(fi, fq, i0 + 1U);
        int32_t v = (d0 * (256 - frac) + d1 * frac) >> 8;
        out_sync_syms[k] = (int16_t)v;
        disc_sum += v;
        p_q16 += RX_SPS_Q16;
    }
    int16_t dc = (int16_t)(disc_sum >> 5);
    *out_dc = dc;

    uint32_t rx_bits = 0U;
    for (size_t k = 0; k < FLRC_SYNC_BITS; ++k) {
        if ((out_sync_syms[k] - dc) >= 0) {
            rx_bits |= (1UL << k);
        }
    }
    uint32_t expected = inv ? ~pat_u32 : pat_u32;
    return (uint8_t)popcnt32_lut(rx_bits ^ expected);
}

MODEM_IRAM static bool try_decode_at_q16(const int16_t *fi, const int16_t *fq, size_t n_samples,
                                         uint32_t start_q16,
                                         uint32_t sync_word_on_air, uint16_t crc_seed16,
                                         uint8_t sync_tol, uint8_t alt, uint8_t inv,
                                         uint32_t pat_u32,
                                         int32_t *out_cfo_hz, uint8_t *out_sync_err,
                                         uint8_t out_payload[FLRC_PAYLOAD_BYTES],
                                         uint32_t *out_metric)
{
    enum { MARKER_BITS = FLRC_SYNC_BITS }; /* 32 */
    const size_t total_bits = MARKER_BITS + FLRC_CODED_BITS; /* 220 */

    uint32_t end_idx = (start_q16 + (uint32_t)(total_bits - 1U) * RX_SPS_Q16) >> 16;
    if ((start_q16 >> 16) < 2U || end_idx + 2U >= (uint32_t)n_samples) {
        return false;
    }

    int16_t dc = 0;
    int16_t sync_syms[MARKER_BITS];
    uint8_t best_err = eval_sync_at_q16(fi, fq, start_q16, pat_u32, inv, &dc, sync_syms);
    if (best_err > sync_tol) {
        return false;
    }

    int32_t abs_sum = 0;
    for (size_t k = 0; k < MARKER_BITS; ++k) {
        int32_t v = sync_syms[k] - dc;
        abs_sum += (v < 0) ? -v : v;
    }
    int32_t scale = abs_sum >> 5;
    if (scale < 16) scale = 16;
    int32_t inv_scale_q12 = (96 << 12) / scale;

    /* Feed signed soft FM discriminator samples directly into 128-state Joint MSK+Viterbi MLSD
     * (zero differential error propagation -> recovers single/multi-bit flips cleanly!) */
    int8_t freq_soft[FLRC_CODED_BITS];
    uint32_t p_q16 = start_q16 + (uint32_t)MARKER_BITS * RX_SPS_Q16;
    for (size_t k = 0; k < FLRC_CODED_BITS; ++k) {
        size_t i0 = (size_t)(p_q16 >> 16);
        int32_t frac = (int32_t)((p_q16 >> 8) & 0xFFU);
        int32_t d0 = disc_at(fi, fq, i0);
        int32_t d1 = disc_at(fi, fq, i0 + 1U);
        int32_t v = ((d0 * (256 - frac) + d1 * frac) >> 8) - dc;
        p_q16 += RX_SPS_Q16;

        if (inv) v = -v;
        int32_t sv = (v * inv_scale_q12) >> 12;
        if (sv > 127) sv = 127;
        if (sv < -127) sv = -127;
        freq_soft[k] = (int8_t)sv;
    }

    uint32_t metric = 0;
    if (!flrc_decode_f1000_msk_soft(sync_word_on_air, crc_seed16, alt, freq_soft, out_payload, &metric)) {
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

MODEM_IRAM bool flrc_rx_demod_begin(flrc_rx_ctx_t *ctx, const uint32_t *iq_words, size_t n_samples,
                                    int32_t if_hz, uint32_t sync_word_on_air,
                                    uint16_t crc_seed16, uint8_t sync_tol)
{
    if (!s_trig_ready) {
        ensure_trig_tables();
    }
    if (ctx == NULL || iq_words == NULL || n_samples < 1600U || !ensure_rx_scratch()) {
        return false;
    }
    if (n_samples > RX_MAX_SAMPLES) {
        n_samples = RX_MAX_SAMPLES;
    }

    enum { MARKER_BITS = FLRC_SYNC_BITS };
    const size_t body_span = (size_t)(((uint64_t)(MARKER_BITS + FLRC_CODED_BITS) * RX_SPS_Q16) >> 16) + 4U;
    if (n_samples <= body_span + 6U) {
        return false;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->iq_words = iq_words;
    ctx->n_samples = n_samples;
    ctx->sync_word_on_air = sync_word_on_air;
    ctx->crc_seed16 = crc_seed16;
    ctx->sync_tol = sync_tol;
    ctx->dphi_mix = (int32_t)(((int64_t)(-if_hz) * 4294967296LL) / (int64_t)FLRC_RX_FS_HZ);
    ctx->max_start = n_samples - body_span;
    ctx->scan_s = 2U;

    for (uint8_t alt = 0; alt < 2U; ++alt) {
        uint8_t prev = 1U; /* LSB of FLRC_PREAMBLE_21 (0x1E4D25) */
        uint32_t mask = 0U;
        for (size_t k = 0; k < MARKER_BITS; ++k) {
            uint8_t d = (uint8_t)((sync_word_on_air >> (31U - k)) & 1UL);
            uint8_t f = (uint8_t)(d ^ prev ^ (uint8_t)((k + alt) & 1U));
            if (f) mask |= (1UL << k);
            prev = d;
        }
        ctx->pat_u32[alt] = mask;
    }
    for (size_t k = 0; k < MARKER_BITS; ++k) {
        ctx->off[k] = (int)((k * RX_SPS_Q16 + 32768U) >> 16);
    }

    ctx->stage = 1U;
    return true;
}

MODEM_IRAM int flrc_rx_demod_step(flrc_rx_ctx_t *ctx, size_t budget_units, flrc_rx_result_t *res)
{
    if (ctx == NULL || ctx->stage == 0U) {
        return -1;
    }
    int16_t *rx_fi  = s_rx_fi;
    int16_t *rx_fq  = s_rx_fq;
    uint8_t *rx_sgn = s_rx_sgn;

    if (ctx->stage == 1U) {
        /* Pass 1: register-resident 5-tap boxcar + mix + FM sign (zero atan2, zero div!) */
        const uint32_t *iq_words = ctx->iq_words;
        const int16_t *cos_q15 = s_cos_q15;
        const int16_t *sin_q15 = s_sin_q15;
        uint32_t mix_phase = ctx->mix_phase;
        const uint32_t dphi_mix = (uint32_t)ctx->dphi_mix;

        int32_t b0_i = ctx->b0_i, b1_i = ctx->b1_i, b2_i = ctx->b2_i, b3_i = ctx->b3_i, b4_i = ctx->b4_i;
        int32_t b0_q = ctx->b0_q, b1_q = ctx->b1_q, b2_q = ctx->b2_q, b3_q = ctx->b3_q, b4_q = ctx->b4_q;
        int32_t prev_i = ctx->prev_i, prev_q = ctx->prev_q;
        uint32_t pwr_acc = ctx->pwr_acc;
        size_t pwr_cnt = ctx->pwr_cnt;

        size_t end_n = ctx->cur_n + budget_units;
        if (end_n > ctx->n_samples) {
            end_n = ctx->n_samples;
        }

        for (size_t n = ctx->cur_n; n < end_n; ++n) {
            uint32_t w = iq_words[n];
            int32_t raw_i = ((int32_t)(w << 22)) >> 22;
            int32_t raw_q = ((int32_t)(w << 12)) >> 22;
            if ((n & 3U) == 0U) {
                pwr_acc += (uint32_t)(raw_i * raw_i + raw_q * raw_q);
                pwr_cnt++;
            }

            uint32_t idx = mix_phase >> 22;
            int32_t c = cos_q15[idx];
            int32_t s = sin_q15[idx];
            mix_phase += dphi_mix;

            int32_t bb_i = (raw_i * c - raw_q * s) >> 15;
            int32_t bb_q = (raw_i * s + raw_q * c) >> 15;

            b4_i = b3_i; b3_i = b2_i; b2_i = b1_i; b1_i = b0_i; b0_i = bb_i;
            b4_q = b3_q; b3_q = b2_q; b2_q = b1_q; b1_q = b0_q; b0_q = bb_q;
            int32_t sum_i = b0_i + b1_i + b2_i + b3_i + b4_i;
            int32_t sum_q = b0_q + b1_q + b2_q + b3_q + b4_q;

            rx_fi[n] = (int16_t)sum_i;
            rx_fq[n] = (int16_t)sum_q;
            int32_t im = sum_q * prev_i - sum_i * prev_q;
            rx_sgn[n] = (im >= 0) ? 1U : 0U;
            prev_i = sum_i;
            prev_q = sum_q;
        }

        ctx->cur_n = end_n;
        ctx->mix_phase = mix_phase;
        ctx->b0_i = b0_i; ctx->b1_i = b1_i; ctx->b2_i = b2_i; ctx->b3_i = b3_i; ctx->b4_i = b4_i;
        ctx->b0_q = b0_q; ctx->b1_q = b1_q; ctx->b2_q = b2_q; ctx->b3_q = b3_q; ctx->b4_q = b4_q;
        ctx->prev_i = prev_i; ctx->prev_q = prev_q;
        ctx->pwr_acc = pwr_acc;
        ctx->pwr_cnt = pwr_cnt;

        if (end_n >= ctx->n_samples) {
            ctx->rssi_dbfs_x10 = fast_dbfs_x10(pwr_acc, pwr_cnt);
            ctx->stage = 2U;
        }
        return 0;
    }

    /* Pass 2: 2-sample stride 32-bit SyncWord scan + on-demand atan2/Viterbi */
    enum { MARKER_BITS = FLRC_SYNC_BITS };
    const int err_thresh = (int)ctx->sync_tol + 2;
    const int inv_thresh = 32 - err_thresh;
    const int *off = ctx->off;
    const uint32_t pat0 = ctx->pat_u32[0];
    const uint32_t pat1 = ctx->pat_u32[1];

    size_t steps = 0;
    for (size_t s = ctx->scan_s; s < ctx->max_start; s += 2U) {
        if (steps >= budget_units) {
            ctx->scan_s = s;
            return 0;
        }
        steps++;

        const uint8_t *base = &rx_sgn[s];
        uint32_t rx_w = 0U;
        for (size_t k = 0U; k < MARKER_BITS; ++k) {
            rx_w |= ((uint32_t)base[off[k]] << k);
        }

        int hd0 = popcnt32_lut(rx_w ^ pat0);
        int hd1 = popcnt32_lut(rx_w ^ pat1);
        for (uint8_t alt = 0; alt < 2U; ++alt) {
            int hd = (alt == 0U) ? hd0 : hd1;
            if (hd <= err_thresh || hd >= inv_thresh) {
                uint8_t inv = (hd >= inv_thresh) ? 1U : 0U;
                int best_step = 0;
                uint8_t best_serr = 255U;
                int second_step = 0;
                uint8_t second_serr = 255U;
                int16_t tmp_syms[MARKER_BITS];

                for (int step = -3; step <= 3; ++step) {
                    int32_t rq = (int32_t)(s << 16) + step * 32768;
                    if (rq < (2 << 16)) continue;
                    int16_t tmp_dc = 0;
                    uint8_t serr = eval_sync_at_q16(rx_fi, rx_fq, (uint32_t)rq,
                                                    ctx->pat_u32[alt], inv, &tmp_dc, tmp_syms);
                    if (serr < best_serr) {
                        second_serr = best_serr;
                        second_step = best_step;
                        best_serr = serr;
                        best_step = step;
                    } else if (serr < second_serr) {
                        second_serr = serr;
                        second_step = step;
                    }
                }

                int cand_steps[2] = {best_step, second_step};
                uint8_t cand_errs[2] = {best_serr, second_serr};
                for (int ci = 0; ci < 2; ++ci) {
                    if (cand_errs[ci] > ctx->sync_tol) continue;
                    if (ci == 1 && cand_steps[1] == cand_steps[0]) continue;
                    int32_t refined_q16 = (int32_t)(s << 16) + cand_steps[ci] * 32768;
                    int32_t cfo = 0;
                    uint8_t serr = 0;
                    uint32_t metric = 0;
                    uint8_t payload[FLRC_PAYLOAD_BYTES];
                    if (try_decode_at_q16(rx_fi, rx_fq, ctx->n_samples, (uint32_t)refined_q16,
                                          ctx->sync_word_on_air, ctx->crc_seed16, ctx->sync_tol,
                                          alt, inv, ctx->pat_u32[alt],
                                          &cfo, &serr, payload, &metric)) {
                        memset(res, 0, sizeof(*res));
                        res->found = true;
                        memcpy(res->payload, payload, FLRC_PAYLOAD_BYTES);
                        res->sync_sample = (int32_t)((refined_q16 + 32768) >> 16);
                        res->cfo_hz = cfo;
                        res->sync_errors = serr;
                        res->viterbi_metric = metric;
                        res->rssi_dbfs_x10 = ctx->rssi_dbfs_x10;
                        ctx->stage = 0U;
                        return 1;
                    }
                }
                /* Yield back to caller after running sync-refinement/Viterbi so slot deadline is never exceeded */
                ctx->scan_s = s + 2U;
                return 0;
            }
        }
    }

    memset(res, 0, sizeof(*res));
    res->rssi_dbfs_x10 = ctx->rssi_dbfs_x10;
    ctx->stage = 0U;
    return -1;
}

MODEM_IRAM bool flrc_rx_demod_4msps(const uint32_t *iq_words, size_t n_samples,
                                    int32_t if_hz, uint32_t sync_word_on_air,
                                    uint16_t crc_seed16, uint8_t sync_tol,
                                    flrc_rx_result_t *res)
{
    memset(res, 0, sizeof(*res));
    flrc_rx_ctx_t ctx;
    if (!flrc_rx_demod_begin(&ctx, iq_words, n_samples, if_hz,
                             sync_word_on_air, crc_seed16, sync_tol)) {
        return false;
    }
    int rc = 0;
    while ((rc = flrc_rx_demod_step(&ctx, 4096U, res)) == 0) {
        /* run to completion */
    }
    return (rc == 1);
}
