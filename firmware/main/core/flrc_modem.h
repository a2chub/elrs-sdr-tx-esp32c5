#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "flrc_codec.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ESP32-C5 dump engine constants */
#define FLRC_TX_FS_HZ           40000000U   /* 40 MS/s DAC replay */
#define FLRC_TX_MAX_SAMPLES     16383U      /* 14-bit DAC_TRIG_COUNT max */
#define FLRC_RX_FS_HZ           4000000U    /* 4 MS/s RX capture */
#define FLRC_BITRATE_HZ         650000U     /* ELRS F1000: 650 kbps */

typedef struct {
    int32_t if_hz;          /* Complex digital IF offset in Hz (e.g., +1400000 Hz) */
    uint16_t dac_peak;      /* DAC amplitude peak 1..511 (default ~320) */
    uint8_t bt_mode;        /* 0 = off (rectangular MSK), 1 = BT 1.0 Gaussian */
    uint8_t iq_inv;         /* 0 = I + jQ (USB), 1 = I - jQ (LSB conjugate) */
    uint32_t iq_lut[256];   /* Pre-packed 10-bit (I | (Q<<10)) 1 KiB cache-resident LUT */
    uint32_t dphi_lut[128]; /* Precomputed 7-tap Gaussian 5 MS/s phase step LUT (512 B) */
} flrc_tx_modem_t;

/* Intermediate 5 MS/s phase-step plan (can be computed while DAC replays previous burst) */
typedef struct {
    uint32_t dphi_5m[2048];
    size_t   n_5m;
    size_t   n_out;
} flrc_tx_plan_t;

typedef struct {
    bool found;
    uint8_t payload[FLRC_PAYLOAD_BYTES];
    int32_t sync_sample;
    int32_t cfo_hz;
    uint8_t sync_errors;
    uint32_t viterbi_metric;
    int16_t rssi_dbfs_x10;  /* Estimated burst RMS power in 0.1 dBFS */
} flrc_rx_result_t;

/* Pack signed 10-bit I/Q (-512..+511) into ESP32-C5 32-bit dump word */
static inline uint32_t flrc_pack_iq10(int16_t i_val, int16_t q_val)
{
    return ((uint32_t)((uint16_t)i_val & 0x3FFU)) |
           (((uint32_t)((uint16_t)q_val & 0x3FFU)) << 10);
}

/* Unpack signed 10-bit I/Q from ESP32-C5 32-bit dump word */
static inline void flrc_unpack_iq10(uint32_t word, int16_t *i_out, int16_t *q_out)
{
    int16_t i_raw = (int16_t)(word & 0x3FFU);
    int16_t q_raw = (int16_t)((word >> 10) & 0x3FFU);
    if (i_raw & 0x200) i_raw |= (int16_t)0xFC00;
    if (q_raw & 0x200) q_raw |= (int16_t)0xFC00;
    *i_out = i_raw;
    *q_out = q_raw;
}

/* Initialize TX modem and precompute packed 256-entry constant-envelope LUT. */
void flrc_tx_modem_init(flrc_tx_modem_t *m, int32_t if_hz, uint16_t dac_peak, uint8_t bt_mode);
void flrc_tx_modem_set_iq_inv(flrc_tx_modem_t *m, uint8_t iq_inv);

/* Split pipeline API for 1000 Hz F1000 real-time operation:
 * Stage 1 (CPU-parallel during previous DAC replay): compute 5 MS/s Gaussian phase increments.
 * Stage 2 (fast IRAM write to SRAM Bank 1): expand LUT words from skip_5m..n_5m. */
bool flrc_tx_prepare_plan(const flrc_tx_modem_t *m,
                          const uint8_t *freq_bits, size_t n_bits,
                          size_t start_5m, flrc_tx_plan_t *plan);

size_t flrc_tx_expand_plan_40msps(const flrc_tx_modem_t *m,
                                  const flrc_tx_plan_t *plan,
                                  size_t start_5m, uint32_t start_phase,
                                  uint32_t *out_iq_words, size_t max_samples,
                                  uint32_t *end_phase_out);

/* Convenience one-shot renderer (calls prepare + expand). */
size_t flrc_tx_render_40msps(const flrc_tx_modem_t *m,
                             const uint8_t *freq_bits, size_t n_bits,
                             uint32_t *out_iq_words, size_t max_samples);

/* Demodulate an FLRC F1000 packet from 4 MS/s raw packed I/Q words (one-shot). */
bool flrc_rx_demod_4msps(const uint32_t *iq_words, size_t n_samples,
                         int32_t if_hz, uint32_t sync_word_on_air,
                         uint16_t crc_seed16, uint8_t sync_tol,
                         flrc_rx_result_t *res);

/* Incremental / time-sliced 4 MS/s RX demodulator for zero-overrun half-duplex scheduling.
 * Call flrc_rx_demod_begin(), then repeatedly call flrc_rx_demod_step() with a small work
 * budget until it returns 1 (packet found) or -1 (finished, no packet). Returns 0 if more work. */
typedef struct {
    const uint32_t *iq_words;
    size_t   n_samples;
    uint32_t sync_word_on_air;
    uint16_t crc_seed16;
    uint8_t  sync_tol;
    uint8_t  stage;       /* 0 = idle, 1 = Pass 1 (mix+LPF+sign), 2 = Pass 2 (sync+Viterbi) */
    size_t   cur_n;
    uint32_t mix_phase;
    int32_t  dphi_mix;
    int32_t  b0_i, b1_i, b2_i, b3_i, b4_i;
    int32_t  b0_q, b1_q, b2_q, b3_q, b4_q;
    int32_t  prev_i, prev_q;
    uint32_t pwr_acc;
    size_t   pwr_cnt;
    size_t   scan_s;
    size_t   max_start;
    uint32_t pat_u32[2];
    int      off[FLRC_SYNC_BITS];
    int16_t  rssi_dbfs_x10;
} flrc_rx_ctx_t;

bool flrc_rx_demod_begin(flrc_rx_ctx_t *ctx, const uint32_t *iq_words, size_t n_samples,
                         int32_t if_hz, uint32_t sync_word_on_air,
                         uint16_t crc_seed16, uint8_t sync_tol);
int  flrc_rx_demod_step(flrc_rx_ctx_t *ctx, size_t budget_units, flrc_rx_result_t *res);

#ifdef __cplusplus
}
#endif
