#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Compile-time safety cap for TX power step (0 = weakest, max 15).
 * Keep at 0 for lab/bench compliance unless explicitly authorized. */
#ifndef ELRS_TX_POWER_MAX
#define ELRS_TX_POWER_MAX 0U
#endif

#define C5_SDR_IQ_BUF_ADDR   0x40830000UL
#define C5_SDR_MAX_IQ_WORDS  16383U

typedef enum {
    C5_SDR_RX_RATE_80MSPS = 0,
    C5_SDR_RX_RATE_40MSPS = 1,
    C5_SDR_RX_RATE_20MSPS = 2,
    C5_SDR_RX_RATE_10MSPS = 3,
    C5_SDR_RX_RATE_8MSPS  = 4,
    C5_SDR_RX_RATE_4MSPS  = 5,
} c5_sdr_rx_rate_e;

typedef struct {
    bool     initialized;
    bool     tx_chain_on;
    uint32_t current_lo_mhz;
    int32_t  current_fofs_khz;
    uint8_t  tx_power_step;
    uint8_t  dac_scale;
} c5_sdr_state_t;

/* Initialize Wi-Fi/PHY subsystem and bring radio to clean idle RX state. */
int c5_sdr_init(void);

/* Direct pointer to the 16,383-word SRAM Block 1 I/Q buffer (0x40830000).
 * Only access when neither TX replay nor RX capture is active! */
uint32_t *c5_sdr_iq_buffer(void);

/* Turn TX analog chain ON at given LO (2400..2483 MHz) and power step (capped at ELRS_TX_POWER_MAX). */
int c5_sdr_tx_chain_on(uint32_t lo_mhz, int32_t offset_khz, uint8_t power_step);

/* Fast PLL retune while TX chain remains ON (no full channel teardown). */
int c5_sdr_tx_retune_fast(uint32_t lo_mhz, int32_t offset_khz);

/* Turn TX analog chain OFF and return to RX mode. */
void c5_sdr_tx_chain_off(void);

/* One-shot 40 MS/s DAC replay of `count` words (<= 16383) from c5_sdr_iq_buffer().
 * Blocks until hardware DONE flag rises or timeout. Outputs elapsed us if non-NULL. */
int c5_sdr_tx_replay_40msps(size_t count, uint8_t dac_scale, uint32_t *elapsed_us_out);

/* Non-blocking 40 MS/s DAC replay: starts hardware engine and returns immediately so the CPU
 * can prepare the next F1000 packet in parallel during the 408 us burst!
 * Must be paired with c5_sdr_tx_replay_wait(). Do NOT touch c5_sdr_iq_buffer() until wait returns. */
int c5_sdr_tx_replay_start_40msps(size_t count, uint8_t dac_scale);
int c5_sdr_tx_replay_wait(uint32_t *elapsed_us_out);

/* Tune RX LO to lo_mhz + offset_khz (2400..2483 MHz) and enter RX mode. */
int c5_sdr_rx_tune(uint32_t lo_mhz, int32_t offset_khz);

/* Fast TX -> RX half-duplex switch via PBUS + fast PLL offset (skips full chan teardown). */
int c5_sdr_tx_to_rx_fast(uint32_t lo_mhz, int32_t offset_khz);

/* Fast RX -> TX half-duplex switch (skips PLL retune when LO matches current RX LO!). */
int c5_sdr_rx_to_tx_fast(uint32_t lo_mhz, int32_t offset_khz, uint8_t power_step);

/* Capture `count` raw I/Q words into c5_sdr_iq_buffer() at specified rate (e.g., 4 MS/s). */
int c5_sdr_rx_capture(c5_sdr_rx_rate_e rate, size_t count, uint32_t *elapsed_us_out);

/* Inspect current HAL state */
const c5_sdr_state_t *c5_sdr_get_state(void);

/* Read diagnostic PHY/frontend registers (for bench verification of XTAL/IQ-swap/DAC scale) */
typedef struct {
    uint32_t phy_xtal_param;
    uint32_t txdc_reg;
    uint32_t dac_scale_reg;
    uint32_t dac_trig_reg;
} c5_sdr_diag_regs_t;

void c5_sdr_read_diag_regs(c5_sdr_diag_regs_t *out);

#ifdef __cplusplus
}
#endif
