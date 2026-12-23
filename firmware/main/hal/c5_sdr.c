#include "c5_sdr.h"

#include <errno.h>
#include <string.h>

#include "esp_cpu.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_phy_cert_test.h"
#include "soc/soc_memory_layout.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "soc/hp_system_reg.h"
#include "soc/soc.h"

/* Reserve entire SRAM Block 1 (128 KiB: 0x40820000..0x40840000) from heap allocator */
SOC_RESERVE_MEMORY_REGION(0x40820000, 0x40840000, c5_rf_dump);

/* Undocumented ESP32-C5 modem dump engine & DAC replay registers (verified via esp-sdr / zsdr) */
#define DUMP_CTRL_REG       0x600a9004UL
#define DUMP_CTRL_RUN       BIT(31)
#define DUMP_CTRL_TRIGGER   BIT(19)
#define DUMP_CTRL_DONE      BIT(18)
#define DUMP_CTRL_COUNT_M   0x1FFFFUL

#define DUMP_MODE_REG       0x600a9008UL
#define DUMP_MODE_SOURCE_S  17U
#define DUMP_MODE_SOURCE_M  (0xFUL << DUMP_MODE_SOURCE_S)
#define DUMP_MODE_RATE_S    21U
#define DUMP_MODE_RATE_M    (0x7UL << DUMP_MODE_RATE_S)
#define DUMP_SOURCE_IQ      15UL

#define DAC_TRIG_REG        0x600a900cUL
#define DAC_TRIG_RUN        BIT(31)
#define DAC_TRIG_LOOP       BIT(19)
#define DAC_TRIG_DONE       BIT(18)
#define DAC_TRIG_HALF       BIT(17) /* 40 MS/s */
#define DAC_TRIG_COUNT_M    0x3FFFUL

#define DUMP_CONFIG_REG     0x600a9018UL
#define DUMP_CONFIG_LANES_M 0x01FFFFFFUL
#define DUMP_CONFIG_IQ      (24UL | (25UL << 6) | (26UL << 12) | (27UL << 18) | BIT(24))

#define DUMP_CLK_FORCE_REG  0x600a9c04UL
#define DUMP_CLK_EN_REG     0x600a0800UL
#define DUMP_CLK_EN_BIT     BIT(2)

#define DAC_SCALE_REG       0x600a0c04UL
#define DAC_SCALE_M         0x00FFFF00UL
#define DAC_SCALE_DEFAULT   15U /* Verified on-air ELRS 4.1 F1000 lock against SX1280 */
#define TXDC_REG            0x600a0c08UL

/* SRAM Block 1 ownership value in HP_SYSTEM_SRAM_USAGE_CONF_REG */
#define C5_DUMP_USAGE_VAL   ((BIT(1) << HP_SYSTEM_SRAM_USAGE_S) | HP_SYSTEM_MAC_DUMP_ALLOC)
#define C5_DUMP_USAGE_MASK  (HP_SYSTEM_SRAM_USAGE_M | HP_SYSTEM_MAC_DUMP_ALLOC_M)

/* Vendor PHY entry points in libphy.a / librftest.a */
extern void phy_stop_tx_tone(unsigned int en);
extern void phy_set_chanfreq(unsigned int mhz, unsigned int mode);
extern void phy_set_rf_freq_offset(unsigned int xtal, unsigned int mhz, int khz);
extern void phy_pbus_workmode(void);
extern void phy_pbus_xpd_rx_on(unsigned int en);
extern void phy_pbus_xpd_rx_off(void);
extern void phy_pbus_xpd_tx_off(void);
extern void phy_set_rxclk_en(unsigned int en);
extern void phy_txcal_work_mode(void);
extern void phy_txcal_debuge_mode_new(void);
extern int  phy_set_chan_interp(const unsigned char *table, unsigned int chan_mhz);
extern void phy_start_tx_tone_step(unsigned int en, int freq, int att, int a3, int a4, int a5);
extern unsigned char phy_param[];
#define PHY_PARAM_XTAL_IDX  49U
#define PHY_PARAM_TXATT_OFF 0x100U

static bool s_tx_cal_done = false;

/* 2.4 GHz ISM band hard limits */
#define ISM_MIN_MHZ         2400U
#define ISM_MAX_MHZ         2483U
#define TX_POWER_STEPS      15U
#define TX_BACKOFF_STEP     4U /* quarter-dB step */

static c5_sdr_state_t s_state = {
    .initialized = false,
    .tx_chain_on = false,
    .current_lo_mhz = 2440U,
    .current_fofs_khz = 0,
    .tx_power_step = 0U,
    .dac_scale = DAC_SCALE_DEFAULT,
};

static inline uint32_t mmio_read(uint32_t addr)
{
    return *(volatile uint32_t *)addr;
}

static inline void mmio_write(uint32_t addr, uint32_t val)
{
    *(volatile uint32_t *)addr = val;
}

static bool lo_in_ism_band(uint32_t lo_mhz, int32_t offset_khz)
{
    int64_t f_khz = (int64_t)lo_mhz * 1000LL + (int64_t)offset_khz;
    /* Keep LO + IF strictly inside 2.4 GHz ISM band (2398..2484 MHz margin for LO below channel) */
    return (f_khz >= 2398000LL && f_khz <= 2483500LL);
}

static uint32_t dump_arm_bank1(void)
{
    uint32_t saved = mmio_read(HP_SYSTEM_SRAM_USAGE_CONF_REG);
    mmio_write(DUMP_CTRL_REG, 0);
    mmio_write(DUMP_CLK_FORCE_REG, UINT32_MAX);
    mmio_write(DUMP_CLK_EN_REG, mmio_read(DUMP_CLK_EN_REG) | DUMP_CLK_EN_BIT);
    mmio_write(DUMP_CONFIG_REG, (mmio_read(DUMP_CONFIG_REG) & ~DUMP_CONFIG_LANES_M) | DUMP_CONFIG_IQ);
    uint32_t mode = mmio_read(DUMP_MODE_REG);
    mode = (mode & ~DUMP_MODE_SOURCE_M) | (DUMP_SOURCE_IQ << DUMP_MODE_SOURCE_S);
    mmio_write(DUMP_MODE_REG, mode);
    mmio_write(HP_SYSTEM_SRAM_USAGE_CONF_REG, (saved & ~C5_DUMP_USAGE_MASK) | C5_DUMP_USAGE_VAL);
    __asm__ volatile("fence rw, rw" ::: "memory");
    (void)mmio_read(HP_SYSTEM_SRAM_USAGE_CONF_REG);
    return saved;
}

static void dump_disarm_bank1(uint32_t saved)
{
    mmio_write(DUMP_CTRL_REG, 0);
    mmio_write(HP_SYSTEM_SRAM_USAGE_CONF_REG, saved);
    __asm__ volatile("fence rw, rw" ::: "memory");
    (void)mmio_read(HP_SYSTEM_SRAM_USAGE_CONF_REG);
}

uint32_t *c5_sdr_iq_buffer(void)
{
    return (uint32_t *)C5_SDR_IQ_BUF_ADDR;
}

const c5_sdr_state_t *c5_sdr_get_state(void)
{
    return &s_state;
}

void c5_sdr_read_diag_regs(c5_sdr_diag_regs_t *out)
{
    if (out == NULL) {
        return;
    }
    out->phy_xtal_param = (uint32_t)phy_param[PHY_PARAM_XTAL_IDX];
    out->txdc_reg       = mmio_read(TXDC_REG);
    out->dac_scale_reg  = mmio_read(DAC_SCALE_REG);
    out->dac_trig_reg   = mmio_read(DAC_TRIG_REG);
}

int c5_sdr_init(void)
{
    if (s_state.initialized) {
        return 0;
    }

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return -EIO;
    }

    (void)esp_netif_init();
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return -EIO;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    cfg.nvs_enable = 0;
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        return -EIO;
    }
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    err = esp_wifi_start();
    if (err != ESP_OK) {
        return -EIO;
    }
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    /* Wake Wi-Fi RF baseband & RX clock (matches zsdr radio_up + rx_front_end) */
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));

    /* Ensure RF dump engine is disarmed and RX front-end is active at 2440 MHz */
    mmio_write(DAC_TRIG_REG, 0);
    mmio_write(DUMP_CTRL_REG, 0);
    phy_set_chanfreq(2440U, 0U);
    phy_stop_tx_tone(1U);
    phy_pbus_workmode();
    phy_pbus_xpd_tx_off();
    phy_pbus_xpd_rx_on(1U);
    phy_set_rxclk_en(1U);

    s_state.initialized = true;
    s_state.tx_chain_on = false;
    s_state.current_lo_mhz = 2440U;
    s_state.current_fofs_khz = 0;
    s_state.tx_power_step = 0U;
    s_state.dac_scale = DAC_SCALE_DEFAULT;
    return 0;
}

int c5_sdr_tx_chain_on(uint32_t lo_mhz, int32_t offset_khz, uint8_t power_step)
{
    if (!s_state.initialized) {
        return -ENODEV;
    }
    if (power_step > ELRS_TX_POWER_MAX) {
        return -EPERM;
    }
    if (!lo_in_ism_band(lo_mhz, offset_khz)) {
        return -ERANGE;
    }

    uint32_t chan_mhz = (lo_mhz < ISM_MIN_MHZ) ? ISM_MIN_MHZ : lo_mhz;
    int backoff = (int)((TX_POWER_STEPS - power_step) * TX_BACKOFF_STEP);

    esp_phy_wifi_tx_tone(1, (int)chan_mhz, backoff);
    phy_stop_tx_tone(1U);

    if (offset_khz != 0 || lo_mhz < ISM_MIN_MHZ) {
        phy_set_rf_freq_offset(phy_param[PHY_PARAM_XTAL_IDX], lo_mhz, offset_khz);
    }

    s_state.tx_chain_on = true;
    s_state.current_lo_mhz = lo_mhz;
    s_state.current_fofs_khz = offset_khz;
    s_state.tx_power_step = power_step;
    s_tx_cal_done = true;
    return 0;
}

int c5_sdr_rx_to_tx_fast(uint32_t lo_mhz, int32_t offset_khz, uint8_t power_step)
{
    if (!s_state.initialized) {
        return -ENODEV;
    }
    if (power_step > ELRS_TX_POWER_MAX) {
        return -EPERM;
    }
    if (!lo_in_ism_band(lo_mhz, offset_khz)) {
        return -ERANGE;
    }
    if (!s_tx_cal_done) {
        return c5_sdr_tx_chain_on(lo_mhz, offset_khz, power_step);
    }

    uint32_t chan_mhz = (lo_mhz < ISM_MIN_MHZ) ? ISM_MIN_MHZ : lo_mhz;
    int backoff = (int)((TX_POWER_STEPS - power_step) * TX_BACKOFF_STEP);

    if (lo_mhz != s_state.current_lo_mhz || offset_khz != s_state.current_fofs_khz) {
        phy_set_rf_freq_offset(phy_param[PHY_PARAM_XTAL_IDX], lo_mhz, offset_khz);
        s_state.current_lo_mhz = lo_mhz;
        s_state.current_fofs_khz = offset_khz;
    }

    /* Fast half-duplex RX -> TX return: release RX front-end first so T/R switch flips to TX! */
    phy_pbus_xpd_rx_off();
    phy_set_rxclk_en(0U);
    phy_txcal_debuge_mode_new();
    int8_t att_s = (int8_t)(phy_set_chan_interp(&phy_param[PHY_PARAM_TXATT_OFF], chan_mhz) + backoff + 32);
    int att = (att_s < 0) ? 0 : (int)(uint8_t)att_s;
    phy_start_tx_tone_step(1U, 0, att, 0, 0, 0);
    phy_stop_tx_tone(1U);

    s_state.tx_chain_on = true;
    s_state.tx_power_step = power_step;
    return 0;
}

int c5_sdr_tx_retune_fast(uint32_t lo_mhz, int32_t offset_khz)
{
    if (!s_state.initialized || !s_state.tx_chain_on) {
        return -ENODEV;
    }
    if (!lo_in_ism_band(lo_mhz, offset_khz)) {
        return -ERANGE;
    }
    if (lo_mhz == s_state.current_lo_mhz && offset_khz == s_state.current_fofs_khz) {
        return 0;
    }
    phy_set_rf_freq_offset(phy_param[PHY_PARAM_XTAL_IDX], lo_mhz, offset_khz);
    s_state.current_lo_mhz = lo_mhz;
    s_state.current_fofs_khz = offset_khz;
    return 0;
}

void c5_sdr_tx_chain_off(void)
{
    if (!s_state.initialized || !s_state.tx_chain_on) {
        return;
    }
    int backoff = (int)((TX_POWER_STEPS - s_state.tx_power_step) * TX_BACKOFF_STEP);
    uint32_t chan_mhz = (s_state.current_lo_mhz < ISM_MIN_MHZ) ? ISM_MIN_MHZ : s_state.current_lo_mhz;
    esp_phy_wifi_tx_tone(0, (int)chan_mhz, backoff);
    phy_pbus_xpd_tx_off();
    phy_pbus_workmode();
    phy_pbus_xpd_rx_on(1U);
    phy_set_rxclk_en(1U);
    s_state.tx_chain_on = false;
}

static struct {
    bool     active;
    uint32_t ctrl;
    uint32_t saved_scale;
    uint32_t saved_usage;
    int64_t  t0_us;
} s_replay;

int c5_sdr_tx_replay_start_40msps(size_t count, uint8_t dac_scale)
{
    if (!s_state.initialized || !s_state.tx_chain_on) {
        return -ENODEV;
    }
    if (s_replay.active) {
        return -EBUSY;
    }
    if (count == 0U || count > C5_SDR_MAX_IQ_WORDS) {
        return -EINVAL;
    }

    uint32_t scale = (dac_scale != 0U) ? (uint32_t)dac_scale : DAC_SCALE_DEFAULT;
    s_replay.saved_scale = mmio_read(DAC_SCALE_REG);
    mmio_write(DAC_SCALE_REG, (s_replay.saved_scale & ~DAC_SCALE_M) | (scale << 16) | (scale << 8));
    s_replay.ctrl = DAC_TRIG_RUN | DAC_TRIG_HALF | ((uint32_t)count & DAC_TRIG_COUNT_M);

    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&mux);
    s_replay.saved_usage = dump_arm_bank1();
    mmio_write(DAC_TRIG_REG, 0);
    s_replay.t0_us = esp_timer_get_time();
    mmio_write(DAC_TRIG_REG, s_replay.ctrl);
    portEXIT_CRITICAL(&mux);

    s_replay.active = true;
    return 0;
}

int c5_sdr_tx_replay_wait(uint32_t *elapsed_us_out)
{
    if (!s_replay.active) {
        return -EINVAL;
    }

    bool done = false;
    int64_t elapsed = 0;
    const int64_t timeout_us = 2000;
    do {
        done = (mmio_read(DAC_TRIG_REG) & DAC_TRIG_DONE) != 0U;
        elapsed = esp_timer_get_time() - s_replay.t0_us;
    } while (!done && elapsed < timeout_us);

    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&mux);
    mmio_write(DAC_TRIG_REG, s_replay.ctrl & ~DAC_TRIG_RUN);
    mmio_write(DAC_TRIG_REG, 0);
    dump_disarm_bank1(s_replay.saved_usage);
    portEXIT_CRITICAL(&mux);

    mmio_write(DAC_SCALE_REG, s_replay.saved_scale);
    s_replay.active = false;

    if (elapsed_us_out != NULL) {
        *elapsed_us_out = (uint32_t)elapsed;
    }
    return done ? 0 : -ETIMEDOUT;
}

int c5_sdr_tx_replay_40msps(size_t count, uint8_t dac_scale, uint32_t *elapsed_us_out)
{
    int rc = c5_sdr_tx_replay_start_40msps(count, dac_scale);
    if (rc != 0) {
        return rc;
    }
    return c5_sdr_tx_replay_wait(elapsed_us_out);
}

int c5_sdr_rx_tune(uint32_t lo_mhz, int32_t offset_khz)
{
    if (!s_state.initialized) {
        return -ENODEV;
    }
    if (!lo_in_ism_band(lo_mhz, offset_khz)) {
        return -ERANGE;
    }
    if (s_state.tx_chain_on) {
        c5_sdr_tx_chain_off();
    }
    uint32_t chan_mhz = (lo_mhz < ISM_MIN_MHZ) ? ISM_MIN_MHZ : lo_mhz;
    phy_set_chanfreq(chan_mhz, 0U);
    if (offset_khz != 0 || lo_mhz < ISM_MIN_MHZ) {
        phy_set_rf_freq_offset(phy_param[PHY_PARAM_XTAL_IDX], lo_mhz, offset_khz);
    }
    phy_stop_tx_tone(1U);
    phy_pbus_workmode();
    phy_pbus_xpd_tx_off();
    phy_pbus_xpd_rx_on(1U);
    phy_set_rxclk_en(1U);
    s_state.current_lo_mhz = lo_mhz;
    s_state.current_fofs_khz = offset_khz;
    return 0;
}

int c5_sdr_tx_to_rx_fast(uint32_t lo_mhz, int32_t offset_khz)
{
    if (!s_state.initialized) {
        return -ENODEV;
    }
    if (!lo_in_ism_band(lo_mhz, offset_khz)) {
        return -ERANGE;
    }
    /* Fast half-duplex TX -> RX switch (~430 us total vs ~930 us for full rx_tune):
     * exits TX calibration debug mode so ADC wakes immediately, then tunes via fast PLL offset. */
    phy_start_tx_tone_step(0, 0, 0, 0, 0, 0);
    phy_txcal_work_mode();
    phy_pbus_xpd_tx_off();
    phy_pbus_workmode();
    phy_pbus_xpd_rx_on(1U);
    phy_set_rxclk_en(1U);
    s_state.tx_chain_on = false;

    if (lo_mhz != s_state.current_lo_mhz || offset_khz != s_state.current_fofs_khz) {
        phy_set_rf_freq_offset(phy_param[PHY_PARAM_XTAL_IDX], lo_mhz, offset_khz);
        s_state.current_lo_mhz = lo_mhz;
        s_state.current_fofs_khz = offset_khz;
    }
    return 0;
}

int c5_sdr_rx_capture(c5_sdr_rx_rate_e rate, size_t count, uint32_t *elapsed_us_out)
{
    if (!s_state.initialized || s_state.tx_chain_on) {
        return -EBUSY;
    }
    if (count < 256U || count > C5_SDR_MAX_IQ_WORDS) {
        return -EINVAL;
    }

    volatile uint32_t *buf = (volatile uint32_t *)C5_SDR_IQ_BUF_ADDR;
    const uint32_t sentinel = 0xDEAD5A5AUL;
    buf[0] = sentinel;
    buf[count - 1U] = sentinel;

    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&mux);
    uint32_t saved_usage = dump_arm_bank1();

    uint32_t mode = mmio_read(DUMP_MODE_REG);
    mode = (mode & ~DUMP_MODE_RATE_M) | (((uint32_t)rate << DUMP_MODE_RATE_S) & DUMP_MODE_RATE_M);
    mmio_write(DUMP_MODE_REG, mode);

    uint32_t cnt_field = (uint32_t)count & DUMP_CTRL_COUNT_M;
    /* Clear stale DONE flag, then trigger capture */
    mmio_write(DUMP_CTRL_REG, cnt_field | DUMP_CTRL_DONE);
    uint32_t ctrl = DUMP_CTRL_RUN | cnt_field;
    int64_t t0 = esp_timer_get_time();
    mmio_write(DUMP_CTRL_REG, ctrl);
    mmio_write(DUMP_CTRL_REG, ctrl | DUMP_CTRL_TRIGGER);
    mmio_write(DUMP_CTRL_REG, ctrl);
    portEXIT_CRITICAL(&mux);

    /* Bank 1 is statically reserved via sram_guard.ld, so IRQs (USB SOF/tick) stay enabled during capture! */
    bool done = false;
    int64_t elapsed = 0;
    const int64_t timeout_us = 20000;
    do {
        done = (mmio_read(DUMP_CTRL_REG) & DUMP_CTRL_DONE) != 0U;
        elapsed = esp_timer_get_time() - t0;
    } while (!done && elapsed < timeout_us);

    portENTER_CRITICAL(&mux);
    dump_disarm_bank1(saved_usage);
    portEXIT_CRITICAL(&mux);

    if (elapsed_us_out != NULL) {
        *elapsed_us_out = (uint32_t)elapsed;
    }
    if (!done || buf[0] == sentinel || buf[count - 1U] == sentinel) {
        return -ETIMEDOUT;
    }
    return 0;
}
