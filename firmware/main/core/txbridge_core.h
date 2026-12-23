#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* fpvbot-txbridge compatible FX binary protocol constants */
#define TXB_PC_LEN          20U
#define TXB_MCU_LEN         40U
#define TXB_MAGIC_0         'F'
#define TXB_MAGIC_1         'X'
#define TXB_PROTO_VER       1U

#define TXB_T_CONTROL       0x01U
#define TXB_T_COMMAND       0x02U
#define TXB_T_STATUS        0x81U
#define TXB_T_INFO          0x82U
#define TXB_T_HELLO_ACK     0x83U
#define TXB_T_CRSF_TLM      0x85U /* Extended: CRSF telemetry + timestamps in 40B FX frame */

#define TXB_CMD_HELLO           1U
#define TXB_CMD_START_REQUEST   2U
#define TXB_CMD_STOP            4U
#define TXB_CMD_INFO            5U
#define TXB_CMD_ARM             16U /* Extended: arg=1 arm, arg=0 disarm (guarded) */

#define TXB_UNIT_MAX        512
#define TXB_T1_MS           100U
#define TXB_FRESH_MS        50U
#define TXB_STATUS_PERIOD_MS 10U

#define TXB_OUTPUT_KIND_ELRS_SDR 3U
#define TXB_DEVICE_ID_ESP32C5    4U

/* CRSF telemetry types (fpvbotDigital link.md section 6 & 7) */
#define CRSF_TYPE_BATTERY       0x08U
#define CRSF_TYPE_IMU_PACKED    0x13U
#define CRSF_TYPE_LINK_STATS    0x14U
#define CRSF_TYPE_FLIGHT_MODE   0x21U
#define CRSF_TYPE_IMU_TIME      0x77U
#define CRSF_IMU_FRAME_LEN      15U
#define CRSF_IMU_TIME_FRAME_LEN 14U

typedef enum {
    TXB_STATE_IDLE = 0,
    TXB_STATE_WAIT = 1,
    TXB_STATE_ACTIVE = 3,
    TXB_STATE_SAFE = 4,
} txb_state_e;

typedef enum {
    TXB_REASON_NONE = 0,
    TXB_REASON_T1_LOST = 1,
    TXB_REASON_STOP_CMD = 2,
    TXB_REASON_BUTTON = 3,
    TXB_REASON_RX_ERROR = 5,
    TXB_REASON_USB_LOST = 7,
    TXB_REASON_START_TIMEOUT = 8,
} txb_reason_e;

typedef struct {
    uint8_t sequence;
    int16_t gyro_raw[3];    /* signed 14-bit (-8191..+8191) */
    int16_t accel_raw[3];   /* signed 12-bit (-2047..+2047) */
    bool    valid;
} crsf_imu_packed_t;

typedef struct {
    txb_state_e  state;
    txb_reason_e reason;
    uint16_t     session;
    uint16_t     beat;
    uint16_t     last_ctrl_seq;
    uint16_t     frame_seq;
    uint32_t     last_ctrl_us;
    uint32_t     last_status_us;
    uint32_t     boot_id;
    uint32_t     build_id;
    uint32_t     rng_state;

    int16_t      axes[4];       /* roll, pitch, yaw, throttle in -512..+512 */
    bool         arm_requested;
    bool         need_disarm_first;
    bool         have_control;

    uint16_t     accepted;
    uint16_t     dropped;
    uint32_t     drop_times_us[12];
    uint8_t      drop_count;

    uint8_t      rx_buf[64];
    size_t       rx_len;
} txb_core_t;

/* CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) */
uint16_t txb_crc16(const uint8_t *data, size_t len);

/* Initialize txbridge safety core */
void txb_core_init(txb_core_t *c, uint32_t boot_id, uint32_t build_id);

/* Feed incoming bytes from USB PC side. Emits 40-byte MCU frames via callback. */
typedef void (*txb_emit_fn)(const uint8_t frame[TXB_MCU_LEN], void *user);

void txb_core_feed_bytes(txb_core_t *c, const uint8_t *data, size_t len,
                         uint32_t now_us, txb_emit_fn emit, void *user);

/* Periodic tick (call at >= 100 Hz; enforces T1=100ms timeout and emits 100 Hz STATUS). */
void txb_core_tick(txb_core_t *c, uint32_t now_us, bool usb_connected,
                   txb_emit_fn emit, void *user);

/* Convert current safe/active 4-axis values (-512..+512) and ARM into CRSF 11-bit channels. */
void txb_core_get_crsf_channels(const txb_core_t *c, uint16_t out_ch[12], bool *out_armed);

/* Build 40-byte FX T_CRSF_TLM (0x85) frame carrying CRSF telemetry + radio/USB timestamps. */
void txb_build_crsf_tlm_frame(const uint8_t *crsf_frame, uint8_t crsf_len,
                              uint32_t radio_rx_us, uint32_t usb_tx_us,
                              uint8_t out_fx[TXB_MCU_LEN]);

/* Build SuperG-compatible 14-byte CRSF IMU timestamp frame (0xC8 0x0C 0x77 ...). */
void txb_build_superg_imu_time_frame(uint8_t imu_seq, uint8_t imu_crc8,
                                     uint32_t radio_rx_us, uint32_t usb_tx_us,
                                     uint8_t out_frame[CRSF_IMU_TIME_FRAME_LEN]);

/* Parse/encode 15-byte CRSF Type 0x13 Packed IMU frame. */
bool txb_parse_crsf_imu_0x13(const uint8_t *frame, size_t len, crsf_imu_packed_t *out);
void txb_encode_crsf_imu_0x13(const crsf_imu_packed_t *in, uint8_t out_frame[CRSF_IMU_FRAME_LEN]);

#ifdef __cplusplus
}
#endif
