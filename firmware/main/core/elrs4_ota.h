#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ELRS4_OTA_VERSION_ID        4U
#define ELRS4_UID_LEN               6U
#define ELRS4_OTA4_PACKET_SIZE      8U
#define ELRS4_CRC14_POLY            0x2E57U

/* ExpressLRS 4.x RF rate enum for 2.4 GHz FLRC 1000 Hz (F1000) */
#define ELRS4_RATE_FLRC_2G4_1000HZ  33U
#define ELRS4_FHSS_HOP_INTERVAL     2U
#define ELRS4_INTERVAL_US           1000U

/* ISM 2.4 GHz FHSS domain */
#define ELRS4_ISM2G4_START_KHZ      2400400U
#define ELRS4_ISM2G4_STOP_KHZ       2479400U
#define ELRS4_ISM2G4_FREQ_COUNT     80U
#define ELRS4_ISM2G4_SYNC_CH        40U
#define ELRS4_FHSS_SEQ_LEN          240U /* (256 / 80) * 80 */

/* OTA4 Packet types (low 2 bits of byte 0) */
#define ELRS4_PKT_RCDATA            0x00U
#define ELRS4_PKT_LINKSTATS         0x00U
#define ELRS4_PKT_DATA              0x01U
#define ELRS4_PKT_SYNC              0x02U

/* Telemetry ratio enum (matches ExpressLRS expresslrs_tlm_ratio_e) */
typedef enum {
    ELRS4_TLM_STD    = 0,
    ELRS4_TLM_OFF    = 1,
    ELRS4_TLM_1_128  = 2,
    ELRS4_TLM_1_64   = 3,
    ELRS4_TLM_1_32   = 4,
    ELRS4_TLM_1_16   = 5,
    ELRS4_TLM_1_8    = 6,
    ELRS4_TLM_1_4    = 7,
    ELRS4_TLM_1_2    = 8,
} elrs4_tlm_ratio_e;

#define ELRS4_DATA_DL_BYTES_PER_CALL 5U
#define ELRS4_DATA_DL_MAX_PACKAGES   127U /* 255 >> 1 */
#define ELRS4_CRSF_MAX_FRAME         64U

typedef struct {
    uint8_t uplink_rssi_1;
    uint8_t uplink_rssi_2;
    uint8_t uplink_lq;
    int8_t  uplink_snr;
    uint8_t active_antenna;
    bool    model_match;
    bool    true_diversity;
    bool    valid;
} elrs4_link_stats_t;

typedef struct {
    uint8_t  buf[ELRS4_CRSF_MAX_FRAME];
    uint8_t  current_package;
    uint8_t  current_offset;
    bool     telemetry_confirm;
    bool     finished;
    uint8_t  finished_len;
} elrs4_stubborn_rx_t;

typedef struct {
    uint8_t  uid[ELRS4_UID_LEN];
    uint16_t crc_init;
    uint32_t uid_seed;          /* Raw OtaGetUidSeed() for FHSS RNG */
    uint32_t flrc_sync_word;    /* After SX1280 Errata 16.4 */

    uint8_t  fhss_seq[ELRS4_FHSS_SEQ_LEN];
    uint8_t  fhss_ptr;
    uint8_t  ota_nonce;
    uint8_t  sync_slot;

    elrs4_tlm_ratio_e tlm_ratio;
    uint8_t  tlm_denom;         /* 1 = OFF, 2, 4, 8, 16, 32, 64, 128 */
    uint8_t  switch_enc_mode;   /* 0 = HybridWide (smWideOr8ch) */

    elrs4_stubborn_rx_t dl_rx;
    elrs4_link_stats_t  link_stats;

    /* Counters */
    uint32_t tx_rc_packets;
    uint32_t tx_sync_packets;
    uint32_t rx_tlm_packets;
    uint32_t rx_crc_errors;
    uint32_t rx_crsf_frames;
} elrs4_tx_state_t;

/* Compute 6-byte ELRS UID from binding phrase string via MD5("-DMY_BINDING_PHRASE=\"...\"") */
void elrs4_uid_from_phrase(const char *phrase, uint8_t out_uid[ELRS4_UID_LEN]);

/* Initialize ELRS 4.x TX protocol state for given 6-byte UID and telemetry ratio. */
void elrs4_tx_init(elrs4_tx_state_t *st, const uint8_t uid[ELRS4_UID_LEN],
                   elrs4_tlm_ratio_e tlm_ratio);

/* Update telemetry ratio */
void elrs4_tx_set_tlm_ratio(elrs4_tx_state_t *st, elrs4_tlm_ratio_e tlm_ratio);

/* Current FHSS channel frequency in kHz (2400400 .. 2479400 kHz) */
uint32_t elrs4_tx_curr_freq_khz(const elrs4_tx_state_t *st);

/* True if current FHSS channel is the sync channel (40 = 2440.4 MHz) */
bool elrs4_tx_on_sync_channel(const elrs4_tx_state_t *st);

/* True if the CURRENT slot (after elrs4_tx_advance_slot) should be a telemetry RX slot */
bool elrs4_tx_is_tlm_slot(const elrs4_tx_state_t *st);

/* Advance 1 ms slot: increments OtaNonce and advances FHSSptr every 2 packets. */
void elrs4_tx_advance_slot(elrs4_tx_state_t *st);

/* OTA4 14-bit CRC (poly 0x2E57) */
uint16_t elrs4_ota4_crc14(const uint8_t data[7], uint16_t init);

/* Build 8-byte OTA4 SYNC packet */
void elrs4_build_sync_packet(const elrs4_tx_state_t *st, uint8_t out_pkt[ELRS4_OTA4_PACKET_SIZE]);

/* Build 8-byte OTA4 HybridWide RC data packet.
 * ch_crsf[0..11]: CRSF 11-bit channel values (172..1811; ch[0..3]=AETR/RPTY, ch[4]=ARM). */
void elrs4_build_rc_packet(const elrs4_tx_state_t *st, const uint16_t ch_crsf[12],
                           bool is_armed, uint8_t out_pkt[ELRS4_OTA4_PACKET_SIZE]);

/* Validate and process a received 8-byte OTA4 downlink telemetry packet.
 * If a complete CRSF frame (such as 0x13 IMU) is reassembled, copies it to out_crsf
 * and sets *out_crsf_len > 0. Returns true if the OTA4 packet CRC14 was valid. */
bool elrs4_process_dl_packet_nonce(elrs4_tx_state_t *st,
                                   const uint8_t pkt[ELRS4_OTA4_PACKET_SIZE],
                                   uint8_t rx_nonce,
                                   uint8_t out_crsf[ELRS4_CRSF_MAX_FRAME],
                                   uint8_t *out_crsf_len);

bool elrs4_process_dl_packet(elrs4_tx_state_t *st,
                             const uint8_t pkt[ELRS4_OTA4_PACKET_SIZE],
                             uint8_t out_crsf[ELRS4_CRSF_MAX_FRAME],
                             uint8_t *out_crsf_len);

/* CRSF CRC-8 (DVB-S2, poly 0xD5) */
uint8_t elrs4_crsf_crc8(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif
