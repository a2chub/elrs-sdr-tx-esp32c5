#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ExpressLRS 4.x F1000 FLRC constants */
#define FLRC_PREAMBLE_21        0x1E4D25UL
#define FLRC_PREAMBLE_21_BITS   21U
#define FLRC_SYNC_BYTES         4U
#define FLRC_SYNC_BITS          32U
#define FLRC_PAYLOAD_BYTES      8U
#define FLRC_CRC24_BYTES        3U
#define FLRC_CRC24_BITS         24U
#define FLRC_CRC24_POLY         0x5D6DCBUL
#define FLRC_TAIL_BITS          6U

/* 64 (payload) + 24 (CRC24) + 6 (tail) = 94 info bits -> 188 coded bits at CR 1/2 */
#define FLRC_INFO_BITS          ((FLRC_PAYLOAD_BYTES + FLRC_CRC24_BYTES) * 8U + FLRC_TAIL_BITS)
#define FLRC_CODED_BITS         (FLRC_INFO_BITS * 2U)
#define FLRC_MAX_AGC_PRE_BITS   32U
#define FLRC_MAX_AIR_BITS       (FLRC_MAX_AGC_PRE_BITS + FLRC_PREAMBLE_21_BITS + FLRC_SYNC_BITS + FLRC_CODED_BITS)

/* SX1280 Errata 16.4 sync-word byte swap for CR 1/2 */
uint32_t flrc_apply_syncword_errata(uint32_t sync_word);

/* SX1280 FLRC 24-bit CRC (poly 0x5D6DCB, init = 0xFF0000 | crc_seed16, MSB first)
 * Covers sync_word (4 bytes, big-endian, after errata) + payload (payload_len bytes). */
uint32_t flrc_crc24(const uint8_t sync_bytes[4], const uint8_t *payload, size_t payload_len,
                    uint16_t crc_seed16);

/* K=7 convolutional encoder, g1=133o (0x5B), g2=171o (0x79), CR 1/2.
 * Writes 2 * info_len bits to out_bits. */
size_t flrc_conv_encode_1_2(const uint8_t *info_bits, size_t info_len, uint8_t *out_bits);

/* 64-state Viterbi decoder for CR 1/2 (K=7, g1=133o, g2=171o).
 * soft_bits[i] in [-127..+127]: positive => bit 1, negative => bit 0.
 * Decodes n_info_bits (including 6 zero tail bits). Returns best path metric. */
uint32_t flrc_viterbi_decode_1_2(const int8_t *soft_bits, size_t n_coded_bits,
                                 uint8_t *out_info_bits, size_t n_info_bits);

/* MSK precoding: f(k) = d(k) ^ d(k-1) ^ ((k + alt) & 1), with d(-1) = 0. */
void flrc_msk_precode(const uint8_t *data_bits, size_t n, uint8_t *freq_bits, uint8_t alt);

/* Inverse MSK decoding from frequency bits f(k) back to data bits d(k). */
void flrc_msk_decode(const uint8_t *freq_bits, size_t n, uint8_t *data_bits,
                     uint8_t alt, uint8_t inv, uint8_t init_prev);

/* Build complete MSK-precoded FLRC F1000 air bit stream (frequency sign bits: 0=-df, 1=+df).
 * agc_pre_bits: 16, 20, 24, or 32 (default 24 to fit ESP32-C5 16383-word 40 MS/s bank).
 * crc_first_bit_quirk: optional SX1280 coded-CRC-MSB inversion quirk (false by default).
 * Returns total air bit count, or 0 on error. */
size_t flrc_build_f1000_air_bits(uint32_t sync_word_on_air, uint16_t crc_seed16,
                                 const uint8_t payload[FLRC_PAYLOAD_BYTES],
                                 uint8_t agc_pre_bits, bool crc_first_bit_quirk,
                                 uint8_t out_freq_bits[FLRC_MAX_AIR_BITS]);

/* Decode a received coded-body soft-bit sequence (188 soft bits after sync word),
 * run Viterbi CR 1/2, verify FLRC 24-bit CRC, and output 8-byte payload.
 * Returns true if CRC24 matches. */
bool flrc_decode_f1000_body(uint32_t sync_word_on_air, uint16_t crc_seed16,
                            const int8_t coded_soft_bits[FLRC_CODED_BITS],
                            uint8_t out_payload[FLRC_PAYLOAD_BYTES],
                            uint32_t *out_metric);

/* 128-state Joint MSK + K=7 CR 1/2 Viterbi MLSD directly on raw FM discriminator soft symbols
 * (eliminates differential MSK error propagation for +6..10 dB sensitivity gain on air!). */
bool flrc_decode_f1000_msk_soft(uint32_t sync_word_on_air, uint16_t crc_seed16,
                                uint8_t alt,
                                const int8_t freq_soft_bits[FLRC_CODED_BITS],
                                uint8_t out_payload[FLRC_PAYLOAD_BYTES],
                                uint32_t *out_metric);

#ifdef __cplusplus
}
#endif
