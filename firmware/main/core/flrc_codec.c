#include "flrc_codec.h"

#include <string.h>

/* K=7 convolutional code polynomials:
 * state bits [5:0] hold previous 6 input bits: bit 5 = u[t-1], ..., bit 0 = u[t-6].
 * Combined 7-bit window w = (u[t] << 6) | state:
 *   g1 = 133 octal = 0b1011011 = 0x5B (MSB is newest input u[t])
 *   g2 = 171 octal = 0b1111001 = 0x79
 */
#define CONV_G1 0x5BU
#define CONV_G2 0x79U

static inline uint8_t parity7(uint8_t v)
{
    v ^= (uint8_t)(v >> 4);
    v ^= (uint8_t)(v >> 2);
    v ^= (uint8_t)(v >> 1);
    return (uint8_t)(v & 1U);
}

uint32_t flrc_apply_syncword_errata(uint32_t sync_word)
{
    uint8_t b0 = (uint8_t)(sync_word >> 24);
    uint8_t b1 = (uint8_t)(sync_word >> 16);
    uint8_t b2 = (uint8_t)(sync_word >> 8);
    uint8_t b3 = (uint8_t)(sync_word);

    /* DS_SX1280-1_V3.2.pdf section 16.4 (CR 1/2) */
    if ((b0 == 0x8CU && b1 == 0x38U) || (b0 == 0x63U && b1 == 0x0EU)) {
        uint8_t tmp = b0;
        b0 = b1;
        b1 = tmp;
    }
    return ((uint32_t)b0 << 24) | ((uint32_t)b1 << 16) | ((uint32_t)b2 << 8) | b3;
}

static uint32_t crc24_feed_bytes(uint32_t reg, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        uint8_t byte = data[i];
        for (int b = 7; b >= 0; --b) {
            uint32_t bit = (uint32_t)((byte >> b) & 1U);
            uint32_t top = (reg >> 23) & 1U;
            reg = (reg << 1) & 0xFFFFFFUL;
            if (top ^ bit) {
                reg ^= FLRC_CRC24_POLY;
            }
        }
    }
    return reg;
}

uint32_t flrc_crc24(const uint8_t sync_bytes[4], const uint8_t *payload, size_t payload_len,
                    uint16_t crc_seed16)
{
    /* SX1280 / LR2021 FLRC 24-bit CRC seed: top byte defaults to 0xFF, lower 16 bits from 0x09C8..0x09C9 */
    uint32_t reg = 0xFF0000UL | (uint32_t)crc_seed16;
    if (sync_bytes != NULL) {
        reg = crc24_feed_bytes(reg, sync_bytes, 4);
    }
    if (payload != NULL && payload_len > 0) {
        reg = crc24_feed_bytes(reg, payload, payload_len);
    }
    return reg & 0xFFFFFFUL;
}

size_t flrc_conv_encode_1_2(const uint8_t *info_bits, size_t info_len, uint8_t *out_bits)
{
    uint8_t state = 0;
    size_t out_n = 0;

    for (size_t i = 0; i < info_len; ++i) {
        uint8_t u = (uint8_t)(info_bits[i] & 1U);
        uint8_t w = (uint8_t)((u << 6) | state);
        out_bits[out_n++] = parity7(w & CONV_G1);
        out_bits[out_n++] = parity7(w & CONV_G2);
        state = (uint8_t)((w >> 1) & 0x3FU);
    }
    return out_n;
}

uint32_t flrc_viterbi_decode_1_2(const int8_t *soft_bits, size_t n_coded_bits,
                                 uint8_t *out_info_bits, size_t n_info_bits)
{
    /* Max steps: FLRC_INFO_BITS (94) -> 94 * 8 bytes = 752 bytes of traceback on stack */
    enum { NUM_STATES = 64, MAX_STEPS = 128 };
    if (n_info_bits == 0 || n_info_bits > MAX_STEPS || n_coded_bits < n_info_bits * 2U) {
        return UINT32_MAX;
    }

    uint32_t pm_cur[NUM_STATES];
    uint32_t pm_nxt[NUM_STATES];
    uint64_t survivors[MAX_STEPS];

    const uint32_t INF = 0x10000000UL;
    for (int s = 0; s < NUM_STATES; ++s) {
        pm_cur[s] = INF;
    }
    pm_cur[0] = 0;

    for (size_t t = 0; t < n_info_bits; ++t) {
        int s0 = (int)soft_bits[2U * t];     /* positive => bit 1 */
        int s1 = (int)soft_bits[2U * t + 1U];

        /* Branch cost for expected (e0, e1) in {0,1}:
         * cost = ((e0 ? -s0 : s0) + 127) + ((e1 ? -s1 : s1) + 127) >= 0 */
        uint32_t cost_pair[4];
        cost_pair[0] = (uint32_t)((127 + s0) + (127 + s1)); /* expect (0,0) */
        cost_pair[1] = (uint32_t)((127 + s0) + (127 - s1)); /* expect (0,1) */
        cost_pair[2] = (uint32_t)((127 - s0) + (127 + s1)); /* expect (1,0) */
        cost_pair[3] = (uint32_t)((127 - s0) + (127 - s1)); /* expect (1,1) */

        uint64_t surv_mask = 0;

        /* Next state ns = (u << 5) | (prev >> 1) =>
         * predecessors of ns are prev0 = (ns << 1) & 0x3F and prev1 = prev0 | 1,
         * and input bit u = (ns >> 5) & 1. */
        for (int ns = 0; ns < NUM_STATES; ++ns) {
            uint8_t u = (uint8_t)((ns >> 5) & 1);
            int p0 = (ns << 1) & 0x3E;
            int p1 = p0 | 1;

            uint8_t w0 = (uint8_t)((u << 6) | p0);
            uint8_t w1 = (uint8_t)((u << 6) | p1);

            uint8_t out0 = (uint8_t)((parity7(w0 & CONV_G1) << 1) | parity7(w0 & CONV_G2));
            uint8_t out1 = (uint8_t)((parity7(w1 & CONV_G1) << 1) | parity7(w1 & CONV_G2));

            uint32_t m0 = pm_cur[p0] + cost_pair[out0];
            uint32_t m1 = pm_cur[p1] + cost_pair[out1];

            if (m1 < m0) {
                pm_nxt[ns] = m1;
                surv_mask |= (1ULL << ns);
            } else {
                pm_nxt[ns] = m0;
            }
        }
        survivors[t] = surv_mask;
        memcpy(pm_cur, pm_nxt, sizeof(pm_cur));
    }

    /* Terminated trellis with 6 zero tail bits ends at state 0 */
    int state = 0;
    uint32_t best_metric = pm_cur[0];

    for (size_t t = n_info_bits; t > 0; --t) {
        size_t idx = t - 1U;
        out_info_bits[idx] = (uint8_t)((state >> 5) & 1);
        int lsb = (int)((survivors[idx] >> state) & 1ULL);
        state = ((state << 1) & 0x3E) | lsb;
    }

    return best_metric;
}

void flrc_msk_precode(const uint8_t *data_bits, size_t n, uint8_t *freq_bits, uint8_t alt)
{
    uint8_t prev = 0;
    for (size_t k = 0; k < n; ++k) {
        uint8_t d = (uint8_t)(data_bits[k] & 1U);
        freq_bits[k] = (uint8_t)(d ^ prev ^ (uint8_t)((k + alt) & 1U));
        prev = d;
    }
}

void flrc_msk_decode(const uint8_t *freq_bits, size_t n, uint8_t *data_bits,
                     uint8_t alt, uint8_t inv, uint8_t init_prev)
{
    uint8_t prev = (uint8_t)(init_prev & 1U);
    for (size_t k = 0; k < n; ++k) {
        uint8_t f = (uint8_t)((freq_bits[k] & 1U) ^ (inv & 1U));
        uint8_t d = (uint8_t)(prev ^ f ^ (uint8_t)((k + alt) & 1U));
        data_bits[k] = d;
        prev = d;
    }
}

size_t flrc_build_f1000_air_bits(uint32_t sync_word_on_air, uint16_t crc_seed16,
                                 const uint8_t payload[FLRC_PAYLOAD_BYTES],
                                 uint8_t agc_pre_bits, bool crc_first_bit_quirk,
                                 uint8_t out_freq_bits[FLRC_MAX_AIR_BITS])
{
    if (agc_pre_bits < 8U || agc_pre_bits > FLRC_MAX_AGC_PRE_BITS || (agc_pre_bits % 4U) != 0U) {
        return 0;
    }

    uint8_t sync_bytes[4] = {
        (uint8_t)(sync_word_on_air >> 24),
        (uint8_t)(sync_word_on_air >> 16),
        (uint8_t)(sync_word_on_air >> 8),
        (uint8_t)(sync_word_on_air),
    };

    uint32_t crc24 = flrc_crc24(sync_bytes, payload, FLRC_PAYLOAD_BYTES, crc_seed16);

    uint8_t data_bits[FLRC_MAX_AIR_BITS];
    size_t pos = 0;

    /* 1. AGC Preamble: 1, 0, 1, 0, ... */
    for (uint8_t i = 0; i < agc_pre_bits; ++i) {
        data_bits[pos++] = (uint8_t)((i & 1U) == 0U ? 1U : 0U);
    }

    /* 2. Fixed 21-bit FLRC Preamble (0x1E4D25, MSB first) */
    for (int b = (int)FLRC_PREAMBLE_21_BITS - 1; b >= 0; --b) {
        data_bits[pos++] = (uint8_t)((FLRC_PREAMBLE_21 >> b) & 1UL);
    }

    /* 3. 32-bit Sync Word (MSB first) */
    for (int b = 31; b >= 0; --b) {
        data_bits[pos++] = (uint8_t)((sync_word_on_air >> b) & 1UL);
    }

    /* 4. Uncoded info bits: Payload (64b) + CRC24 (24b) + Tail (6b = 0) */
    uint8_t info_bits[FLRC_INFO_BITS];
    size_t ipos = 0;
    for (size_t i = 0; i < FLRC_PAYLOAD_BYTES; ++i) {
        for (int b = 7; b >= 0; --b) {
            info_bits[ipos++] = (uint8_t)((payload[i] >> b) & 1U);
        }
    }
    size_t crc_bit_offset = ipos;
    for (int b = 23; b >= 0; --b) {
        info_bits[ipos++] = (uint8_t)((crc24 >> b) & 1UL);
    }
    for (size_t i = 0; i < FLRC_TAIL_BITS; ++i) {
        info_bits[ipos++] = 0U;
    }

    /* Convolutional encode CR 1/2 */
    size_t coded_n = flrc_conv_encode_1_2(info_bits, FLRC_INFO_BITS, &data_bits[pos]);
    if (crc_first_bit_quirk && info_bits[crc_bit_offset] != 0U) {
        /* Optional SX1280 quirk observed in zsdr for coded CRC MSB == 1 */
        data_bits[pos + 2U * crc_bit_offset] ^= 1U;
    }
    pos += coded_n;

    /* 5. MSK precoding across entire frame (alt=1 matches SX1280 hardware) */
    flrc_msk_precode(data_bits, pos, out_freq_bits, 1U);
    return pos;
}

bool flrc_decode_f1000_body(uint32_t sync_word_on_air, uint16_t crc_seed16,
                            const int8_t coded_soft_bits[FLRC_CODED_BITS],
                            uint8_t out_payload[FLRC_PAYLOAD_BYTES],
                            uint32_t *out_metric)
{
    uint8_t info_bits[FLRC_INFO_BITS];
    uint32_t metric = flrc_viterbi_decode_1_2(coded_soft_bits, FLRC_CODED_BITS,
                                              info_bits, FLRC_INFO_BITS);
    if (out_metric != NULL) {
        *out_metric = metric;
    }
    if (metric == UINT32_MAX) {
        return false;
    }

    uint8_t payload[FLRC_PAYLOAD_BYTES];
    size_t pos = 0;
    for (size_t i = 0; i < FLRC_PAYLOAD_BYTES; ++i) {
        uint8_t byte = 0;
        for (int b = 0; b < 8; ++b) {
            byte = (uint8_t)((byte << 1) | (info_bits[pos++] & 1U));
        }
        payload[i] = byte;
    }

    uint32_t rx_crc = 0;
    for (int b = 0; b < 24; ++b) {
        rx_crc = (rx_crc << 1) | (info_bits[pos++] & 1U);
    }

    uint8_t sync_bytes[4] = {
        (uint8_t)(sync_word_on_air >> 24),
        (uint8_t)(sync_word_on_air >> 16),
        (uint8_t)(sync_word_on_air >> 8),
        (uint8_t)(sync_word_on_air),
    };
    uint32_t calc_crc = flrc_crc24(sync_bytes, payload, FLRC_PAYLOAD_BYTES, crc_seed16);
    if (rx_crc != calc_crc) {
        return false;
    }
    memcpy(out_payload, payload, FLRC_PAYLOAD_BYTES);
    return true;
}
