#include "flrc_codec.h"

#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define CODEC_IRAM IRAM_ATTR
#else
#define CODEC_IRAM
#endif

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

/* Precomputed CRC-24, 64-state Viterbi, and 128-state Joint MSK+Viterbi MLSD tables */
static uint32_t s_crc24_tab[256];
static uint8_t  s_vit_out0[32];
static uint8_t  s_mlsd_pconv[128];
static uint8_t  s_mlsd_c0[128]; /* 2-bit expected (f0, f1) for prev_d=0, alt=0 */
static bool     s_codec_tables_ready = false;

static void ensure_codec_tables(void)
{
    if (s_codec_tables_ready) {
        return;
    }
    for (uint32_t i = 0; i < 256U; ++i) {
        uint32_t reg = i << 16;
        for (int b = 0; b < 8; ++b) {
            if (reg & 0x800000UL) {
                reg = ((reg << 1) ^ FLRC_CRC24_POLY) & 0xFFFFFFUL;
            } else {
                reg = (reg << 1) & 0xFFFFFFUL;
            }
        }
        s_crc24_tab[i] = reg;
    }
    for (int ns = 0; ns < 32; ++ns) {
        uint8_t w0 = (uint8_t)((ns << 1) & 0x3E); /* u = 0, p0 = (ns << 1) & 0x3E */
        s_vit_out0[ns] = (uint8_t)((parity7(w0 & CONV_G1) << 1) | parity7(w0 & CONV_G2));
    }
    for (int ns = 0; ns < 64; ++ns) {
        uint8_t u = (uint8_t)((ns >> 5) & 1U);
        int p0 = (ns << 1) & 0x3E;
        int p1 = p0 | 1;
        uint8_t w0 = (uint8_t)((u << 6) | p0);
        uint8_t d0_0 = parity7(w0 & CONV_G1);
        uint8_t d1_0 = parity7(w0 & CONV_G2);
        /* Because CONV_G2 bit 0 == 1, p1 produces (d0_0^1, d1_0^1); thus pconv is unique for each nd! */
        int p_for_nd[2];
        uint8_t d0_for_nd[2];
        p_for_nd[d1_0]       = p0; d0_for_nd[d1_0]       = d0_0;
        p_for_nd[d1_0 ^ 1U]  = p1; d0_for_nd[d1_0 ^ 1U]  = (uint8_t)(d0_0 ^ 1U);
        for (int nd = 0; nd < 2; ++nd) {
            int nS = (ns << 1) | nd;
            uint8_t d0 = d0_for_nd[nd];
            uint8_t f0 = d0;                          /* prev_d=0, alt=0 */
            uint8_t f1 = (uint8_t)(nd ^ d0 ^ 1U);     /* odd idx, alt=0 */
            s_mlsd_pconv[nS] = (uint8_t)p_for_nd[nd];
            s_mlsd_c0[nS]    = (uint8_t)((f0 << 1) | f1);
        }
    }
    s_codec_tables_ready = true;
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

CODEC_IRAM static inline uint32_t crc24_feed_bytes(uint32_t reg, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        uint8_t idx = (uint8_t)(((reg >> 16) ^ data[i]) & 0xFFU);
        reg = ((reg << 8) ^ s_crc24_tab[idx]) & 0xFFFFFFUL;
    }
    return reg;
}

CODEC_IRAM uint32_t flrc_crc24(const uint8_t sync_bytes[4], const uint8_t *payload, size_t payload_len,
                               uint16_t crc_seed16)
{
    if (!s_codec_tables_ready) {
        ensure_codec_tables();
    }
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

CODEC_IRAM size_t flrc_conv_encode_1_2(const uint8_t *info_bits, size_t info_len, uint8_t *out_bits)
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

CODEC_IRAM uint32_t flrc_viterbi_decode_1_2(const int8_t *soft_bits, size_t n_coded_bits,
                                            uint8_t *out_info_bits, size_t n_info_bits)
{
    /* Fast IRAM 32-butterfly Viterbi decoder:
     * - uint16_t path metrics (max path <= 94 * 508 = 47,752 < 65,535)
     * - pointer swap between cur/nxt (zero memcpy)
     * - split uint32_t surv_lo/surv_hi (native 32-bit RV32 shifts)
     * - precomputed 32-entry butterfly output table using CONV_G1/G2 bit0 & bit6 symmetry */
    enum { NUM_STATES = 64, MAX_STEPS = 128 };
    if (n_info_bits == 0 || n_info_bits > MAX_STEPS || n_coded_bits < n_info_bits * 2U) {
        return UINT32_MAX;
    }
    if (!s_codec_tables_ready) {
        ensure_codec_tables();
    }

    uint16_t pm_buf0[NUM_STATES];
    uint16_t pm_buf1[NUM_STATES];
    uint32_t surv_lo[MAX_STEPS];
    uint32_t surv_hi[MAX_STEPS];

    const uint16_t INF = 0x7FFFU;
    pm_buf0[0] = 0U;
    for (int s = 1; s < NUM_STATES; ++s) {
        pm_buf0[s] = INF;
    }

    uint16_t *pm_cur = pm_buf0;
    uint16_t *pm_nxt = pm_buf1;
    const uint8_t *vit_out0 = s_vit_out0;

    for (size_t t = 0; t < n_info_bits; ++t) {
        int s0 = (int)soft_bits[2U * t];     /* positive => bit 1 */
        int s1 = (int)soft_bits[2U * t + 1U];

        uint16_t cost_pair[4];
        cost_pair[0] = (uint16_t)(254 + s0 + s1); /* expect (0,0) */
        cost_pair[1] = (uint16_t)(254 + s0 - s1); /* expect (0,1) */
        cost_pair[2] = (uint16_t)(254 - s0 + s1); /* expect (1,0) */
        cost_pair[3] = (uint16_t)(254 - s0 - s1); /* expect (1,1) */

        uint32_t slo = 0U;
        uint32_t shi = 0U;

        for (int ns = 0; ns < 32; ++ns) {
            int p0 = ns << 1;
            uint16_t mp0 = pm_cur[p0];
            uint16_t mp1 = pm_cur[p0 + 1];
            uint8_t o = vit_out0[ns];
            uint16_t c_eq  = cost_pair[o];
            uint16_t c_inv = cost_pair[o ^ 3U];

            /* Upper half: state ns (u = 0) */
            uint16_t m0 = (uint16_t)(mp0 + c_eq);
            uint16_t m1 = (uint16_t)(mp1 + c_inv);
            if (m1 < m0) {
                pm_nxt[ns] = m1;
                slo |= (1UL << ns);
            } else {
                pm_nxt[ns] = m0;
            }

            /* Lower half: state ns + 32 (u = 1) */
            uint16_t m2 = (uint16_t)(mp0 + c_inv);
            uint16_t m3 = (uint16_t)(mp1 + c_eq);
            if (m3 < m2) {
                pm_nxt[ns + 32] = m3;
                shi |= (1UL << ns);
            } else {
                pm_nxt[ns + 32] = m2;
            }
        }
        surv_lo[t] = slo;
        surv_hi[t] = shi;

        uint16_t *tmp = pm_cur;
        pm_cur = pm_nxt;
        pm_nxt = tmp;
    }

    /* Terminated trellis with 6 zero tail bits ends at state 0 */
    int state = 0;
    uint32_t best_metric = (uint32_t)pm_cur[0];

    for (size_t t = n_info_bits; t > 0; --t) {
        size_t idx = t - 1U;
        out_info_bits[idx] = (uint8_t)((state >> 5) & 1);
        int lsb;
        if (state < 32) {
            lsb = (int)((surv_lo[idx] >> state) & 1UL);
        } else {
            lsb = (int)((surv_hi[idx] >> (state - 32)) & 1UL);
        }
        state = ((state << 1) & 0x3E) | lsb;
    }

    return best_metric;
}

CODEC_IRAM void flrc_msk_precode(const uint8_t *data_bits, size_t n, uint8_t *freq_bits, uint8_t alt)
{
    uint8_t prev = 0;
    for (size_t k = 0; k < n; ++k) {
        uint8_t d = (uint8_t)(data_bits[k] & 1U);
        freq_bits[k] = (uint8_t)(d ^ prev ^ (uint8_t)((k + alt) & 1U));
        prev = d;
    }
}

CODEC_IRAM void flrc_msk_decode(const uint8_t *freq_bits, size_t n, uint8_t *data_bits,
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

CODEC_IRAM size_t flrc_build_f1000_air_bits(uint32_t sync_word_on_air, uint16_t crc_seed16,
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

CODEC_IRAM bool flrc_decode_f1000_body(uint32_t sync_word_on_air, uint16_t crc_seed16,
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

CODEC_IRAM bool flrc_decode_f1000_msk_soft(uint32_t sync_word_on_air, uint16_t crc_seed16,
                                           uint8_t alt,
                                           const int8_t freq_soft_bits[FLRC_CODED_BITS],
                                           uint8_t out_payload[FLRC_PAYLOAD_BYTES],
                                           uint32_t *out_metric)
{
    if (!s_codec_tables_ready) {
        ensure_codec_tables();
    }

    uint16_t pm_buf0[128];
    uint16_t pm_buf1[128];
    uint32_t surv[FLRC_INFO_BITS][4];

    const uint16_t INF = 0x7FFFU;
    for (int i = 0; i < 128; ++i) {
        pm_buf0[i] = INF;
    }
    pm_buf0[sync_word_on_air & 1UL] = 0U; /* conv_state = 0, prev_d = LSB of SyncWord */

    uint16_t *cur = pm_buf0;
    uint16_t *nxt = pm_buf1;
    const uint8_t *pconv_tab = s_mlsd_pconv;
    const uint8_t *c0_tab    = s_mlsd_c0;
    const bool flip_alt = (alt & 1U) != 0U;

    for (size_t t = 0; t < FLRC_INFO_BITS; ++t) {
        int f0s = (int)freq_soft_bits[2U * t];
        int f1s = (int)freq_soft_bits[2U * t + 1U];
        if (flip_alt) {
            f0s = -f0s;
            f1s = -f1s;
        }
        uint16_t cost[4];
        cost[0] = (uint16_t)(254 + f0s + f1s);
        cost[1] = (uint16_t)(254 + f0s - f1s);
        cost[2] = (uint16_t)(254 - f0s + f1s);
        cost[3] = (uint16_t)(254 - f0s - f1s);

        for (int grp = 0; grp < 4; ++grp) {
            uint32_t smask = 0U;
            int base = grp << 5;
            for (int bit = 0; bit < 32; ++bit) {
                int nS = base + bit;
                int pbase = (int)pconv_tab[nS] << 1;
                uint8_t c0 = c0_tab[nS];
                uint16_t m0 = (uint16_t)(cur[pbase]     + cost[c0]);
                uint16_t m1 = (uint16_t)(cur[pbase + 1] + cost[c0 ^ 2U]);
                if (m1 < m0) {
                    nxt[nS] = m1;
                    smask |= (1UL << bit);
                } else {
                    nxt[nS] = m0;
                }
            }
            surv[t][grp] = smask;
        }

        uint16_t *tmp = cur;
        cur = nxt;
        nxt = tmp;
    }

    /* Terminated trellis ends at conv_state = 0 (state 0 or 1 depending on last coded bit d1) */
    int S = (cur[1] < cur[0]) ? 1 : 0;
    if (out_metric != NULL) {
        *out_metric = (uint32_t)cur[S];
    }

    uint8_t info_bits[FLRC_INFO_BITS];
    for (size_t t = FLRC_INFO_BITS; t > 0; --t) {
        size_t idx = t - 1U;
        info_bits[idx] = (uint8_t)(((S >> 1) >> 5) & 1);
        int prev_d = (int)((surv[idx][S >> 5] >> (S & 31)) & 1UL);
        S = ((int)pconv_tab[S] << 1) | prev_d;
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
