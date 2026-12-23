#include "elrs4_ota.h"
#include "flrc_codec.h"

#include <stdio.h>
#include <string.h>

/* ---------------- Minimal self-contained MD5 for ELRS Binding Phrase ---------------- */

typedef struct {
    uint32_t state[4];
    uint32_t count[2];
    uint8_t  buffer[64];
} md5_ctx_t;

static inline uint32_t rotl32(uint32_t x, uint32_t n)
{
    return (x << n) | (x >> (32U - n));
}

static void md5_transform(uint32_t state[4], const uint8_t block[64])
{
    static const uint32_t k[64] = {
        0xd76aa478U, 0xe8c7b756U, 0x242070dbU, 0xc1bdceeeU,
        0xf57c0fafU, 0x4787c62aU, 0xa8304613U, 0xfd469501U,
        0x698098d8U, 0x8b44f7afU, 0xffff5bb1U, 0x895cd7beU,
        0x6b901122U, 0xfd987193U, 0xa679438eU, 0x49b40821U,
        0xf61e2562U, 0xc040b340U, 0x265e5a51U, 0xe9b6c7aaU,
        0xd62f105dU, 0x02441453U, 0xd8a1e681U, 0xe7d3fbc8U,
        0x21e1cde6U, 0xc33707d6U, 0xf4d50d87U, 0x455a14edU,
        0xa9e3e905U, 0xfcefa3f8U, 0x676f02d9U, 0x8d2a4c8aU,
        0xfffa3942U, 0x8771f681U, 0x6d9d6122U, 0xfde5380cU,
        0xa4beea44U, 0x4bdecfa9U, 0xf6bb4b60U, 0xbebfbc70U,
        0x289b7ec6U, 0xeaa127faU, 0xd4ef3085U, 0x04881d05U,
        0xd9d4d039U, 0xe6db99e5U, 0x1fa27cf8U, 0xc4ac5665U,
        0xf4292244U, 0x432aff97U, 0xab9423a7U, 0xfc93a039U,
        0x655b59c3U, 0x8f0ccc92U, 0xffeff47dU, 0x85845dd1U,
        0x6fa87e4fU, 0xfe2ce6e0U, 0xa3014314U, 0x4e0811a1U,
        0xf7537e82U, 0xbd3af235U, 0x2ad7d2bbU, 0xeb86d391U,
    };
    static const uint8_t s[64] = {
        7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22,
        5,  9, 14, 20, 5,  9, 14, 20, 5,  9, 14, 20, 5,  9, 14, 20,
        4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23,
        6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21,
    };

    uint32_t m[16];
    for (int i = 0; i < 16; ++i) {
        m[i] = ((uint32_t)block[4 * i]) |
               ((uint32_t)block[4 * i + 1] << 8) |
               ((uint32_t)block[4 * i + 2] << 16) |
               ((uint32_t)block[4 * i + 3] << 24);
    }

    uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
    for (int i = 0; i < 64; ++i) {
        uint32_t f, g;
        if (i < 16) {
            f = (b & c) | ((~b) & d);
            g = (uint32_t)i;
        } else if (i < 32) {
            f = (d & b) | ((~d) & c);
            g = (uint32_t)((5 * i + 1) & 15);
        } else if (i < 48) {
            f = b ^ c ^ d;
            g = (uint32_t)((3 * i + 5) & 15);
        } else {
            f = c ^ (b | (~d));
            g = (uint32_t)((7 * i) & 15);
        }
        uint32_t tmp = d;
        d = c;
        c = b;
        b = b + rotl32(a + f + k[i] + m[g], s[i]);
        a = tmp;
    }
    state[0] += a;
    state[1] += b;
    state[2] += c;
    state[3] += d;
}

static void md5_compute(const uint8_t *data, size_t len, uint8_t digest[16])
{
    md5_ctx_t ctx;
    ctx.state[0] = 0x67452301U;
    ctx.state[1] = 0xefcdab89U;
    ctx.state[2] = 0x98badcfeU;
    ctx.state[3] = 0x10325476U;

    size_t i = 0;
    while (i + 64U <= len) {
        md5_transform(ctx.state, &data[i]);
        i += 64U;
    }

    uint8_t pad[128];
    memset(pad, 0, sizeof(pad));
    size_t rem = len - i;
    if (rem > 0) {
        memcpy(pad, &data[i], rem);
    }
    pad[rem] = 0x80U;
    size_t total_pad = (rem < 56U) ? 64U : 128U;
    uint64_t bit_len = (uint64_t)len * 8ULL;
    for (int b = 0; b < 8; ++b) {
        pad[total_pad - 8U + (size_t)b] = (uint8_t)(bit_len >> (8 * b));
    }
    md5_transform(ctx.state, pad);
    if (total_pad == 128U) {
        md5_transform(ctx.state, &pad[64]);
    }

    for (int j = 0; j < 4; ++j) {
        digest[4 * j]     = (uint8_t)(ctx.state[j]);
        digest[4 * j + 1] = (uint8_t)(ctx.state[j] >> 8);
        digest[4 * j + 2] = (uint8_t)(ctx.state[j] >> 16);
        digest[4 * j + 3] = (uint8_t)(ctx.state[j] >> 24);
    }
}

void elrs4_uid_from_phrase(const char *phrase, uint8_t out_uid[ELRS4_UID_LEN])
{
    char buf[160];
    int n = snprintf(buf, sizeof(buf), "-DMY_BINDING_PHRASE=\"%s\"", phrase ? phrase : "");
    if (n < 0) n = 0;
    if ((size_t)n >= sizeof(buf)) n = (int)(sizeof(buf) - 1U);

    uint8_t digest[16];
    md5_compute((const uint8_t *)buf, (size_t)n, digest);
    memcpy(out_uid, digest, ELRS4_UID_LEN);
}

/* ---------------- ExpressLRS 4.x PRNG & FHSS Sequence ---------------- */

static uint32_t s_rng_seed = 0;

static void elrs_rng_seed(uint32_t new_seed)
{
    s_rng_seed = new_seed;
}

static uint16_t elrs_rng(void)
{
    const uint32_t m = 2147483648UL;
    const uint32_t a = 214013UL;
    const uint32_t c = 2531011UL;
    s_rng_seed = (a * s_rng_seed + c) % m;
    return (uint16_t)(s_rng_seed >> 16);
}

static uint8_t elrs_rng_n(uint8_t max)
{
    return (uint8_t)(elrs_rng() % max);
}

static void build_fhss_ism2g4(uint32_t seed, uint8_t seq[ELRS4_FHSS_SEQ_LEN])
{
    elrs_rng_seed(seed);
    const uint8_t usable = ELRS4_ISM2G4_FREQ_COUNT; /* 80 */
    const uint8_t sync_ch = ELRS4_ISM2G4_SYNC_CH;   /* 40 */

    for (uint16_t i = 0; i < ELRS4_FHSS_SEQ_LEN; ++i) {
        uint8_t index = (uint8_t)(i % usable);
        if (index == 0U) {
            seq[i] = sync_ch;
        } else if (index == sync_ch) {
            seq[i] = 0U;
        } else {
            seq[i] = index;
        }
    }

    for (uint16_t i = 0; i < ELRS4_FHSS_SEQ_LEN; ++i) {
        if ((i % usable) != 0U) {
            uint16_t offset = (uint16_t)((i / usable) * usable);
            uint8_t rnd = (uint8_t)(elrs_rng_n((uint8_t)(usable - 1U)) + 1U);
            uint8_t tmp = seq[i];
            seq[i] = seq[offset + rnd];
            seq[offset + rnd] = tmp;
        }
    }
}

/* ---------------- OTA4 CRC-14 ---------------- */

static uint16_t s_crc14_tab[256];
static bool s_crc14_ready = false;

static void ensure_crc14_table(void)
{
    if (s_crc14_ready) return;
    const uint16_t highbit = 1U << 13;
    for (uint16_t i = 0; i < 256U; ++i) {
        uint16_t crc = (uint16_t)(i << 6);
        for (int j = 0; j < 8; ++j) {
            crc = (uint16_t)((crc << 1) ^ ((crc & highbit) ? ELRS4_CRC14_POLY : 0U));
        }
        s_crc14_tab[i] = crc;
    }
    s_crc14_ready = true;
}

uint16_t elrs4_ota4_crc14(const uint8_t data[7], uint16_t init)
{
    ensure_crc14_table();
    uint16_t crc = init;
    for (int i = 0; i < 7; ++i) {
        crc = (uint16_t)((crc << 8) ^ s_crc14_tab[((crc >> 6) ^ (uint16_t)data[i]) & 0xFFU]);
    }
    return crc & 0x3FFFU;
}

uint8_t elrs4_crsf_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0xD5U) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* ---------------- TX State & Packet Builders ---------------- */

static uint8_t tlm_ratio_to_denom(elrs4_tlm_ratio_e ratio)
{
    switch (ratio) {
    case ELRS4_TLM_1_128: return 128U;
    case ELRS4_TLM_1_64:  return 64U;
    case ELRS4_TLM_1_32:  return 32U;
    case ELRS4_TLM_1_16:  return 16U;
    case ELRS4_TLM_1_8:   return 8U;
    case ELRS4_TLM_1_4:   return 4U;
    case ELRS4_TLM_1_2:   return 2U;
    case ELRS4_TLM_STD:   return 128U; /* F1000 default TLM_RATIO_1_128 */
    case ELRS4_TLM_OFF:
    default:              return 1U;
    }
}

void elrs4_tx_set_tlm_ratio(elrs4_tx_state_t *st, elrs4_tlm_ratio_e tlm_ratio)
{
    st->tlm_ratio = tlm_ratio;
    st->tlm_denom = tlm_ratio_to_denom(tlm_ratio);
}

void elrs4_tx_init(elrs4_tx_state_t *st, const uint8_t uid[ELRS4_UID_LEN],
                   elrs4_tlm_ratio_e tlm_ratio)
{
    ensure_crc14_table();
    memset(st, 0, sizeof(*st));
    memcpy(st->uid, uid, ELRS4_UID_LEN);

    /* ExpressLRS 4.x OTA_VERSION_ID = 4 */
    st->crc_init = (uint16_t)(((uint16_t)uid[4] << 8) | uid[5]);
    st->crc_init ^= (uint16_t)(ELRS4_OTA_VERSION_ID << 8);

    st->uid_seed = ((uint32_t)uid[2] << 24) |
                   ((uint32_t)uid[3] << 16) |
                   ((uint32_t)uid[4] << 8)  |
                   (uint32_t)(uid[5] ^ ELRS4_OTA_VERSION_ID);

    st->flrc_sync_word = flrc_apply_syncword_errata(st->uid_seed);
    build_fhss_ism2g4(st->uid_seed, st->fhss_seq);

    st->fhss_ptr = 0;
    st->ota_nonce = 0;
    st->switch_enc_mode = 0; /* smWideOr8ch (HybridWide) */
    elrs4_tx_set_tlm_ratio(st, tlm_ratio);

    st->dl_rx.current_package = 1;
    st->dl_rx.current_offset = 0;
    st->dl_rx.telemetry_confirm = false;
    st->dl_rx.finished = false;
}

uint32_t elrs4_tx_curr_freq_khz(const elrs4_tx_state_t *st)
{
    uint8_t ch = st->fhss_seq[st->fhss_ptr];
    /* 2400.4 MHz + ch * 1.0 MHz */
    return ELRS4_ISM2G4_START_KHZ + (uint32_t)ch * 1000U;
}

bool elrs4_tx_on_sync_channel(const elrs4_tx_state_t *st)
{
    return st->fhss_seq[st->fhss_ptr] == ELRS4_ISM2G4_SYNC_CH;
}

bool elrs4_tx_is_tlm_slot(const elrs4_tx_state_t *st)
{
    if (st->tlm_denom <= 1U) {
        return false;
    }
    return ((st->ota_nonce % st->tlm_denom) == 0U);
}

void elrs4_tx_advance_slot(elrs4_tx_state_t *st)
{
    st->ota_nonce = (uint8_t)(st->ota_nonce + 1U);
    /* Matches ExpressLRS TXdoneISR: hop happens after sending odd nonce (1, 3, 5, ...),
     * i.e. when the new nonce entering the slot is even (2, 4, 6, ...). */
    if ((st->ota_nonce % ELRS4_FHSS_HOP_INTERVAL) == 0U) {
        st->fhss_ptr = (uint8_t)((st->fhss_ptr + 1U) % ELRS4_FHSS_SEQ_LEN);
    }
}

void elrs4_build_sync_packet(const elrs4_tx_state_t *st, uint8_t out_pkt[ELRS4_OTA4_PACKET_SIZE])
{
    memset(out_pkt, 0, ELRS4_OTA4_PACKET_SIZE);
    out_pkt[0] = ELRS4_PKT_SYNC; /* crcHigh = 0 before CRC calc */
    out_pkt[1] = st->fhss_ptr;
    out_pkt[2] = st->ota_nonce;
    out_pkt[3] = ELRS4_RATE_FLRC_2G4_1000HZ;

    uint8_t tlm_field = (st->tlm_ratio >= ELRS4_TLM_OFF)
                        ? (uint8_t)(st->tlm_ratio - ELRS4_TLM_OFF)
                        : 0U;
    /* byte 4 bitfield (little-endian LSB first):
     * bit 0: switchEncMode & 1
     * bits 3:1: newTlmRatio (3 bits)
     * bit 4: geminiMode (0)
     * bits 6:5: otaProtocol (0 = normal)
     * bit 7: switchEncMode >> 1 */
    out_pkt[4] = (uint8_t)((st->switch_enc_mode & 1U) |
                           ((tlm_field & 0x07U) << 1) |
                           (((st->switch_enc_mode >> 1) & 1U) << 7));
    out_pkt[5] = st->uid[4];
    out_pkt[6] = st->uid[5];

    /* SYNC packet uses nonceValidator = 0 */
    uint16_t crc = elrs4_ota4_crc14(out_pkt, st->crc_init);
    out_pkt[0] |= (uint8_t)((crc >> 8) << 2);
    out_pkt[7] = (uint8_t)(crc & 0xFFU);
}

static uint16_t crsf_to_uint10(uint16_t ch)
{
    /* CRSF_CHANNEL_VALUE_STD_MIN = 172, STD_MAX = 1811 -> 0..1023 */
    if (ch < 172U) ch = 172U;
    if (ch > 1811U) ch = 1811U;
    return (uint16_t)(((uint32_t)(ch - 172U) * 1023U + 819U) / 1639U);
}

static uint8_t crsf_to_6bit(uint16_t ch)
{
    if (ch < 172U) ch = 172U;
    if (ch > 1811U) ch = 1811U;
    return (uint8_t)(((uint32_t)(ch - 172U) * 63U + 819U) / 1639U);
}

static inline uint8_t hybrid_wide_switch_idx(uint8_t nonce)
{
    return (uint8_t)(((nonce & 0x07U) + ((nonce >> 3) & 0x01U)) % 8U);
}

void elrs4_build_rc_packet(const elrs4_tx_state_t *st, const uint16_t ch_crsf[12],
                           bool is_armed, uint8_t out_pkt[ELRS4_OTA4_PACKET_SIZE])
{
    memset(out_pkt, 0, ELRS4_OTA4_PACKET_SIZE);
    out_pkt[0] = ELRS4_PKT_RCDATA;

    /* Pack 4x 10-bit channels into bytes 1..5 (little-endian bit-packed) */
    uint8_t *dest = &out_pkt[1];
    unsigned dest_shift = 0;
    *dest = 0;
    for (unsigned ch = 0; ch < 4U; ++ch) {
        uint16_t v = crsf_to_uint10(ch_crsf[ch]);
        *dest++ |= (uint8_t)(v << dest_shift);
        unsigned src_bits_left = 10U - 8U + dest_shift;
        *dest = (uint8_t)(v >> (10U - src_bits_left));
        dest_shift = src_bits_left;
    }

    /* Byte 6: bit 0 = isArmed? Wait: C bitfield in OTA_Packet4_s:
     * uint8_t switches:7, isArmed:1; (GCC little-endian: bits 0..6 = switches, bit 7 = isArmed!) */
    uint8_t sw_idx = hybrid_wide_switch_idx(st->ota_nonce);
    uint8_t sw_val = 0;
    if (sw_idx < 7U) {
        /* AUX2..AUX8 = ch[5..11] */
        sw_val = crsf_to_6bit(ch_crsf[5U + sw_idx]);
    } else {
        /* Index 7 carries TX telemetry power index (0 = lowest) */
        sw_val = 0;
    }
    uint8_t ack = st->dl_rx.telemetry_confirm ? 1U : 0U;
    uint8_t switches7 = (uint8_t)((ack << 6) | (sw_val & 0x3FU));
    out_pkt[6] = (uint8_t)((switches7 & 0x7FU) | (is_armed ? 0x80U : 0x00U));

    uint16_t crc = elrs4_ota4_crc14(out_pkt, (uint16_t)(st->crc_init ^ st->ota_nonce));
    out_pkt[0] |= (uint8_t)((crc >> 8) << 2);
    out_pkt[7] = (uint8_t)(crc & 0xFFU);
}

/* ---------------- Downlink Telemetry & StubbornReceiver ---------------- */

static void stubborn_rx_feed(elrs4_stubborn_rx_t *rx, uint8_t pkg_idx,
                             const uint8_t *data, uint8_t data_len)
{
    if (pkg_idx == ELRS4_DATA_DL_MAX_PACKAGES) {
        rx->telemetry_confirm = !rx->telemetry_confirm;
        rx->current_package = 1;
        rx->current_offset = 0;
        rx->finished = false;
        return;
    }
    if (rx->finished) {
        return;
    }

    bool accept = false;
    if (pkg_idx == 0U && rx->current_package > 1U) {
        accept = true;
        rx->finished = true;
    } else if (pkg_idx == rx->current_package) {
        accept = true;
    } else if (pkg_idx == 1U && rx->current_package > 1U) {
        rx->current_package = 1;
        rx->current_offset = 0;
        accept = true;
    }

    if (accept) {
        uint8_t avail = (uint8_t)(ELRS4_CRSF_MAX_FRAME - rx->current_offset);
        uint8_t copy_n = (data_len < avail) ? data_len : avail;
        if (copy_n > 0U) {
            memcpy(&rx->buf[rx->current_offset], data, copy_n);
            rx->current_offset = (uint8_t)(rx->current_offset + copy_n);
        }
        rx->current_package++;
        rx->telemetry_confirm = !rx->telemetry_confirm;
        if (rx->finished) {
            rx->finished_len = rx->current_offset;
        }
    }
}

bool elrs4_process_dl_packet_nonce(elrs4_tx_state_t *st,
                                   const uint8_t pkt[ELRS4_OTA4_PACKET_SIZE],
                                   uint8_t rx_nonce,
                                   uint8_t out_crsf[ELRS4_CRSF_MAX_FRAME],
                                   uint8_t *out_crsf_len)
{
    if (out_crsf_len != NULL) {
        *out_crsf_len = 0;
    }

    uint8_t tmp[ELRS4_OTA4_PACKET_SIZE];
    memcpy(tmp, pkt, ELRS4_OTA4_PACKET_SIZE);

    uint8_t pkt_type = (uint8_t)(tmp[0] & 0x03U);
    uint16_t rx_crc = (uint16_t)((((uint16_t)(tmp[0] >> 2)) << 8) | tmp[7]);
    tmp[0] = pkt_type;

    uint16_t calc_crc = elrs4_ota4_crc14(tmp, (uint16_t)(st->crc_init ^ rx_nonce));
    if (rx_crc != calc_crc) {
        st->rx_crc_errors++;
        return false;
    }

    st->rx_tlm_packets++;
    uint8_t pkg_idx = (uint8_t)(tmp[1] & 0x7FU);

    if (pkt_type == ELRS4_PKT_LINKSTATS) {
        /* OTA_LinkStats_s sits at tmp[2..5], plus 1 trailing telemetry byte at tmp[6] */
        st->link_stats.uplink_rssi_1  = (uint8_t)(tmp[2] & 0x7FU);
        st->link_stats.active_antenna = (uint8_t)((tmp[2] >> 7) & 1U);
        st->link_stats.uplink_rssi_2  = (uint8_t)(tmp[3] & 0x7FU);
        st->link_stats.model_match    = ((tmp[3] >> 7) & 1U) != 0U;
        st->link_stats.uplink_lq      = (uint8_t)(tmp[4] & 0x7FU);
        st->link_stats.true_diversity = ((tmp[4] >> 7) & 1U) != 0U;
        st->link_stats.uplink_snr     = (int8_t)tmp[5];
        st->link_stats.valid          = true;

        /* Remaining 1 byte (ELRS4_DATA_DL_BYTES_PER_CALL - sizeof(OTA_LinkStats_s)) */
        stubborn_rx_feed(&st->dl_rx, pkg_idx, &tmp[6], 1U);
    } else if (pkt_type == ELRS4_PKT_DATA) {
        stubborn_rx_feed(&st->dl_rx, pkg_idx, &tmp[2], ELRS4_DATA_DL_BYTES_PER_CALL);
    } else {
        return true;
    }

    if (st->dl_rx.finished) {
        uint8_t flen = st->dl_rx.finished_len;
        /* Extract valid CRSF frame length from CRSF byte[1] if present */
        if (flen >= 4U) {
            uint8_t crsf_total = (uint8_t)(st->dl_rx.buf[1] + 2U);
            if (crsf_total >= 4U && crsf_total <= flen && crsf_total <= ELRS4_CRSF_MAX_FRAME) {
                uint8_t crc = elrs4_crsf_crc8(&st->dl_rx.buf[2], (size_t)(crsf_total - 3U));
                if (crc == st->dl_rx.buf[crsf_total - 1U]) {
                    if (out_crsf != NULL && out_crsf_len != NULL) {
                        memcpy(out_crsf, st->dl_rx.buf, crsf_total);
                        *out_crsf_len = crsf_total;
                    }
                    st->rx_crsf_frames++;
                }
            }
        }
        /* Unlock for next CRSF frame */
        st->dl_rx.current_package = 1;
        st->dl_rx.current_offset = 0;
        st->dl_rx.finished = false;
    }

    return true;
}

bool elrs4_process_dl_packet(elrs4_tx_state_t *st,
                             const uint8_t pkt[ELRS4_OTA4_PACKET_SIZE],
                             uint8_t out_crsf[ELRS4_CRSF_MAX_FRAME],
                             uint8_t *out_crsf_len)
{
    return elrs4_process_dl_packet_nonce(st, pkt, st->ota_nonce, out_crsf, out_crsf_len);
}
