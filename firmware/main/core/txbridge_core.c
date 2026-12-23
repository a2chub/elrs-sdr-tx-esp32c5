#include "txbridge_core.h"
#include "elrs4_ota.h"

#include <string.h>

static inline uint16_t rd_u16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline int16_t rd_i16_le(const uint8_t *p)
{
    return (int16_t)rd_u16_le(p);
}

static inline uint32_t rd_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void wr_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

static inline void wr_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

uint16_t txb_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void finish_mcu_frame(uint8_t frame[TXB_MCU_LEN], uint8_t ftype)
{
    frame[0] = TXB_MAGIC_0;
    frame[1] = TXB_MAGIC_1;
    frame[2] = TXB_PROTO_VER;
    frame[3] = ftype;
    uint16_t crc = txb_crc16(&frame[2], 36U);
    wr_u16_le(&frame[38], crc);
}

static uint16_t next_session(txb_core_t *c)
{
    for (;;) {
        if (c->rng_state == 0U) c->rng_state = 1U;
        c->rng_state ^= c->rng_state << 13;
        c->rng_state ^= c->rng_state >> 17;
        c->rng_state ^= c->rng_state << 5;
        uint16_t s = (uint16_t)(c->rng_state & 0xFFFFU);
        if (s != 0U && s != c->session) {
            return s;
        }
    }
}

static void set_safe_axes(txb_core_t *c)
{
    c->axes[0] = 0;
    c->axes[1] = 0;
    c->axes[2] = 0;
    c->axes[3] = -TXB_UNIT_MAX;
    c->arm_requested = false;
}

static void to_safe(txb_core_t *c, txb_reason_e reason)
{
    c->state = TXB_STATE_SAFE;
    c->reason = reason;
    set_safe_axes(c);
}

static void record_drop(txb_core_t *c, uint32_t now_us)
{
    c->dropped++;
    /* Prune entries older than 1 second */
    uint8_t keep = 0;
    for (uint8_t i = 0; i < c->drop_count; ++i) {
        if ((uint32_t)(now_us - c->drop_times_us[i]) <= 1000000U) {
            c->drop_times_us[keep++] = c->drop_times_us[i];
        }
    }
    if (keep < 12U) {
        c->drop_times_us[keep++] = now_us;
    }
    c->drop_count = keep;
    if (c->state == TXB_STATE_ACTIVE && c->drop_count > 10U) {
        to_safe(c, TXB_REASON_RX_ERROR);
    }
}

static void emit_status(txb_core_t *c, uint32_t now_us, txb_emit_fn emit, void *user)
{
    if (emit == NULL) return;
    uint8_t f[TXB_MCU_LEN];
    memset(f, 0, sizeof(f));
    c->beat++;
    uint8_t *b = &f[4];
    b[0] = (uint8_t)c->state;
    b[1] = (uint8_t)c->reason;
    wr_u16_le(&b[2], c->session);
    wr_u16_le(&b[4], c->beat);
    wr_u16_le(&b[6], c->last_ctrl_seq);
    wr_u16_le(&b[8], c->frame_seq);
    wr_u32_le(&b[10], now_us);
    wr_u32_le(&b[14], c->last_ctrl_us);
    wr_u32_le(&b[18], now_us);
    wr_u16_le(&b[22], (uint16_t)c->axes[0]);
    wr_u16_le(&b[24], (uint16_t)c->axes[1]);
    wr_u16_le(&b[26], (uint16_t)c->axes[2]);
    wr_u16_le(&b[28], (uint16_t)c->axes[3]);
    wr_u16_le(&b[30], c->accepted);
    wr_u16_le(&b[32], c->dropped);
    finish_mcu_frame(f, TXB_T_STATUS);
    emit(f, user);
}

static void emit_info(const txb_core_t *c, txb_emit_fn emit, void *user)
{
    if (emit == NULL) return;
    uint8_t f[TXB_MCU_LEN];
    memset(f, 0, sizeof(f));
    uint8_t *b = &f[4];
    /* <BBBBBBBBHHHHHHHHBBII> matching fpvbot-txbridge protocol.py Info */
    b[0] = 0;  /* fw major */
    b[1] = 1;  /* fw minor */
    b[2] = 0;  /* fw patch */
    b[3] = TXB_PROTO_VER;
    b[4] = TXB_OUTPUT_KIND_ELRS_SDR;
    b[5] = 8;  /* channels */
    b[6] = 0;  /* polarity */
    b[7] = 255; /* direct RF, no PPM pin */
    wr_u16_le(&b[8], 1000U);   /* frame_us = 1000 us (F1000) */
    wr_u16_le(&b[10], 408U);   /* pulse_us = ToA */
    wr_u16_le(&b[12], 1500U);  /* center_us */
    wr_u16_le(&b[14], 988U);   /* min_us */
    wr_u16_le(&b[16], 2012U);  /* max_us */
    wr_u16_le(&b[18], TXB_T1_MS);
    wr_u16_le(&b[20], TXB_FRESH_MS);
    wr_u16_le(&b[22], 500U);   /* wdt_ms */
    b[24] = 3U;                /* safe_frames */
    b[25] = (uint8_t)(TXB_DEVICE_ID_ESP32C5 << 4);
    wr_u32_le(&b[26], c->build_id);
    wr_u32_le(&b[30], c->boot_id);
    finish_mcu_frame(f, TXB_T_INFO);
    emit(f, user);
}

static void emit_hello_ack(const txb_core_t *c, uint32_t nonce, txb_emit_fn emit, void *user)
{
    if (emit == NULL) return;
    uint8_t f[TXB_MCU_LEN];
    memset(f, 0, sizeof(f));
    uint8_t *b = &f[4];
    wr_u32_le(&b[0], nonce);
    wr_u16_le(&b[4], c->session);
    wr_u32_le(&b[6], c->boot_id);
    b[10] = TXB_PROTO_VER;
    finish_mcu_frame(f, TXB_T_HELLO_ACK);
    emit(f, user);
}

void txb_core_init(txb_core_t *c, uint32_t boot_id, uint32_t build_id)
{
    memset(c, 0, sizeof(*c));
    c->state = TXB_STATE_IDLE;
    c->reason = TXB_REASON_NONE;
    c->boot_id = boot_id;
    c->build_id = build_id;
    c->rng_state = boot_id ^ 0x75A961BCU;
    set_safe_axes(c);
}

static void handle_pc_frame(txb_core_t *c, const uint8_t f[TXB_PC_LEN],
                            uint32_t now_us, txb_emit_fn emit, void *user)
{
    uint8_t ftype = f[3];
    uint16_t session = rd_u16_le(&f[4]);
    uint16_t seq = rd_u16_le(&f[6]);

    if (ftype == TXB_T_COMMAND) {
        uint8_t cmd = f[8];
        uint32_t arg = rd_u32_le(&f[10]);

        switch (cmd) {
        case TXB_CMD_INFO:
            emit_info(c, emit, user);
            return;
        case TXB_CMD_HELLO:
            if (arg == 0U) {
                record_drop(c, now_us);
                return;
            }
            c->session = next_session(c);
            c->state = TXB_STATE_IDLE;
            c->reason = TXB_REASON_NONE;
            c->have_control = false;
            c->need_disarm_first = true;
            set_safe_axes(c);
            emit_hello_ack(c, arg, emit, user);
            return;
        case TXB_CMD_START_REQUEST:
            if (session == 0U || session != c->session) {
                record_drop(c, now_us);
                return;
            }
            if (!c->have_control || (uint32_t)(now_us - c->last_ctrl_us) > (TXB_T1_MS * 1000U)) {
                record_drop(c, now_us);
                return;
            }
            c->state = TXB_STATE_ACTIVE;
            c->reason = TXB_REASON_NONE;
            c->need_disarm_first = c->arm_requested;
            emit_status(c, now_us, emit, user);
            return;
        case TXB_CMD_STOP:
            if (c->state == TXB_STATE_ACTIVE) {
                to_safe(c, TXB_REASON_STOP_CMD);
            } else {
                c->session = 0;
                c->state = TXB_STATE_IDLE;
                c->reason = TXB_REASON_STOP_CMD;
                set_safe_axes(c);
            }
            emit_status(c, now_us, emit, user);
            return;
        case TXB_CMD_ARM:
            if (session == 0U || session != c->session) {
                record_drop(c, now_us);
                return;
            }
            if (arg == 0U) {
                c->arm_requested = false;
                c->need_disarm_first = false;
            } else if (arg == 1U && c->state == TXB_STATE_ACTIVE && !c->need_disarm_first) {
                c->arm_requested = true;
            } else {
                record_drop(c, now_us);
            }
            return;
        default:
            record_drop(c, now_us);
            return;
        }
    } else if (ftype == TXB_T_CONTROL) {
        if (session == 0U || session != c->session || c->state == TXB_STATE_SAFE) {
            record_drop(c, now_us);
            return;
        }
        if (c->have_control) {
            uint16_t dseq = (uint16_t)(seq - c->last_ctrl_seq);
            if (dseq == 0U || dseq > 1000U) {
                record_drop(c, now_us);
                return;
            }
        }
        int16_t vals[4];
        for (int i = 0; i < 4; ++i) {
            vals[i] = rd_i16_le(&f[8 + 2 * i]);
            if (vals[i] < -TXB_UNIT_MAX || vals[i] > TXB_UNIT_MAX) {
                record_drop(c, now_us);
                return;
            }
        }
        uint16_t beat_echo = rd_u16_le(&f[16]);
        uint16_t age = (uint16_t)(c->beat - beat_echo);
        if (c->state == TXB_STATE_ACTIVE && age > (TXB_FRESH_MS / TXB_STATUS_PERIOD_MS)) {
            record_drop(c, now_us);
            return;
        }

        memcpy(c->axes, vals, sizeof(vals));
        c->last_ctrl_seq = seq;
        c->last_ctrl_us = now_us;
        c->have_control = true;
        c->accepted++;
        return;
    }

    record_drop(c, now_us);
}

void txb_core_feed_bytes(txb_core_t *c, const uint8_t *data, size_t len,
                         uint32_t now_us, txb_emit_fn emit, void *user)
{
    for (size_t i = 0; i < len; ++i) {
        if (c->rx_len >= sizeof(c->rx_buf)) {
            memmove(c->rx_buf, c->rx_buf + 1, sizeof(c->rx_buf) - 1U);
            c->rx_len = sizeof(c->rx_buf) - 1U;
            record_drop(c, now_us);
        }
        c->rx_buf[c->rx_len++] = data[i];

        while (c->rx_len >= 2U) {
            if (c->rx_buf[0] != TXB_MAGIC_0 || c->rx_buf[1] != TXB_MAGIC_1) {
                memmove(c->rx_buf, c->rx_buf + 1, --c->rx_len);
                continue;
            }
            if (c->rx_len < TXB_PC_LEN) {
                break;
            }
            uint16_t rx_crc = rd_u16_le(&c->rx_buf[18]);
            uint16_t calc_crc = txb_crc16(&c->rx_buf[2], 16U);
            if (c->rx_buf[2] == TXB_PROTO_VER && rx_crc == calc_crc) {
                uint8_t frame[TXB_PC_LEN];
                memcpy(frame, c->rx_buf, TXB_PC_LEN);
                c->rx_len -= TXB_PC_LEN;
                if (c->rx_len > 0U) {
                    memmove(c->rx_buf, c->rx_buf + TXB_PC_LEN, c->rx_len);
                }
                handle_pc_frame(c, frame, now_us, emit, user);
            } else {
                record_drop(c, now_us);
                memmove(c->rx_buf, c->rx_buf + 1, --c->rx_len);
            }
        }
    }
}

void txb_core_tick(txb_core_t *c, uint32_t now_us, bool usb_connected,
                   txb_emit_fn emit, void *user)
{
    if (!usb_connected) {
        if (c->state == TXB_STATE_ACTIVE) {
            to_safe(c, TXB_REASON_USB_LOST);
        } else if (c->session != 0U) {
            c->session = 0;
            c->state = TXB_STATE_IDLE;
            c->reason = TXB_REASON_USB_LOST;
            set_safe_axes(c);
        }
        return;
    }

    if (c->state == TXB_STATE_ACTIVE) {
        if (!c->have_control || (uint32_t)(now_us - c->last_ctrl_us) > (TXB_T1_MS * 1000U)) {
            to_safe(c, TXB_REASON_T1_LOST);
        }
    }

    if ((uint32_t)(now_us - c->last_status_us) >= (TXB_STATUS_PERIOD_MS * 1000U)) {
        c->last_status_us = now_us;
        emit_status(c, now_us, emit, user);
    }
}

static uint16_t unit_to_crsf(int16_t u)
{
    /* -512 -> 172, 0 -> 992, +512 -> 1811 */
    if (u < -TXB_UNIT_MAX) u = -TXB_UNIT_MAX;
    if (u > TXB_UNIT_MAX)  u = TXB_UNIT_MAX;
    int32_t v = 992 + ((int32_t)u * 819) / 512;
    if (v < 172) v = 172;
    if (v > 1811) v = 1811;
    return (uint16_t)v;
}

void txb_core_get_crsf_channels(const txb_core_t *c, uint16_t out_ch[12], bool *out_armed)
{
    for (int i = 0; i < 12; ++i) {
        out_ch[i] = 992U;
    }

    if (c->state == TXB_STATE_ACTIVE) {
        /* AETR channel mapping: CH0=Roll, CH1=Pitch, CH2=Throttle, CH3=Yaw */
        out_ch[0] = unit_to_crsf(c->axes[0]);
        out_ch[1] = unit_to_crsf(c->axes[1]);
        out_ch[2] = unit_to_crsf(c->axes[3]);
        out_ch[3] = unit_to_crsf(c->axes[2]);
        bool armed = c->arm_requested && !c->need_disarm_first;
        out_ch[4] = armed ? 1811U : 172U;
        if (out_armed != NULL) *out_armed = armed;
    } else {
        /* Safe neutral sticks, throttle minimum, DISARMED */
        out_ch[0] = 992U;
        out_ch[1] = 992U;
        out_ch[2] = 172U;
        out_ch[3] = 992U;
        out_ch[4] = 172U;
        if (out_armed != NULL) *out_armed = false;
    }
}

void txb_build_crsf_tlm_frame(const uint8_t *crsf_frame, uint8_t crsf_len,
                              uint32_t radio_rx_us, uint32_t usb_tx_us,
                              uint8_t out_fx[TXB_MCU_LEN])
{
    memset(out_fx, 0, TXB_MCU_LEN);
    uint8_t *b = &out_fx[4];
    wr_u32_le(&b[0], radio_rx_us);
    wr_u32_le(&b[4], usb_tx_us);
    uint8_t n = (crsf_len > 24U) ? 24U : crsf_len;
    b[8] = n;
    uint8_t flags = 0;
    if (crsf_len >= 4U && crsf_frame != NULL) {
        uint8_t crc = elrs4_crsf_crc8(&crsf_frame[2], (size_t)(crsf_len - 3U));
        if (crc == crsf_frame[crsf_len - 1U]) {
            flags |= 0x01U;
        }
        if (crsf_frame[2] == CRSF_TYPE_IMU_PACKED && crsf_len == CRSF_IMU_FRAME_LEN) {
            flags |= 0x02U;
        }
    }
    b[9] = flags;
    if (crsf_frame != NULL && n > 0U) {
        memcpy(&b[10], crsf_frame, n);
    }
    finish_mcu_frame(out_fx, TXB_T_CRSF_TLM);
}

void txb_build_superg_imu_time_frame(uint8_t imu_seq, uint8_t imu_crc8,
                                     uint32_t radio_rx_us, uint32_t usb_tx_us,
                                     uint8_t out_frame[CRSF_IMU_TIME_FRAME_LEN])
{
    out_frame[0] = 0xC8U;
    out_frame[1] = 0x0CU;
    out_frame[2] = CRSF_TYPE_IMU_TIME;
    out_frame[3] = imu_seq;
    out_frame[4] = imu_crc8;
    wr_u32_le(&out_frame[5], radio_rx_us);
    wr_u32_le(&out_frame[9], usb_tx_us);
    out_frame[13] = elrs4_crsf_crc8(&out_frame[2], 11U);
}

/* Big-endian bit reader/writer for 11-byte CRSF 0x13 Packed IMU payload */
static uint32_t read_be_bits(const uint8_t *buf, size_t *bit_pos, unsigned width)
{
    uint32_t val = 0;
    for (unsigned i = 0; i < width; ++i) {
        size_t p = (*bit_pos)++;
        uint8_t bit = (uint8_t)((buf[p >> 3] >> (7U - (p & 7U))) & 1U);
        val = (val << 1) | bit;
    }
    return val;
}

static void write_be_bits(uint8_t *buf, size_t *bit_pos, uint32_t val, unsigned width)
{
    for (unsigned i = 0; i < width; ++i) {
        size_t p = (*bit_pos)++;
        uint8_t bit = (uint8_t)((val >> (width - 1U - i)) & 1U);
        if (bit) {
            buf[p >> 3] |= (uint8_t)(1U << (7U - (p & 7U)));
        }
    }
}

static int16_t sign_extend(uint32_t v, unsigned width)
{
    uint32_t sign_bit = 1UL << (width - 1U);
    if (v & sign_bit) {
        v |= (~0UL << width);
    }
    return (int16_t)v;
}

bool txb_parse_crsf_imu_0x13(const uint8_t *frame, size_t len, crsf_imu_packed_t *out)
{
    memset(out, 0, sizeof(*out));
    if (frame == NULL || len != CRSF_IMU_FRAME_LEN) {
        return false;
    }
    if (frame[1] != (CRSF_IMU_FRAME_LEN - 2U) || frame[2] != CRSF_TYPE_IMU_PACKED) {
        return false;
    }
    if (elrs4_crsf_crc8(&frame[2], CRSF_IMU_FRAME_LEN - 3U) != frame[CRSF_IMU_FRAME_LEN - 1U]) {
        return false;
    }

    const uint8_t *p = &frame[3];
    size_t bp = 0;
    out->sequence = (uint8_t)read_be_bits(p, &bp, 8U);
    for (int i = 0; i < 3; ++i) {
        out->gyro_raw[i] = sign_extend(read_be_bits(p, &bp, 14U), 14U);
    }
    for (int i = 0; i < 3; ++i) {
        out->accel_raw[i] = sign_extend(read_be_bits(p, &bp, 12U), 12U);
    }
    out->valid = true;
    return true;
}

void txb_encode_crsf_imu_0x13(const crsf_imu_packed_t *in, uint8_t out_frame[CRSF_IMU_FRAME_LEN])
{
    memset(out_frame, 0, CRSF_IMU_FRAME_LEN);
    out_frame[0] = 0xEAU;
    out_frame[1] = CRSF_IMU_FRAME_LEN - 2U;
    out_frame[2] = CRSF_TYPE_IMU_PACKED;

    uint8_t *p = &out_frame[3];
    size_t bp = 0;
    write_be_bits(p, &bp, in->sequence, 8U);
    for (int i = 0; i < 3; ++i) {
        write_be_bits(p, &bp, (uint32_t)in->gyro_raw[i] & 0x3FFFU, 14U);
    }
    for (int i = 0; i < 3; ++i) {
        write_be_bits(p, &bp, (uint32_t)in->accel_raw[i] & 0x0FFFU, 12U);
    }
    out_frame[CRSF_IMU_FRAME_LEN - 1U] = elrs4_crsf_crc8(&out_frame[2], CRSF_IMU_FRAME_LEN - 3U);
}
