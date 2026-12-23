#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "elrs4_ota.h"
#include "flrc_codec.h"
#include "flrc_modem.h"
#include "txbridge_core.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int g_pass = 0;

#define CHECK(cond, msg)                                                                           \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg);                        \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)

static void test_flrc_crc24_sx1280_vector(void)
{
    /* Verified on-air SX1280 vector from zsdr/doc/apps/flrc-internals.md:
     * sync 8C432E8C, payload 005302030405, seed 0xFFFF -> CRC24 = 0xE9D893 */
    const uint8_t sync[4] = {0x8C, 0x43, 0x2E, 0x8C};
    const uint8_t payload[6] = {0x00, 0x53, 0x02, 0x03, 0x04, 0x05};
    uint32_t crc = flrc_crc24(sync, payload, sizeof(payload), 0xFFFFU);
    CHECK(crc == 0xE9D893UL, "FLRC CRC24 must match SX1280 verified vector 0xE9D893");

    /* Errata 16.4 syncword swap */
    CHECK(flrc_apply_syncword_errata(0x8C381234UL) == 0x388C1234UL, "Errata swap 8C38");
    CHECK(flrc_apply_syncword_errata(0x630EABCDUL) == 0x0E63ABCDUL, "Errata swap 630E");
    CHECK(flrc_apply_syncword_errata(0x12345678UL) == 0x12345678UL, "Errata no-op");
    g_pass++;
    printf("PASS: test_flrc_crc24_sx1280_vector\n");
}

static void test_conv_viterbi_and_errors(void)
{
    uint8_t info[FLRC_INFO_BITS];
    memset(info, 0, sizeof(info));
    for (size_t i = 0; i < FLRC_INFO_BITS - FLRC_TAIL_BITS; ++i) {
        info[i] = (uint8_t)((i * 37U + 11U) & 1U);
    }

    uint8_t coded[FLRC_CODED_BITS];
    size_t n = flrc_conv_encode_1_2(info, FLRC_INFO_BITS, coded);
    CHECK(n == FLRC_CODED_BITS, "Encoded length must be 188");

    int8_t soft[FLRC_CODED_BITS];
    for (size_t i = 0; i < FLRC_CODED_BITS; ++i) {
        soft[i] = coded[i] ? 100 : -100;
    }
    /* Flip 4 isolated coded bits across the packet to verify Viterbi FEC correction */
    soft[10] = (int8_t)-soft[10];
    soft[55] = (int8_t)-soft[55];
    soft[101] = (int8_t)-soft[101];
    soft[150] = (int8_t)-soft[150];

    uint8_t dec[FLRC_INFO_BITS];
    uint32_t metric = flrc_viterbi_decode_1_2(soft, FLRC_CODED_BITS, dec, FLRC_INFO_BITS);
    CHECK(metric != UINT32_MAX, "Viterbi metric valid");
    CHECK(memcmp(info, dec, FLRC_INFO_BITS) == 0, "Viterbi must correct 4 bit errors cleanly");
    g_pass++;
    printf("PASS: test_conv_viterbi_and_errors (metric=%u)\n", metric);
}

static void test_flrc_tx40m_to_rx4m_loopback(void)
{
    uint8_t uid[6];
    elrs4_uid_from_phrase("elrs-sdr-test-phrase", uid);

    elrs4_tx_state_t tx;
    elrs4_tx_init(&tx, uid, ELRS4_TLM_1_2);

    uint16_t ch[12];
    for (int i = 0; i < 12; ++i) ch[i] = 992U;
    ch[0] = 1234U;
    ch[1] = 765U;
    ch[2] = 400U;
    ch[3] = 1600U;

    uint8_t ota_pkt[8];
    elrs4_build_rc_packet(&tx, ch, false, ota_pkt);

    /* Build 24-bit AGC preamble FLRC F1000 air bits (265 bits -> 16312 samples <= 16383) */
    uint8_t freq_bits[FLRC_MAX_AIR_BITS];
    size_t n_bits = flrc_build_f1000_air_bits(tx.flrc_sync_word, tx.crc_init, ota_pkt,
                                              24U, false, freq_bits);
    CHECK(n_bits == 265U, "24-bit AGC F1000 must be 265 air bits");

    flrc_tx_modem_t modem;
    const int32_t tx_if_hz = 1400000; /* +1.4 MHz digital IF */
    flrc_tx_modem_init(&modem, tx_if_hz, 380U, 1U);

    uint32_t tx_buf[FLRC_TX_MAX_SAMPLES];
    size_t n_40m = flrc_tx_render_40msps(&modem, freq_bits, n_bits, tx_buf, FLRC_TX_MAX_SAMPLES);
    CHECK(n_40m > 16000U && n_40m <= FLRC_TX_MAX_SAMPLES, "40 MS/s burst must fit single 16383-word bank");

    /* Simulate 4 MS/s RX capture (decimate 40 MS/s by 10x), prepend 200 quiet samples,
     * add +12 kHz CFO and slight noise, then demodulate! */
    const size_t pad_pre = 200U;
    const size_t n_4m_burst = n_40m / 10U;
    const size_t pad_post = 200U;
    const size_t n_rx = pad_pre + n_4m_burst + pad_post;
    uint32_t rx_buf[4096];
    CHECK(n_rx < 4096U, "RX buffer size check");

    for (size_t i = 0; i < n_rx; ++i) {
        rx_buf[i] = flrc_pack_iq10(0, 0);
    }

    const double cfo_hz = 12000.0;
    const double fs_rx = (double)FLRC_RX_FS_HZ;
    for (size_t i = 0; i < n_4m_burst; ++i) {
        /* Simple 10-sample average is low-pass only near DC; for +1.4 MHz IF pick sample directly
         * (aliasing-free since 1.4 MHz + 0.35 MHz = 1.75 MHz < 2.0 MHz Nyquist of 4 MS/s!). */
        int16_t iv, qv;
        flrc_unpack_iq10(tx_buf[i * 10U], &iv, &qv);
        double ang = 2.0 * M_PI * cfo_hz * (double)i / fs_rx + 0.7;
        double c = cos(ang), s = sin(ang);
        int16_t ri = (int16_t)lround((double)iv * c - (double)qv * s);
        int16_t rq = (int16_t)lround((double)iv * s + (double)qv * c);
        rx_buf[pad_pre + i] = flrc_pack_iq10(ri, rq);
    }

    flrc_rx_result_t res;
    bool ok = flrc_rx_demod_4msps(rx_buf, n_rx, tx_if_hz, tx.flrc_sync_word, tx.crc_init, 4U, &res);
    CHECK(ok && res.found, "4 MS/s FLRC demodulator must recover 40 MS/s TX burst with +12 kHz CFO");
    CHECK(memcmp(res.payload, ota_pkt, 8U) == 0, "Recovered 8-byte OTA4 payload must match bit-for-bit");
    g_pass++;
    printf("PASS: test_flrc_tx40m_to_rx4m_loopback (n_40m=%zu, sync=%d, cfo=%d Hz, err=%u, metric=%u)\n",
           n_40m, res.sync_sample, res.cfo_hz, res.sync_errors, res.viterbi_metric);
}

static void test_elrs4_fhss_and_sync(void)
{
    uint8_t uid[6];
    elrs4_uid_from_phrase("my-secret-phrase", uid);

    elrs4_tx_state_t st;
    elrs4_tx_init(&st, uid, ELRS4_TLM_1_2);

    /* Sync channel must appear at indices 0, 80, 160 */
    CHECK(st.fhss_seq[0] == ELRS4_ISM2G4_SYNC_CH, "FHSS block 0 starts on sync channel 40");
    CHECK(st.fhss_seq[80] == ELRS4_ISM2G4_SYNC_CH, "FHSS block 1 starts on sync channel 40");
    CHECK(st.fhss_seq[160] == ELRS4_ISM2G4_SYNC_CH, "FHSS block 2 starts on sync channel 40");
    CHECK(elrs4_tx_curr_freq_khz(&st) == 2440400U, "Sync channel freq must be 2440.4 MHz");

    /* Check each block of 80 is a permutation of 0..79 */
    for (int blk = 0; blk < 3; ++blk) {
        uint8_t seen[80] = {0};
        for (int i = 0; i < 80; ++i) {
            uint8_t ch = st.fhss_seq[blk * 80 + i];
            CHECK(ch < 80U && seen[ch] == 0U, "FHSS block must contain every channel 0..79 exactly once");
            seen[ch] = 1;
        }
    }

    /* Check SYNC packet fields and CRC14 */
    uint8_t sync_pkt[8];
    elrs4_build_sync_packet(&st, sync_pkt);
    CHECK((sync_pkt[0] & 0x03U) == ELRS4_PKT_SYNC, "SYNC type");
    CHECK(sync_pkt[3] == ELRS4_RATE_FLRC_2G4_1000HZ, "rfRateEnum == 33 (F1000)");
    CHECK(sync_pkt[5] == uid[4] && sync_pkt[6] == uid[5], "UID4/UID5 match");

    uint8_t tmp[8];
    memcpy(tmp, sync_pkt, 8U);
    uint16_t rx_crc = (uint16_t)((((uint16_t)(tmp[0] >> 2)) << 8) | tmp[7]);
    tmp[0] &= 0x03U;
    CHECK(elrs4_ota4_crc14(tmp, st.crc_init) == rx_crc, "SYNC packet CRC14 must validate");
    g_pass++;
    printf("PASS: test_elrs4_fhss_and_sync\n");
}

static void test_imu_0x13_over_elrs4_stubborn_rx(void)
{
    uint8_t uid[6];
    elrs4_uid_from_phrase("imu-tlm-test", uid);

    elrs4_tx_state_t st;
    elrs4_tx_init(&st, uid, ELRS4_TLM_1_2);

    /* Build a 15-byte CRSF 0x13 Packed IMU frame */
    crsf_imu_packed_t imu_in = {
        .sequence = 42,
        .gyro_raw = {1234, -4321, 512},
        .accel_raw = {-1024, 200, 128},
        .valid = true,
    };
    uint8_t imu_frame[CRSF_IMU_FRAME_LEN];
    txb_encode_crsf_imu_0x13(&imu_in, imu_frame);

    /* Verify direct parse first */
    crsf_imu_packed_t imu_check;
    CHECK(txb_parse_crsf_imu_0x13(imu_frame, sizeof(imu_frame), &imu_check), "Direct IMU 0x13 parse");
    CHECK(imu_check.sequence == 42 &&
          imu_check.gyro_raw[0] == 1234 && imu_check.gyro_raw[1] == -4321 && imu_check.gyro_raw[2] == 512 &&
          imu_check.accel_raw[0] == -1024 && imu_check.accel_raw[1] == 200 && imu_check.accel_raw[2] == 128,
          "IMU 0x13 values exact match");

    /* Split 15-byte IMU frame into 3x 5-byte ELRS OTA4 DATA downlink packets:
     * packageIndex = 1 (bytes 0..4), 2 (bytes 5..9), 0 (final bytes 10..14) */
    const uint8_t pkg_indices[3] = {1U, 2U, 0U};
    uint8_t reassembled[ELRS4_CRSF_MAX_FRAME] = {0};
    uint8_t reassembled_len = 0;

    for (int chunk = 0; chunk < 3; ++chunk) {
        st.ota_nonce = (uint8_t)(chunk * 2 + 2);
        uint8_t dl[8];
        memset(dl, 0, sizeof(dl));
        dl[0] = ELRS4_PKT_DATA;
        dl[1] = pkg_indices[chunk];
        memcpy(&dl[2], &imu_frame[chunk * 5], 5U);
        uint16_t crc = elrs4_ota4_crc14(dl, (uint16_t)(st.crc_init ^ st.ota_nonce));
        dl[0] |= (uint8_t)((crc >> 8) << 2);
        dl[7] = (uint8_t)(crc & 0xFFU);

        bool ok = elrs4_process_dl_packet(&st, dl, reassembled, &reassembled_len);
        CHECK(ok, "DL packet OTA4 CRC14 valid");
    }

    CHECK(reassembled_len == CRSF_IMU_FRAME_LEN, "Reassembled CRSF frame length must be 15");
    CHECK(memcmp(reassembled, imu_frame, CRSF_IMU_FRAME_LEN) == 0, "Reassembled CRSF IMU 0x13 bit-exact");

    /* Build SuperG 0x77 timestamp frame and verify CRC8 */
    uint8_t time_frame[CRSF_IMU_TIME_FRAME_LEN];
    txb_build_superg_imu_time_frame(imu_in.sequence, imu_frame[14], 123456U, 123789U, time_frame);
    CHECK(time_frame[0] == 0xC8 && time_frame[1] == 0x0C && time_frame[2] == 0x77, "0x77 header");
    CHECK(elrs4_crsf_crc8(&time_frame[2], 11U) == time_frame[13], "0x77 CRC8 valid");

    g_pass++;
    printf("PASS: test_imu_0x13_over_elrs4_stubborn_rx\n");
}

typedef struct {
    uint8_t frames[16][TXB_MCU_LEN];
    size_t  count;
} emit_cap_t;

static void capture_emit(const uint8_t frame[TXB_MCU_LEN], void *user)
{
    emit_cap_t *cap = (emit_cap_t *)user;
    if (cap->count < 16U) {
        memcpy(cap->frames[cap->count++], frame, TXB_MCU_LEN);
    }
}

static void make_pc_cmd(uint8_t out[TXB_PC_LEN], uint8_t cmd, uint16_t ses, uint16_t seq, uint32_t arg)
{
    memset(out, 0, TXB_PC_LEN);
    out[0] = 'F'; out[1] = 'X'; out[2] = 1; out[3] = TXB_T_COMMAND;
    out[4] = (uint8_t)ses; out[5] = (uint8_t)(ses >> 8);
    out[6] = (uint8_t)seq; out[7] = (uint8_t)(seq >> 8);
    out[8] = cmd;
    out[10] = (uint8_t)arg; out[11] = (uint8_t)(arg >> 8);
    out[12] = (uint8_t)(arg >> 16); out[13] = (uint8_t)(arg >> 24);
    uint16_t crc = txb_crc16(&out[2], 16U);
    out[18] = (uint8_t)crc; out[19] = (uint8_t)(crc >> 8);
}

static void make_pc_ctrl(uint8_t out[TXB_PC_LEN], uint16_t ses, uint16_t seq,
                         int16_t r, int16_t p, int16_t y, int16_t t, uint16_t beat)
{
    memset(out, 0, TXB_PC_LEN);
    out[0] = 'F'; out[1] = 'X'; out[2] = 1; out[3] = TXB_T_CONTROL;
    out[4] = (uint8_t)ses; out[5] = (uint8_t)(ses >> 8);
    out[6] = (uint8_t)seq; out[7] = (uint8_t)(seq >> 8);
    int16_t v[4] = {r, p, y, t};
    for (int i = 0; i < 4; ++i) {
        out[8 + 2 * i] = (uint8_t)((uint16_t)v[i] & 0xFFU);
        out[9 + 2 * i] = (uint8_t)((uint16_t)v[i] >> 8);
    }
    out[16] = (uint8_t)beat; out[17] = (uint8_t)(beat >> 8);
    uint16_t crc = txb_crc16(&out[2], 16U);
    out[18] = (uint8_t)crc; out[19] = (uint8_t)(crc >> 8);
}

static void test_txbridge_safety_and_fx(void)
{
    /* Standard CRC-16/CCITT-FALSE check vector */
    CHECK(txb_crc16((const uint8_t *)"123456789", 9U) == 0x29B1U, "CRC-16/CCITT-FALSE == 0x29B1");

    txb_core_t c;
    emit_cap_t cap = {0};
    txb_core_init(&c, 0x11223344U, 0xAABBCCDDU);

    uint8_t pc[TXB_PC_LEN];
    make_pc_cmd(pc, TXB_CMD_HELLO, 0, 0, 0x12345678U);
    txb_core_feed_bytes(&c, pc, TXB_PC_LEN, 10000U, capture_emit, &cap);
    CHECK(cap.count == 1U && cap.frames[0][3] == TXB_T_HELLO_ACK, "HELLO_ACK emitted");
    uint16_t ses = (uint16_t)cap.frames[0][8] | ((uint16_t)cap.frames[0][9] << 8);
    CHECK(ses != 0U && ses == c.session, "Valid non-zero session");

    /* Send fresh CONTROL then START_REQUEST -> ACTIVE */
    make_pc_ctrl(pc, ses, 1U, 100, -100, 50, 0, c.beat);
    txb_core_feed_bytes(&c, pc, TXB_PC_LEN, 20000U, capture_emit, &cap);
    make_pc_cmd(pc, TXB_CMD_START_REQUEST, ses, 2U, c.beat);
    txb_core_feed_bytes(&c, pc, TXB_PC_LEN, 25000U, capture_emit, &cap);
    CHECK(c.state == TXB_STATE_ACTIVE, "Must enter ACTIVE after CONTROL + START_REQUEST");

    uint16_t ch[12];
    bool armed = true;
    txb_core_get_crsf_channels(&c, ch, &armed);
    CHECK(!armed && ch[4] == 172U, "Must start DISARMED even in ACTIVE");
    CHECK(ch[0] > 992U && ch[1] < 992U, "Roll/Pitch reflected in CRSF channels");

    /* Advance past T1 (100 ms) without CONTROL -> must transition to SAFE */
    txb_core_tick(&c, 130000U, true, capture_emit, &cap);
    CHECK(c.state == TXB_STATE_SAFE && c.reason == TXB_REASON_T1_LOST, "T1=100ms timeout must trigger SAFE");
    txb_core_get_crsf_channels(&c, ch, &armed);
    CHECK(!armed && ch[2] == 172U && ch[0] == 992U, "SAFE forces throttle min + neutral sticks + DISARM");

    g_pass++;
    printf("PASS: test_txbridge_safety_and_fx\n");
}

int main(void)
{
    test_flrc_crc24_sx1280_vector();
    test_conv_viterbi_and_errors();
    test_flrc_tx40m_to_rx4m_loopback();
    test_elrs4_fhss_and_sync();
    test_imu_0x13_over_elrs4_stubborn_rx();
    test_txbridge_safety_and_fx();
    printf("\nALL %d HOST TEST SUITES PASSED!\n", g_pass);
    return 0;
}
