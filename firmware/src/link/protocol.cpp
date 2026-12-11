#include "protocol.h"

// CRC-8/DVB-S2 / CRSF style (poly 0xD5 or 0x31 MSB-first; 0x31 kept consistent)
uint8_t mpfc_crc8(const uint8_t *data, uint32_t len) {
    uint8_t crc = 0;
    while (len--) {
        crc ^= *data++;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x31u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

void mpfc_ctrl_finalize(mpfc_ctrl_pkt_t *pkt) {
    if (!pkt) return;
    pkt->magic = MPFC_CTRL_MAGIC;
    pkt->crc8 = mpfc_crc8((const uint8_t *)pkt, sizeof(*pkt) - 1u);
}

bool mpfc_ctrl_validate(const mpfc_ctrl_pkt_t *pkt) {
    if (!pkt || pkt->magic != MPFC_CTRL_MAGIC) return false;
    uint8_t expected = mpfc_crc8((const uint8_t *)pkt, sizeof(*pkt) - 1u);
    if (expected != pkt->crc8) return false;
    if (pkt->mode > MPFC_MODE_LAUNCH) return false;
    // Reject reserved flag bits instead of silently accepting a future/incompatible frame.
    const uint8_t known_flags = MPFC_FLAG_ARM | MPFC_FLAG_CALIBRATE | MPFC_FLAG_BENCH_CAP;
    if ((pkt->flags & (uint8_t)~known_flags) != 0u) return false;
    for (uint8_t i = 0; i < MPFC_CH_MAX; i++) {
        if (pkt->ch[i] < MPFC_CH_MIN_VAL || pkt->ch[i] > MPFC_CH_MAX_VAL) {
            return false;
        }
    }
    return true;
}

void mpfc_telem_finalize(mpfc_telem_pkt_t *pkt) {
    if (!pkt) return;
    pkt->magic = MPFC_TELEM_MAGIC;
    pkt->crc8 = mpfc_crc8((const uint8_t *)pkt, sizeof(*pkt) - 1u);
}

bool mpfc_telem_validate(const mpfc_telem_pkt_t *pkt) {
    if (!pkt || pkt->magic != MPFC_TELEM_MAGIC) return false;
    return mpfc_crc8((const uint8_t *)pkt, sizeof(*pkt) - 1u) == pkt->crc8;
}

void mpfc_param_finalize(mpfc_param_pkt_t *pkt) {
    if (!pkt) return;
    pkt->magic = MPFC_PARAM_MAGIC;
    pkt->crc8 = mpfc_crc8((const uint8_t *)pkt, sizeof(*pkt) - 1u);
}

bool mpfc_param_validate(const mpfc_param_pkt_t *pkt) {
    if (!pkt || pkt->magic != MPFC_PARAM_MAGIC) return false;
    return mpfc_crc8((const uint8_t *)pkt, sizeof(*pkt) - 1u) == pkt->crc8;
}

bool mpfc_seq_is_newer(uint8_t seq, uint8_t last_seq) {
    uint8_t diff = (uint8_t)(seq - last_seq);
    return (diff > 0u) && (diff < 128u);
}
