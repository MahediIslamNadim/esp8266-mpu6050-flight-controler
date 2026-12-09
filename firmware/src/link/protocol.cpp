#include "protocol.h"

// CRC-8/MAXIM (polynomial 0x31 reflected → 0x8C step), matches Betaflight CRSF.
uint8_t mpfc_crc8(const uint8_t *data, uint32_t len) {
    uint8_t crc = 0;
    while (len--) {
        crc ^= *data++;
        for (int i = 0; i < 8; i++)
            crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : (crc << 1);
    }
    return crc;
}
