// Shared radio packet format — used by firmware and any ground app.
#pragma once
#include <stdint.h>

#define MPFC_MAGIC 0xA5
#define MPFC_CH_MAX 8

typedef struct __attribute__((packed)) {
    uint8_t  magic;        // MPFC_MAGIC
    uint8_t  seq;          // increments per packet, dropped on wrap-skip
    uint8_t  flags;        // bit0 arm, bit1 failsafe-held
    uint8_t  mode;         // 0 disarmed 1 safe(angle) 2 acro
    uint16_t ch[MPFC_CH_MAX]; // 200..1800, 1000 = center (Aileron,Elevator,Throttle,Rudder,Aux1..4)
    uint8_t  crc8;
} mpfc_ctrl_pkt_t;

typedef struct __attribute__((packed)) {
    int16_t roll, pitch, yaw; // centi-degrees (x100)
    uint16_t mot[4];          // 0..1000 duty
    uint16_t batt_mv;
    int8_t   rssi_dbm;
    uint8_t  state;           // 0 disarmed 1 armed 2 failsafe
    uint8_t  lq;              // link quality 0..100
} mpfc_telem_pkt_t;

uint8_t mpfc_crc8(const uint8_t *data, uint32_t len);
