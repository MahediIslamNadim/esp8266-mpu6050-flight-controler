// ESP-NOW low-latency control RX & telemetry TX (RESEARCH §1.5, FIRMWARE_PLAN M3).
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "protocol.h"

bool    link_init(const uint8_t ground_mac[6], uint8_t wifi_channel = 1);
bool    link_poll_ctrl(mpfc_ctrl_pkt_t *out);
bool    link_send_telem(const mpfc_telem_pkt_t *pkt);

uint8_t link_last_seq(void);
int8_t  link_rssi(void);
uint8_t link_lq(uint32_t now_ms);
bool    link_has_peer(void);
