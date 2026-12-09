// ESP-NOW control link RX (plan §1.5). Callback only copies into a ring buffer.
#pragma once
#include <stdint.h>
#include "protocol.h"

void  link_init(const uint8_t ground_mac[6]);
bool  link_poll_ctrl(mpfc_ctrl_pkt_t *out);  // true if a fresh, CRC-valid packet arrived
uint8_t link_last_seq(void);
int8_t  link_rssi(void);
