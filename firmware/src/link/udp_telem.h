// Non-blocking UDP telemetry broadcaster & live parameter service (FIRMWARE_PLAN M4).
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "protocol.h"

typedef void (*udp_param_changed_cb_t)(uint8_t param_id);

extern bool udp_telem_has_init;

bool udp_telem_init(uint16_t port = MPFC_UDP_PORT,
                    udp_param_changed_cb_t on_param_changed = nullptr);
void udp_telem_poll(bool is_disarmed);
bool telem_push_packet(const mpfc_telem_pkt_t *pkt);
