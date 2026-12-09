#include "espnow_rx.h"
#include <espnow.h>
#include <user_interface.h>
#include <string.h>

#define RING_LEN 8
static mpfc_ctrl_pkt_t s_ring[RING_LEN];
static volatile uint8_t s_head, s_tail;
static uint8_t s_last_seq = 0;
static int8_t  s_rssi = -127;

static bool valid_pkt(const mpfc_ctrl_pkt_t *p) {
    if (p->magic != MPFC_MAGIC) return false;
    uint8_t crc = mpfc_crc8((const uint8_t *)p, sizeof(*p) - 1);
    return crc == p->crc8;
}

static void rx_cb(uint8_t *mac, uint8_t *data, uint8_t len) {
    s_rssi = wifi_get_rssi();
    if (len != sizeof(mpfc_ctrl_pkt_t)) return;
    mpfc_ctrl_pkt_t p;
    memcpy(&p, data, sizeof(p));
    if (!valid_pkt(&p)) return;
    uint8_t next = (s_head + 1) % RING_LEN;
    if (next != s_tail) {                 // drop on overflow, never block the ISR
        s_ring[s_head] = p;
        s_head = next;
        s_last_seq = p.seq;
    }
}

void link_init(const uint8_t ground_mac[6]) {
    memset(s_ring, 0, sizeof(s_ring));
    s_head = s_tail = 0;
    wifi_set_channel(1);
    espnow_init();
    espnow_set_self_role(ESPNOW_ROLE_COMBO);
    espnow_add_peer((uint8_t *)ground_mac, ESPNOW_ROLE_COMBO, 1, NULL, 0);
    espnow_register_recv_cb(rx_cb);
}

bool link_poll_ctrl(mpfc_ctrl_pkt_t *out) {
    if (s_tail == s_head) return false;
    *out = s_ring[s_tail];
    s_tail = (s_tail + 1) % RING_LEN;
    return true;
}

uint8_t link_last_seq(void) { return s_last_seq; }
int8_t  link_rssi(void)     { return s_rssi; }
