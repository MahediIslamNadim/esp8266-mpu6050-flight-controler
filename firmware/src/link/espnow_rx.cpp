#include "espnow_rx.h"

#include <Arduino.h>
#include <user_interface.h>
#include <espnow.h>
#include <string.h>

#define CTRL_RING_LEN 8u  // Power of 2 for lock-free mask

static mpfc_ctrl_pkt_t  s_ring[CTRL_RING_LEN];
static volatile uint8_t s_head = 0;
static volatile uint8_t s_tail = 0;

static uint8_t          s_peer_mac[6]     = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static volatile bool    s_lock_mac        = false;
static volatile bool    s_peer_learned    = false;
static uint8_t          s_channel         = 1;

static volatile uint8_t  s_last_seq       = 0;
static volatile bool     s_have_seq       = false;
static volatile uint32_t s_lq_bitmap      = 0;
static volatile uint32_t s_last_rx_ms     = 0;

static bool is_broadcast_mac(const uint8_t mac[6]) {
    for (int i = 0; i < 6; i++) {
        if (mac[i] != 0xFFu) return false;
    }
    return true;
}

static void rx_cb(u8 *mac, u8 *data, u8 len) {
    if (!mac || !data || len != sizeof(mpfc_ctrl_pkt_t)) return;

    if (s_lock_mac && memcmp(mac, s_peer_mac, 6) != 0) {
        return;
    }

    mpfc_ctrl_pkt_t pkt;
    memcpy(&pkt, data, sizeof(pkt));
    if (!mpfc_ctrl_validate(&pkt)) return;

    if (!s_lock_mac) {
        memcpy(s_peer_mac, mac, 6);
        s_lock_mac = true;
        s_peer_learned = true;
    }

    // Sequence duplicate / out-of-order rejection + 32-frame LQ window.
    // If the link has been silent >500 ms (e.g. transmitter power-cycled),
    // accept the new sequence number immediately without dropping frames.
    uint32_t now_ms = millis();
    if (s_have_seq && ((uint32_t)(now_ms - s_last_rx_ms) <= 500u)) {
        if (!mpfc_seq_is_newer(pkt.seq, s_last_seq)) {
            return;
        }
        uint8_t step = (uint8_t)(pkt.seq - s_last_seq);
        if (step >= 32u) {
            s_lq_bitmap = 1u;
        } else {
            s_lq_bitmap = (s_lq_bitmap << step) | 1u;
        }
    } else {
        s_have_seq = true;
        s_lq_bitmap = 0xFFFFFFFFu;
    }
    s_last_seq = pkt.seq;
    s_last_rx_ms = now_ms;

    uint8_t next = (uint8_t)((s_head + 1u) & (CTRL_RING_LEN - 1u));
    if (next != s_tail) {
        s_ring[s_head] = pkt;
        s_head = next;
    }
}

bool link_init(const uint8_t ground_mac[6], uint8_t wifi_channel) {
    memset(s_ring, 0, sizeof(s_ring));
    s_head = s_tail = 0;
    s_have_seq = false;
    s_lq_bitmap = 0;
    s_last_rx_ms = 0;
    s_channel = (wifi_channel >= 1u && wifi_channel <= 13u) ? wifi_channel : 1u;

    wifi_set_channel(s_channel);
    if (esp_now_init() != 0) {
        return false;
    }
    esp_now_set_self_role(ESP_NOW_ROLE_COMBO);

    if (ground_mac && !is_broadcast_mac(ground_mac)) {
        memcpy(s_peer_mac, ground_mac, 6);
        s_lock_mac = true;
        s_peer_learned = false;
        esp_now_add_peer(s_peer_mac, ESP_NOW_ROLE_COMBO, s_channel, NULL, 0);
    } else {
        memset(s_peer_mac, 0xFF, 6);
        s_lock_mac = false;
        s_peer_learned = false;
    }

    esp_now_register_recv_cb(rx_cb);
    return true;
}

bool link_poll_ctrl(mpfc_ctrl_pkt_t *out) {
    if (s_peer_learned) {
        s_peer_learned = false;
        if (!esp_now_is_peer_exist(s_peer_mac)) {
            esp_now_add_peer(s_peer_mac, ESP_NOW_ROLE_COMBO, s_channel, NULL, 0);
        }
    }
    if (s_tail == s_head) return false;
    if (out) *out = s_ring[s_tail];
    s_tail = (uint8_t)((s_tail + 1u) & (CTRL_RING_LEN - 1u));
    return true;
}

bool link_send_telem(const mpfc_telem_pkt_t *pkt) {
    if (!pkt || !s_lock_mac) return false;
    return esp_now_send(s_peer_mac, (u8 *)pkt, sizeof(*pkt)) == 0;
}

uint8_t link_last_seq(void) {
    return s_last_seq;
}

int8_t link_rssi(void) {
    sint8 r = wifi_station_get_rssi();
    // wifi_station_get_rssi() returns 31 when not associated with an AP
    if (r >= 0) return -50;
    return (int8_t)r;
}

uint8_t link_lq(uint32_t now_ms) {
    if (!s_have_seq) return 0;
    uint32_t age_ms = now_ms - s_last_rx_ms;
    if (age_ms > 500u) return 0;

    uint32_t bits = s_lq_bitmap;
    uint8_t count = 0;
    while (bits) {
        bits &= (bits - 1u);
        count++;
    }
    uint8_t pct = (uint8_t)(((uint32_t)count * 100u) / 32u);
    if (age_ms > 150u) {
        // Decay LQ smoothly during link dropout
        uint32_t scale = 500u - age_ms;
        pct = (uint8_t)(((uint32_t)pct * scale) / 350u);
    }
    return pct;
}

bool link_has_peer(void) {
    return s_lock_mac;
}
