#include "udp_telem.h"

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <WiFiUdp.h>
#include "../config/params.h"

bool udp_telem_has_init = false;

static WiFiUDP                s_udp;
static uint16_t               s_port      = MPFC_UDP_PORT;
static IPAddress              s_dest_ip(192, 168, 4, 255);
static uint16_t               s_dest_port = MPFC_UDP_PORT;
static udp_param_changed_cb_t s_on_change = nullptr;

bool udp_telem_init(uint16_t port, udp_param_changed_cb_t on_param_changed) {
    s_port = port;
    s_dest_port = port;
    s_on_change = on_param_changed;
    if (s_udp.begin(s_port) == 0) {
        udp_telem_has_init = false;
        return false;
    }
    udp_telem_has_init = true;
    return true;
}

static void send_param_reply(const IPAddress &ip, uint16_t port,
                             uint8_t cmd, uint8_t param_id, float val) {
    mpfc_param_pkt_t reply;
    reply.cmd = cmd;
    reply.param_id = param_id;
    reply.value = val;
    mpfc_param_finalize(&reply);

    s_udp.beginPacket(ip, port);
    s_udp.write((const uint8_t *)&reply, sizeof(reply));
    s_udp.endPacket();
}

void udp_telem_poll(bool is_disarmed) {
    if (!udp_telem_has_init) return;

    int pkt_len = s_udp.parsePacket();
    if (pkt_len <= 0) return;

    uint8_t buf[32];
    int rd = s_udp.read(buf, (pkt_len < (int)sizeof(buf)) ? pkt_len : (int)sizeof(buf));
    IPAddress remote_ip = s_udp.remoteIP();
    uint16_t  remote_port = s_udp.remotePort();

    // Remember ground station IP for unicast telemetry on `s_port` (do not
    // overwrite `s_dest_port` with ephemeral source ports from one-shot CLI calls).
    if (remote_ip != INADDR_NONE) {
        s_dest_ip = remote_ip;
        s_dest_port = s_port;
    }

    if (rd != (int)sizeof(mpfc_param_pkt_t)) return;

    mpfc_param_pkt_t req;
    memcpy(&req, buf, sizeof(req));
    if (!mpfc_param_validate(&req)) return;

    float current_val = 0.0f;
    switch ((mpfc_param_cmd_t)req.cmd) {
        case MPFC_PARAM_CMD_GET:
            if (params_get_by_id(req.param_id, &current_val)) {
                send_param_reply(remote_ip, remote_port,
                                 MPFC_PARAM_CMD_ACK, req.param_id, current_val);
            } else {
                send_param_reply(remote_ip, remote_port,
                                 MPFC_PARAM_CMD_ERR, req.param_id, 0.0f);
            }
            break;

        case MPFC_PARAM_CMD_SET:
            // A malformed/hostile tuning packet must never alter PID, filter,
            // battery or failsafe settings while the propellers can be powered.
            if (is_disarmed && params_set_by_id(req.param_id, req.value)) {
                if (s_on_change) s_on_change(req.param_id);
                params_get_by_id(req.param_id, &current_val);
                send_param_reply(remote_ip, remote_port,
                                 MPFC_PARAM_CMD_ACK, req.param_id, current_val);
            } else {
                send_param_reply(remote_ip, remote_port,
                                 MPFC_PARAM_CMD_ERR, req.param_id, 0.0f);
            }
            break;

        case MPFC_PARAM_CMD_SAVE:
            // Flash erase/write stalls CPU for several ms -> allow ONLY while disarmed!
            if (is_disarmed && params_save()) {
                send_param_reply(remote_ip, remote_port,
                                 MPFC_PARAM_CMD_ACK, req.param_id, 1.0f);
            } else {
                send_param_reply(remote_ip, remote_port,
                                 MPFC_PARAM_CMD_ERR, req.param_id, 0.0f);
            }
            break;

        default:
            break;
    }
}

bool telem_push_packet(const mpfc_telem_pkt_t *pkt) {
    if (!udp_telem_has_init || !pkt) return false;
    // Skip WiFi UDP TX when no ground client is connected to SoftAP so pure
    // ESP-NOW flights incur zero 1 Mbps broadcast airtime.
    if (WiFi.softAPgetStationNum() == 0) return false;
    if (s_udp.beginPacket(s_dest_ip, s_dest_port) == 0) return false;
    s_udp.write((const uint8_t *)pkt, sizeof(*pkt));
    return s_udp.endPacket() == 1;
}
