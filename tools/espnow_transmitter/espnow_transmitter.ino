// Companion ESP8266 ESP-NOW Ground Transmitter & Telemetry Receiver
// for esp8266-mpu6050-flight-controler (Channel 1, 100 Hz control frames).
//
// Flash onto a second ESP8266 (NodeMCU / Wemos D1 Mini / ESP-12E).
// Works out-of-the-box over USB Serial (115200 baud) for bench bring-up
// (15% motor cap ON by default), and supports hardware ARM/MODE switches.
//
// Serial Bench Controls (115200 baud):
//   SPACE / d : Instant DISARM + zero throttle
//   a         : Toggle ARM switch (requires throttle=200 & level drone)
//   b         : Toggle 15% Bench-Test Cap (ON by default for prop-off testing!)
//   c         : Trigger gyro calibration (while disarmed)
//   1 / 2 / 3 : Mode 1=SAFE (angle), 2=ACRO (rate), 3=LAUNCH (gentle angle)
//   w / s / 0 : Throttle +40 / -40 / 0=minimum(200)
//   j / l     : Roll  left / right  (r = center sticks)
//   i / k     : Pitch back / forward
//   q / e     : Yaw   CCW  / CW

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <user_interface.h>
#include <espnow.h>

#define WIFI_CHANNEL      1
#define TX_RATE_HZ        100

#define MPFC_CTRL_MAGIC   0xA5u
#define MPFC_TELEM_MAGIC  0x5Au
#define MPFC_CH_MIN_VAL   200u
#define MPFC_CH_MID_VAL   1000u
#define MPFC_CH_MAX_VAL   1800u

#define MPFC_FLAG_ARM       (1u << 0)
#define MPFC_FLAG_CALIBRATE (1u << 1)
#define MPFC_FLAG_BENCH_CAP (1u << 2)

// Set to your drone's STA MAC (printed on drone Serial boot), or leave
// FF:FF:FF:FF:FF:FF for automatic one-on-one pairing on WIFI_CHANNEL.
static uint8_t DRONE_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

typedef struct __attribute__((packed)) {
    uint8_t  magic;
    uint8_t  seq;
    uint8_t  flags;
    uint8_t  mode;
    uint16_t ch[8];
    uint8_t  crc8;
} mpfc_ctrl_pkt_t;

typedef struct __attribute__((packed)) {
    uint8_t  magic;
    uint8_t  seq;
    int16_t  roll_cdeg;
    int16_t  pitch_cdeg;
    int16_t  yaw_cdeg;
    uint16_t mot[4];
    uint16_t batt_mv;
    int8_t   rssi_dbm;
    uint8_t  state;
    uint8_t  arm_flags;
    uint8_t  lq;
    uint16_t loop_us;
    uint8_t  crc8;
} mpfc_telem_pkt_t;

static_assert(sizeof(mpfc_ctrl_pkt_t)  == 21, "mpfc_ctrl_pkt_t size mismatch");
static_assert(sizeof(mpfc_telem_pkt_t) == 25, "mpfc_telem_pkt_t size mismatch");

static uint8_t  s_seq        = 0;
static bool     s_armed_sw   = false;
static bool     s_bench_cap  = true;   // Safe 15% cap enabled on boot
static uint8_t  s_cal_frames = 0;
static uint8_t  s_mode       = 1;      // 1 = SAFE
static uint16_t s_ch[8]      = {1000, 1000, 200, 1000, 1000, 1000, 1000, 1000};
static uint32_t s_last_tx_ms = 0;

static volatile bool    s_have_telem = false;
static mpfc_telem_pkt_t s_telem;

static uint8_t calc_crc8(const uint8_t *data, uint32_t len) {
    uint8_t crc = 0;
    while (len--) {
        crc ^= *data++;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x31u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static uint16_t clamp_ch(int32_t v) {
    if (v < (int32_t)MPFC_CH_MIN_VAL) return MPFC_CH_MIN_VAL;
    if (v > (int32_t)MPFC_CH_MAX_VAL) return MPFC_CH_MAX_VAL;
    return (uint16_t)v;
}

static void on_telem_rx(u8 * /*mac*/, u8 *data, u8 len) {
    if (!data || len != sizeof(mpfc_telem_pkt_t)) return;
    if (data[0] != MPFC_TELEM_MAGIC) return;
    if (calc_crc8(data, sizeof(mpfc_telem_pkt_t) - 1u) != data[sizeof(mpfc_telem_pkt_t) - 1u]) {
        return;
    }
    memcpy(&s_telem, data, sizeof(s_telem));
    s_have_telem = true;
}

static void handle_serial_keys(void) {
    while (Serial.available() > 0) {
        int c = Serial.read();
        switch (c) {
            case ' ':
            case 'd':
            case 'D':
                s_armed_sw = false;
                s_ch[2] = MPFC_CH_MIN_VAL;
                s_ch[0] = s_ch[1] = s_ch[3] = MPFC_CH_MID_VAL;
                Serial.println(F("[TX] DISARMED (thr=200)"));
                break;
            case 'a':
            case 'A':
                s_armed_sw = !s_armed_sw;
                Serial.printf("[TX] ARM switch -> %s\r\n", s_armed_sw ? "ON" : "OFF");
                break;
            case 'b':
            case 'B':
                s_bench_cap = !s_bench_cap;
                Serial.printf("[TX] Bench 15%% motor cap -> %s\r\n", s_bench_cap ? "ON" : "OFF");
                break;
            case 'c':
            case 'C':
                if (!s_armed_sw) {
                    s_cal_frames = 5;
                    Serial.println(F("[TX] Requested IMU gyro calibration"));
                }
                break;
            case '1': s_mode = 1; Serial.println(F("[TX] Mode -> SAFE")); break;
            case '2': s_mode = 2; Serial.println(F("[TX] Mode -> ACRO")); break;
            case '3': s_mode = 3; Serial.println(F("[TX] Mode -> LAUNCH")); break;
            case '0': s_ch[2] = MPFC_CH_MIN_VAL; break;
            case 'w': case 'W': s_ch[2] = clamp_ch((int32_t)s_ch[2] + 40); break;
            case 's': case 'S': s_ch[2] = clamp_ch((int32_t)s_ch[2] - 40); break;
            case 'j': case 'J': s_ch[0] = clamp_ch((int32_t)s_ch[0] - 80); break;
            case 'l': case 'L': s_ch[0] = clamp_ch((int32_t)s_ch[0] + 80); break;
            case 'k': case 'K': s_ch[1] = clamp_ch((int32_t)s_ch[1] + 80); break;
            case 'i': case 'I': s_ch[1] = clamp_ch((int32_t)s_ch[1] - 80); break;
            case 'q': case 'Q': s_ch[3] = clamp_ch((int32_t)s_ch[3] + 80); break;
            case 'e': case 'E': s_ch[3] = clamp_ch((int32_t)s_ch[3] - 80); break;
            case 'r': case 'R':
                s_ch[0] = s_ch[1] = s_ch[3] = MPFC_CH_MID_VAL;
                break;
            default:
                break;
        }
    }
}

void setup() {
    Serial.begin(115200);
    Serial.println();
    Serial.println(F("[TX] MPFC ESP-NOW Ground Transmitter starting..."));

    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.setSleepMode(WIFI_NONE_SLEEP);
    WiFi.setOutputPower(17.5f);
    WiFi.disconnect();
    wifi_set_channel(WIFI_CHANNEL);

    if (esp_now_init() != 0) {
        Serial.println(F("[TX] ERROR: esp_now_init failed!"));
        while (true) { delay(500); }
    }
    esp_now_set_self_role(ESP_NOW_ROLE_COMBO);
    esp_now_add_peer(DRONE_MAC, ESP_NOW_ROLE_COMBO, WIFI_CHANNEL, NULL, 0);
    esp_now_register_recv_cb(on_telem_rx);

    Serial.printf("[TX] Ready! TX MAC: %s | Ch: %u | BenchCap: ON\r\n",
                  WiFi.macAddress().c_str(), (unsigned)WIFI_CHANNEL);
    Serial.println(F("[TX] Keys: SPACE=Disarm  a=Arm  b=BenchCap  w/s/0=Thr  j/l=Roll  i/k=Pitch  q/e=Yaw  r=Center"));
}

void loop() {
    handle_serial_keys();

    uint32_t now_ms = millis();
    if ((uint32_t)(now_ms - s_last_tx_ms) >= (1000u / TX_RATE_HZ)) {
        s_last_tx_ms = now_ms;

        mpfc_ctrl_pkt_t pkt;
        pkt.magic = MPFC_CTRL_MAGIC;
        pkt.seq   = s_seq++;
        pkt.flags = 0;
        if (s_armed_sw)       pkt.flags |= MPFC_FLAG_ARM;
        if (s_bench_cap)      pkt.flags |= MPFC_FLAG_BENCH_CAP;
        if (s_cal_frames > 0) {
            pkt.flags |= MPFC_FLAG_CALIBRATE;
            s_cal_frames--;
        }
        pkt.mode = s_mode;
        for (int i = 0; i < 8; i++) pkt.ch[i] = s_ch[i];
        pkt.crc8 = calc_crc8((const uint8_t *)&pkt, sizeof(pkt) - 1u);

        esp_now_send(DRONE_MAC, (u8 *)&pkt, sizeof(pkt));
    }

    static uint32_t s_last_print_ms = 0;
    if (s_have_telem && (uint32_t)(now_ms - s_last_print_ms) >= 250u) {
        s_last_print_ms = now_ms;
        mpfc_telem_pkt_t t;
        noInterrupts();
        memcpy(&t, (const void *)&s_telem, sizeof(t));
        s_have_telem = false;
        interrupts();

        const char *st = (t.state == 1) ? "ARMED" : (t.state == 2) ? "FAILSAFE" : "DISARM";
        Serial.printf("[TELEM] %s | R:%+5.1f P:%+5.1f Y:%+5.1f | M:[%3u,%3u,%3u,%3u] | "
                      "Bat:%.2fV | LQ:%3u%% | Flg:0x%02X | Thr:%4u%s\r\n",
                      st,
                      t.roll_cdeg / 100.0f, t.pitch_cdeg / 100.0f, t.yaw_cdeg / 100.0f,
                      t.mot[0], t.mot[1], t.mot[2], t.mot[3],
                      t.batt_mv / 1000.0f, t.lq, t.arm_flags,
                      s_ch[2], s_bench_cap ? "(CAP15%)" : "");
    }
}
