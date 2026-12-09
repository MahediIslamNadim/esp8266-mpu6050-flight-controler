// Shared wire protocol for ESP-NOW control link + UDP telemetry & param service.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define MPFC_CTRL_MAGIC   0xA5u
#define MPFC_TELEM_MAGIC  0x5Au
#define MPFC_PARAM_MAGIC  0x5Bu

#define MPFC_CH_MAX       8u
#define MPFC_CH_MIN_VAL   200u
#define MPFC_CH_MID_VAL   1000u
#define MPFC_CH_MAX_VAL   1800u

#define MPFC_UDP_PORT     14550u

// Control packet flags (mpfc_ctrl_pkt_t.flags)
#define MPFC_FLAG_ARM       (1u << 0)
#define MPFC_FLAG_CALIBRATE (1u << 1)
#define MPFC_FLAG_BENCH_CAP (1u << 2)  // 15% motor test-stand cap (FIRMWARE_PLAN §5)

// Flight modes (mpfc_ctrl_pkt_t.mode)
typedef enum {
    MPFC_MODE_DISARMED = 0,
    MPFC_MODE_SAFE     = 1,  // Self-level angle mode + throttle cap
    MPFC_MODE_ACRO     = 2,  // Direct rate mode
    MPFC_MODE_LAUNCH   = 3   // Auto-level assist mode
} mpfc_flight_mode_t;

// Parameter service commands (mpfc_param_pkt_t.cmd)
typedef enum {
    MPFC_PARAM_CMD_GET  = 1,
    MPFC_PARAM_CMD_SET  = 2,
    MPFC_PARAM_CMD_SAVE = 3,
    MPFC_PARAM_CMD_ACK  = 4,
    MPFC_PARAM_CMD_ERR  = 5
} mpfc_param_cmd_t;

// Channel order:
//   ch[0] = Roll     (200..1800, 1000 = center)
//   ch[1] = Pitch    (200..1800, 1000 = center)
//   ch[2] = Throttle (200..1800, 200  = zero)
//   ch[3] = Yaw      (200..1800, 1000 = center)
//   ch[4..7] = Aux1..Aux4
typedef struct __attribute__((packed)) {
    uint8_t  magic;           // MPFC_CTRL_MAGIC (0xA5)
    uint8_t  seq;             // Monotonic sequence counter
    uint8_t  flags;           // MPFC_FLAG_*
    uint8_t  mode;            // mpfc_flight_mode_t
    uint16_t ch[MPFC_CH_MAX]; // 200..1800
    uint8_t  crc8;            // CRC-8 over preceding 20 bytes
} mpfc_ctrl_pkt_t;

typedef struct __attribute__((packed)) {
    uint8_t  magic;           // MPFC_TELEM_MAGIC (0x5A)
    uint8_t  seq;
    int16_t  roll_cdeg;       // Roll  in centi-degrees (deg * 100)
    int16_t  pitch_cdeg;      // Pitch in centi-degrees (deg * 100)
    int16_t  yaw_cdeg;        // Yaw   in centi-degrees (deg * 100)
    uint16_t mot[4];          // Motor duties 0..1000
    uint16_t batt_mv;         // Filtered 1S LiPo voltage (mV)
    int8_t   rssi_dbm;        // Link RSSI (dBm)
    uint8_t  state;           // fc_state_t (0=DISARMED, 1=ARMED, 2=FAILSAFE)
    uint8_t  arm_flags;       // arm_block_flags_t bitmask
    uint8_t  lq;              // Link quality 0..100 %
    uint16_t loop_us;         // Fast control loop execution time (us)
    uint8_t  crc8;            // CRC-8 over preceding 24 bytes
} mpfc_telem_pkt_t;

typedef struct __attribute__((packed)) {
    uint8_t  magic;           // MPFC_PARAM_MAGIC (0x5B)
    uint8_t  cmd;             // mpfc_param_cmd_t
    uint8_t  param_id;        // mpfc_param_id_t
    float    value;           // IEEE-754 float32 little-endian
    uint8_t  crc8;            // CRC-8 over preceding 7 bytes
} mpfc_param_pkt_t;

#ifdef __cplusplus
static_assert(sizeof(mpfc_ctrl_pkt_t)  == 21, "mpfc_ctrl_pkt_t must be 21 bytes");
static_assert(sizeof(mpfc_telem_pkt_t) == 25, "mpfc_telem_pkt_t must be 25 bytes");
static_assert(sizeof(mpfc_param_pkt_t) == 8,  "mpfc_param_pkt_t must be 8 bytes");
#endif

uint8_t mpfc_crc8(const uint8_t *data, uint32_t len);

void    mpfc_ctrl_finalize(mpfc_ctrl_pkt_t *pkt);
bool    mpfc_ctrl_validate(const mpfc_ctrl_pkt_t *pkt);

void    mpfc_telem_finalize(mpfc_telem_pkt_t *pkt);
bool    mpfc_telem_validate(const mpfc_telem_pkt_t *pkt);

void    mpfc_param_finalize(mpfc_param_pkt_t *pkt);
bool    mpfc_param_validate(const mpfc_param_pkt_t *pkt);

// Returns true if `seq` is strictly newer than `last_seq` modulo 256 (half-window 128).
bool    mpfc_seq_is_newer(uint8_t seq, uint8_t last_seq);
