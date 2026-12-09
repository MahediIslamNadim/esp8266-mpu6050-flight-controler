#include "params.h"
#include <EEPROM.h>
#include <string.h>

params_t g_params;

void params_defaults(void) {
    memset(&g_params, 0, sizeof(g_params));
    g_params.magic = PARAMS_MAGIC;
    g_params.version = PARAMS_VERSION;
    g_params.kp_rate = 0.4f; g_params.ki_rate = 0.05f; g_params.kd_rate = 0.005f;
    g_params.kp_angle = 2.0f;
    g_params.mah_kp = 0.5f;  g_params.mah_ki = 0.05f;
    g_params.fs_hold_ms = 200; g_params.fs_disarm_ms = 1500;
    g_params.crc = 0; // TODO: FNV-1a over struct minus crc field
}

bool params_load(void) {
    params_defaults();
    EEPROM.begin(sizeof(g_params));
    params_t p;
    EEPROM.get(0, p);
    if (p.magic != PARAMS_MAGIC || p.version != PARAMS_VERSION) return false;
    g_params = p;
    return true;
}

bool params_save(void) {
    EEPROM.begin(sizeof(g_params));
    EEPROM.put(0, g_params);
    return EEPROM.commit();
}
