// === User/flash_cfg.h ===
#ifndef FLASH_CFG_H
#define FLASH_CFG_H

#include <stdint.h>
#include <stdbool.h>

typedef struct __attribute__((packed, aligned(4))) {
    uint16_t magic;           // 0xA55A
    int16_t  t_setpoint_x10;  // e.g., 215 = 21.5 ¡ãC
    uint8_t  curve_cu;        // 0..10 (0 = disabled, 1..10 = boiler manual curve)
    int16_t  offset_of_x10;   // 200..400 (20.0 ¡ãC .. 40.0 ¡ãC)
    uint8_t  room_influence;  // 0..5
    int16_t  flow_max_x10;    // 400..850 (40.0 ¡ãC .. 85.0 ¡ãC)
    uint32_t seq;             // Wear-leveling sequence counter
    uint16_t crc16;
} thermostat_cfg_t;           // 16 bytes -> 16 slots per 256-byte page

void cfg_load(thermostat_cfg_t *cfg);
void cfg_save(thermostat_cfg_t *cfg);

#endif
