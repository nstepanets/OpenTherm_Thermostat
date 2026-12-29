// === User/opentherm.h ===
#ifndef OPENTHERM_H
#define OPENTHERM_H

#include <stdint.h>
#include <stdbool.h>
#include "flash_cfg.h"

typedef struct {
    bool     bus_ok;
    bool     ch_active;
    bool     dhw_active;
    bool     fault_active;
    bool     outdoor_valid;
    int16_t  t_outdoor_x10;   // Data-ID 27 (0.1 øC)
    int16_t  t_boiler_x10;    // Data-ID 25 (0.1 øC)
    uint8_t  modulation_pct;  // Data-ID 17 (0..100%)
    uint16_t target_flow_f88; // Last sent Data-ID 1
} ot_status_t;

void ot_init(void);
void ot_poll_step(thermostat_cfg_t *cfg, bool bme_ok, int16_t t_room_x10, ot_status_t *st);

#endif
