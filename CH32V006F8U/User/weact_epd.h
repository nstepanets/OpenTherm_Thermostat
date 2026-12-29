// === User/weact_epd.h ===
#ifndef WEACT_EPD_H
#define WEACT_EPD_H

#include <stdint.h>
#include <stdbool.h>
#include "flash_cfg.h"
#include "opentherm.h"

void epd_gpio_init(void);
void epd_render_main(const thermostat_cfg_t *cfg, bool bme_ok, int16_t t_room_x10,
                     uint8_t hum_pct, const ot_status_t *st, bool partial_target_only);
void epd_render_menu(const thermostat_cfg_t *cfg, uint8_t selected_idx, bool partial);

#endif
