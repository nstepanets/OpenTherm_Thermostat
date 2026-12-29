// === User/bme280.h ===
#ifndef BME280_H
#define BME280_H

#include <stdint.h>
#include <stdbool.h>

bool bme280_init(void);
bool bme280_read_forced(int16_t *temp_x10, uint8_t *hum_pct);

#endif
