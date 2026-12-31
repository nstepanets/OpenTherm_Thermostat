#include "flash_cfg.h"
#include "debug.h"
#include <string.h>

#define CFG_PAGE_ADDR   0x0800F700UL  /* Last 256-byte page of 62 KB Flash */
#define CFG_SLOTS       16
#define CFG_MAGIC       0xA55A

static uint16_t calc_crc16(const uint8_t *data, uint8_t len) {
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
        }
    }
    return crc;
}

void cfg_load(thermostat_cfg_t *cfg) {
    const thermostat_cfg_t *slots = (const thermostat_cfg_t *)CFG_PAGE_ADDR;
    int best = -1;
    uint32_t max_seq = 0;

    for (int i = 0; i < CFG_SLOTS; i++) {
        if (slots[i].magic == CFG_MAGIC) {
            uint16_t c = calc_crc16((const uint8_t *)&slots[i], sizeof(thermostat_cfg_t) - 2);
            if (c == slots[i].crc16 && slots[i].seq >= max_seq) {
                max_seq = slots[i].seq;
                best = i;
            }
        }
    }

    if (best >= 0) {
        memcpy(cfg, &slots[best], sizeof(thermostat_cfg_t));
    } else {
        /* Factory defaults */
        cfg->magic          = CFG_MAGIC;
        cfg->t_setpoint_x10 = 215; /* 21.5 C */
        cfg->curve_cu       = 5;   /* Radiator curve CU=5 */
        cfg->offset_of_x10  = 300; /* 30.0 C pivot at +10 C */
        cfg->room_influence = 2;   /* Balanced BME280 room trim */
        cfg->flow_max_x10   = 750; /* 75.0 C max limit */
        cfg->seq            = 1;
        cfg->crc16          = calc_crc16((uint8_t *)cfg, sizeof(thermostat_cfg_t) - 2);
    }
}

void cfg_save(thermostat_cfg_t *cfg) {
    thermostat_cfg_t stored;
    cfg_load(&stored);

    /* Compare all setting fields (ignore seq and crc16); skip write if identical */
    if (memcmp(cfg, &stored, sizeof(thermostat_cfg_t) - 6) == 0) {
        return;
    }

    uint32_t page_buf[64]; /* 64 * 4 bytes = 256-byte Flash page */
    memcpy(page_buf, (const void *)CFG_PAGE_ADDR, 256);

    thermostat_cfg_t *slots = (thermostat_cfg_t *)page_buf;
    int target_slot = -1;

    for (int i = 0; i < CFG_SLOTS; i++) {
        if (slots[i].magic == 0xFFFF) {
            target_slot = i;
            break;
        }
    }

    if (target_slot < 0) {
        memset(page_buf, 0xFF, 256);
        target_slot = 0;
    }

    cfg->magic = CFG_MAGIC;
    cfg->seq++;
    cfg->crc16 = calc_crc16((uint8_t *)cfg, sizeof(thermostat_cfg_t) - 2);
    memcpy(&slots[target_slot], cfg, sizeof(thermostat_cfg_t));

    __disable_irq();
    FLASH_Unlock_Fast();
    FLASH_ErasePage_Fast(CFG_PAGE_ADDR);
    FLASH_BufReset();
    for (uint8_t w = 0; w < 64; w++) {
        FLASH_BufLoad(CFG_PAGE_ADDR + (uint32_t)w * 4, page_buf[w]);
    }
    FLASH_ProgramPage_Fast(CFG_PAGE_ADDR);
    FLASH_Lock_Fast();
    __enable_irq();
}
