// === User/bme280.c ===
#include "bme280.h"
#include "board_pins.h"

#define BME280_ADDR  (0x76 << 1) // SDO tied to GND on GYBMEP module

static uint16_t dig_T1;
static int16_t  dig_T2, dig_T3;
static uint8_t  dig_H1, dig_H3;
static int16_t  dig_H2, dig_H4, dig_H5;
static int8_t   dig_H6;

static bool i2c_wait_event(uint32_t event) {
    uint32_t to = 5000;
    while (!I2C_CheckEvent(I2C1, event)) {
        if (--to == 0) return false;
    }
    return true;
}

static bool bme_write_reg(uint8_t reg, uint8_t val) {
    I2C_GenerateSTART(I2C1, ENABLE);
    if (!i2c_wait_event(I2C_EVENT_MASTER_MODE_SELECT)) return false;
    I2C_Send7bitAddress(I2C1, BME280_ADDR, I2C_Direction_Transmitter);
    if (!i2c_wait_event(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) return false;
    I2C_SendData(I2C1, reg);
    if (!i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) return false;
    I2C_SendData(I2C1, val);
    if (!i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) return false;
    I2C_GenerateSTOP(I2C1, ENABLE);
    return true;
}

static bool bme_read_burst(uint8_t start_reg, uint8_t *buf, uint8_t len) {
    I2C_GenerateSTART(I2C1, ENABLE);
    if (!i2c_wait_event(I2C_EVENT_MASTER_MODE_SELECT)) return false;
    I2C_Send7bitAddress(I2C1, BME280_ADDR, I2C_Direction_Transmitter);
    if (!i2c_wait_event(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) return false;
    I2C_SendData(I2C1, start_reg);
    if (!i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) return false;

    I2C_GenerateSTART(I2C1, ENABLE);
    if (!i2c_wait_event(I2C_EVENT_MASTER_MODE_SELECT)) return false;
    I2C_Send7bitAddress(I2C1, BME280_ADDR, I2C_Direction_Receiver);
    if (!i2c_wait_event(I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED)) return false;

    for (uint8_t i = 0; i < len; i++) {
        if (i == len - 1) {
            I2C_AcknowledgeConfig(I2C1, DISABLE);
            I2C_GenerateSTOP(I2C1, ENABLE);
        }
        if (!i2c_wait_event(I2C_EVENT_MASTER_BYTE_RECEIVED)) return false;
        buf[i] = I2C_ReceiveData(I2C1);
    }
    I2C_AcknowledgeConfig(I2C1, ENABLE);
    return true;
}

bool bme280_init(void) {
    RCC_PB2PeriphClockCmd(RCC_PB2Periph_GPIOC, ENABLE);
    RCC_PB1PeriphClockCmd(RCC_PB1Periph_I2C1, ENABLE);

    GPIO_InitTypeDef gpio = {0};
    gpio.GPIO_Pin = I2C_SDA_PIN | I2C_SCL_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AF_OD;
    gpio.GPIO_Speed = GPIO_Speed_30MHz;
    GPIO_Init(GPIOC, &gpio);

    I2C_InitTypeDef i2c = {0};
    i2c.I2C_ClockSpeed = 100000;
    i2c.I2C_Mode = I2C_Mode_I2C;
    i2c.I2C_DutyCycle = I2C_DutyCycle_2;
    i2c.I2C_Ack = I2C_Ack_Enable;
    i2c.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    I2C_Init(I2C1, &i2c);
    I2C_Cmd(I2C1, ENABLE);

    uint8_t id = 0;
    if (!bme_read_burst(0xD0, &id, 1) || id != 0x60) return false;

    uint8_t c1[6], c2[7], h1;
    bme_read_burst(0x88, c1, 6);
    bme_read_burst(0xA1, &h1, 1);
    bme_read_burst(0xE1, c2, 7);

    dig_T1 = (uint16_t)(c1[1] << 8) | c1[0];
    dig_T2 = (int16_t)(c1[3] << 8) | c1[2];
    dig_T3 = (int16_t)(c1[5] << 8) | c1[4];

    dig_H1 = h1;
    dig_H2 = (int16_t)(c2[1] << 8) | c2[0];
    dig_H3 = c2[2];
    dig_H4 = (int16_t)((c2[3] << 4) | (c2[4] & 0x0F));
    dig_H5 = (int16_t)((c2[5] << 4) | (c2[4] >> 4));
    dig_H6 = (int8_t)c2[6];
    return true;
}

bool bme280_read_forced(int16_t *temp_x10, uint8_t *hum_pct) {
    // 1x humidity oversampling, 1x temp oversampling, pressure skipped, Forced Mode (0x25)
    if (!bme_write_reg(0xF2, 0x01)) return false;
    if (!bme_write_reg(0xF4, 0x25)) return false;

    // Wait ~8 ms for single conversion to finish (status bit 3 = measuring)
    uint8_t status = 0x08;
    for (uint8_t i = 0; i < 20 && (status & 0x08); i++) {
        for (volatile uint16_t d = 0; d < 800; d++); // ~1 ms @ 8 MHz
        bme_read_burst(0xF3, &status, 1);
    }

    uint8_t raw[8];
    if (!bme_read_burst(0xF7, raw, 8)) return false;

    int32_t adc_T = ((int32_t)raw[3] << 12) | ((int32_t)raw[4] << 4) | (raw[5] >> 4);
    int32_t adc_H = ((int32_t)raw[6] << 8)  | raw[7];

    // Bosch official 32-bit integer temperature compensation
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
    int32_t t_fine = var1 + var2;
    int32_t T_x100 = (t_fine * 5 + 128) >> 8;
    *temp_x10 = (int16_t)(T_x100 / 10);

    // Bosch official 32-bit integer humidity compensation
    int32_t v_x1 = t_fine - 76800;
    v_x1 = (((((adc_H << 14) - (((int32_t)dig_H4) << 20) - (((int32_t)dig_H5) * v_x1)) + 16384) >> 15) *
           (((((((v_x1 * ((int32_t)dig_H6)) >> 10) * (((v_x1 * ((int32_t)dig_H3)) >> 11) + 32768)) >> 10) + 2097152) *
           ((int32_t)dig_H2) + 8192) >> 14));
    v_x1 = v_x1 - (((((v_x1 >> 15) * (v_x1 >> 15)) >> 7) * ((int32_t)dig_H1)) >> 4);
    v_x1 = (v_x1 < 0 ? 0 : v_x1);
    v_x1 = (v_x1 > 419430400 ? 419430400 : v_x1);
    *hum_pct = (uint8_t)((v_x1 >> 12) / 1024);
    return true;
}
