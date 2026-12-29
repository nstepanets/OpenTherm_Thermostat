#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "debug.h"

// OpenTherm Front-End (All-NPN BC847)
#define OT_TX_PORT        GPIOD
#define OT_TX_PIN         GPIO_Pin_5   // PD5: HIGH = 16.5V active, LOW = 5.4V idle
#define OT_RX_PORT        GPIOD
#define OT_RX_PIN         GPIO_Pin_4   // PD4 (EXTI4): HIGH = boiler idle, LOW = boiler 17-23mA sink

// WeAct 2.9" e-Paper (SSD1680) + P-MOSFET Q4 Power Gate
#define EPD_PWR_PORT      GPIOD
#define EPD_PWR_PIN       GPIO_Pin_0   // PD0: LOW = Q4 ON (3.3V), HIGH = Q4 OFF (0 uA)
#define EPD_BUSY_PORT     GPIOC
#define EPD_BUSY_PIN      GPIO_Pin_0   // PC0 (EXTI0): HIGH while refreshing
#define EPD_SCK_PORT      GPIOC
#define EPD_SCK_PIN       GPIO_Pin_5   // PC5 (SPI1_SCK)
#define EPD_MOSI_PORT     GPIOC
#define EPD_MOSI_PIN      GPIO_Pin_6   // PC6 (SPI1_MOSI)
#define EPD_CS_PORT       GPIOC
#define EPD_CS_PIN        GPIO_Pin_7   // PC7
#define EPD_DC_PORT       GPIOD
#define EPD_DC_PIN        GPIO_Pin_2   // PD2
#define EPD_RST_PORT      GPIOD
#define EPD_RST_PIN       GPIO_Pin_3   // PD3

// I2C1 (Modified GYBMEP BME280, onboard 103 pull-ups)
#define I2C_SDA_PORT      GPIOC
#define I2C_SDA_PIN       GPIO_Pin_1   // PC1
#define I2C_SCL_PORT      GPIOC
#define I2C_SCL_PIN       GPIO_Pin_2   // PC2

// EC11 Rotary Encoder + Pushbutton (220k external pull-ups)
#define ENC_BTN_PORT      GPIOC
#define ENC_BTN_PIN       GPIO_Pin_3   // PC3 (EXTI3)
#define ENC_A_PORT        GPIOC
#define ENC_A_PIN         GPIO_Pin_4   // PC4 (polled inside EXTI6 ISR)
#define ENC_B_PORT        GPIOD
#define ENC_B_PIN         GPIO_Pin_6   // PD6 (EXTI6)

#endif
