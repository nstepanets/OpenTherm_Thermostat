/********************************** (C) COPYRIGHT *******************************
 * File Name          : main.c
 * Description        : Bus-Powered OpenTherm Room Thermostat (CH32V006F8U6)
 *******************************************************************************/

#include "debug.h"
#include "board_pins.h"
#include "flash_cfg.h"
#include "opentherm.h"
#include "bme280.h"
#include "weact_epd.h"

extern void ot_rx_edge_isr(void);

static volatile uint32_t sys_ms = 0;
static volatile int8_t   enc_delta = 0;
static volatile uint32_t btn_down_ms     = 0;
static volatile uint32_t btn_held_ms     = 0;
static volatile bool     btn_event_ready = false;

static thermostat_cfg_t cfg;
static ot_status_t      ot_st = {0};

/* 16-entry Gray-code quadrature transition table (+1 CW, -1 CCW, 0 invalid/bounce) */
static const int8_t q_lut[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0
};
static uint8_t q_prev = 0;
static int8_t  q_acc  = 0;

void SysTick_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void SysTick_Handler(void) {
    SysTick->SR = 0;
    sys_ms++;

    /* Poll EC11 quadrature pins every 1 ms */
    uint8_t a = (GPIO_ReadInputDataBit(ENC_A_PORT, ENC_A_PIN) == Bit_SET) ? 1 : 0;
    uint8_t b = (GPIO_ReadInputDataBit(ENC_B_PORT, ENC_B_PIN) == Bit_SET) ? 1 : 0;
    uint8_t curr = (a << 1) | b;

    if (curr != q_prev) {
        q_acc += q_lut[(q_prev << 2) | curr];
        q_prev = curr;

        /* Change '4' to '2' if 1 physical click changes setpoint by 1.0 C instead of 0.5 C */
        if (q_acc >= 4) {
            enc_delta++;
            q_acc = 0;
        } else if (q_acc <= -4) {
            enc_delta--;
            q_acc = 0;
        }
    }
}

void EXTI7_0_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void EXTI7_0_IRQHandler(void) {
    /* EXTI4: OpenTherm RX edge (PD4) */
    if (EXTI_GetITStatus(EXTI_Line4) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line4);
        ot_rx_edge_isr();
    }
    /* EXTI3: Encoder Pushbutton rising & falling edges (PC3) */
    if (EXTI_GetITStatus(EXTI_Line3) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line3);
        if (GPIO_ReadInputDataBit(ENC_BTN_PORT, ENC_BTN_PIN) == Bit_RESET) {
            btn_down_ms = sys_ms; /* Button pressed down */
        } else if (btn_down_ms != 0) {
            uint32_t dur = sys_ms - btn_down_ms;
            btn_down_ms = 0;
            if (dur >= 30) {      /* 30 ms hardware debounce */
                btn_held_ms = dur;
                btn_event_ready = true;
            }
        }
    }
    /* EXTI0: e-Paper BUSY falling edge (PC0) */
    if (EXTI_GetITStatus(EXTI_Line0) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line0);
    }
}

static void encoder_init(void) {
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    EXTI_InitTypeDef EXTI_InitStructure = {0};

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_GPIOC | RCC_PB2Periph_GPIOD | RCC_PB2Periph_AFIO, ENABLE);

    /* PC3 (ENC_BTN): Internal pull-up + both-edge EXTI3 */
    GPIO_InitStructure.GPIO_Pin  = ENC_BTN_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = ENC_A_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = ENC_B_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    /* Seed initial quadrature state */
    uint8_t a = (GPIO_ReadInputDataBit(ENC_A_PORT, ENC_A_PIN) == Bit_SET) ? 1 : 0;
    uint8_t b = (GPIO_ReadInputDataBit(ENC_B_PORT, ENC_B_PIN) == Bit_SET) ? 1 : 0;
    q_prev = (a << 1) | b;

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource3);
    EXTI_InitStructure.EXTI_Line    = EXTI_Line3;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);
}

static void adjust_menu_param(uint8_t idx, int8_t step) {
    switch (idx) {
        case 0: /* CU: 0..10 */
            if (step > 0 && cfg.curve_cu < 10) cfg.curve_cu++;
            if (step < 0 && cfg.curve_cu > 0)  cfg.curve_cu--;
            break;
        case 1: /* OF: 20.0 .. 40.0 C (step 1.0 C) */
            cfg.offset_of_x10 += step * 10;
            if (cfg.offset_of_x10 > 400) cfg.offset_of_x10 = 400;
            if (cfg.offset_of_x10 < 200) cfg.offset_of_x10 = 200;
            break;
        case 2: /* RI: 0..5 */
            if (step > 0 && cfg.room_influence < 5) cfg.room_influence++;
            if (step < 0 && cfg.room_influence > 0) cfg.room_influence--;
            break;
        case 3: /* HI: 40.0 .. 85.0 C (step 5.0 C) */
            cfg.flow_max_x10 += step * 50;
            if (cfg.flow_max_x10 > 850) cfg.flow_max_x10 = 850;
            if (cfg.flow_max_x10 < 400) cfg.flow_max_x10 = 400;
            break;
    }
}

int main(void) {
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
    SystemCoreClockUpdate();
    Delay_Init();

#if (SDI_PRINT == SDI_PR_OPEN)
    SDI_Printf_Enable();
#endif

    /* Configure 1 ms SysTick interrupt */
    SysTick->CTLR = 0;
    SysTick->SR   = 0;
    SysTick->CNT  = 0;
    SysTick->CMP  = (SystemCoreClock / 1000UL) - 1;
    SysTick->CTLR = 0x0F;
    NVIC_EnableIRQ(SysTick_IRQn);

    /* Allow C3 (1,000 uF) reservoir capacitor to charge on cold bus boot */
    /* Wait 600 ms using sys_ms (never call WCH Delay_Ms() once SysTick_IRQn is active) */
    uint32_t boot_t0 = sys_ms;
    while ((sys_ms - boot_t0) < 600) {
        __WFI();
    }

    cfg_load(&cfg);
    epd_gpio_init();
    encoder_init();
    ot_init();

    int16_t t_room_x10 = 210;
    uint8_t hum_pct    = 50;
    bool    bme_inited = bme280_init();
    bool    bme_ok     = bme_inited ? bme280_read_forced(&t_room_x10, &hum_pct) : false;

    /* Initial boot full e-Paper refresh */
    epd_render_main(&cfg, bme_ok, t_room_x10, hum_pct, &ot_st, false);

    uint32_t last_ot_ms       = 0;
    uint32_t last_bme_ms      = 0;
    uint32_t last_full_epd_ms = 0;
    uint32_t pending_epd_ms   = 0;
    uint32_t pending_save_ms  = 0;
    bool     force_full_epd   = false;

    bool    in_menu  = false;
    uint8_t menu_idx = 0;

    while (1) {
        uint32_t now = sys_ms;

        /* 1. Handle Encoder Rotation */
        if (enc_delta != 0) {
            int8_t d = enc_delta;
            enc_delta = 0;
            if (!in_menu) {
                cfg.t_setpoint_x10 += d * 5; /* 0.5 C per detent */
                if (cfg.t_setpoint_x10 > 300) cfg.t_setpoint_x10 = 300;
                if (cfg.t_setpoint_x10 < 100) cfg.t_setpoint_x10 = 100;
                pending_epd_ms  = now + 100;  /* Partial refresh 350 ms after stop */
                pending_save_ms = now + 8000; /* Save to Flash 8 s after stop */
            } else {
                adjust_menu_param(menu_idx, (d > 0) ? 1 : -1);
                pending_epd_ms = now + 100;
            }
        }

                /* 2. Handle Encoder Pushbutton (Instant 2.0 s Hold + Debounced Short Click) */
        if (btn_down_ms != 0 && (now - btn_down_ms) >= 2000) {
            btn_down_ms = 0; /* Consume hold immediately so release won't also fire a click */
            if (!in_menu) {
                in_menu = true;
                menu_idx = 0;
                epd_render_menu(&cfg, menu_idx, false);
            } else {
                in_menu = false;
                cfg_save(&cfg);
                epd_render_main(&cfg, bme_ok, t_room_x10, hum_pct, &ot_st, false);
            }
        }
        if (btn_event_ready) {
            btn_event_ready = false;
            if (in_menu && btn_held_ms < 2000) {
                menu_idx = (menu_idx + 1) & 0x03;
                epd_render_menu(&cfg, menu_idx, true);
            }
        }

        /* 3. Mandatory 1,000 ms OpenTherm Poll */
        if (!in_menu && (now - last_ot_ms) >= 1000) {
            last_ot_ms = now;
            ot_poll_step(&cfg, bme_ok, t_room_x10, &ot_st);

            /* Execute deferred Flash save safely inside OpenTherm idle gap */
            if (pending_save_ms && (int32_t)(now - pending_save_ms) >= 0) {
                pending_save_ms = 0;
                cfg_save(&cfg);
            }
        }

        /* 4. Read BME280 in Forced Mode every 10 s (auto-recovers if hot-plugged) */
        if ((now - last_bme_ms) >= 10000) {
            last_bme_ms = now;
            int16_t new_t = t_room_x10;
            uint8_t new_h = hum_pct;

            if (!bme_inited) {
                bme_inited = bme280_init();
            }
            bool new_ok = bme_inited ? bme280_read_forced(&new_t, &new_h) : false;
            if (!new_ok) {
                bme_inited = false;
            }

            if ((new_ok != bme_ok || (new_ok && new_t != t_room_x10)) && !in_menu) {
                force_full_epd = true;
                pending_epd_ms = now + 100;
            }
            bme_ok     = new_ok;
            t_room_x10 = new_t;
            hum_pct    = new_h;
        }

        /* 5. Execute Deferred e-Paper Refresh (Partial or Periodic Full) */
        if (pending_epd_ms && (int32_t)(now - pending_epd_ms) >= 0) {
            pending_epd_ms = 0;
            if (in_menu) {
                epd_render_menu(&cfg, menu_idx, true);
            } else {
                bool full_due = force_full_epd || ((now - last_full_epd_ms) >= 600000UL); /* Every 10 min */
                force_full_epd = false;
                epd_render_main(&cfg, bme_ok, t_room_x10, hum_pct, &ot_st, !full_due);
                if (full_due) last_full_epd_ms = now;
            }
        }

        /* Sleep CPU until next interrupt (~0.4 mA average draw) */
        __WFI();
    }
}
