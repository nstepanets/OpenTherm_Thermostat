// === User/opentherm.c ===
#include "opentherm.h"
#include "board_pins.h"

// OpenTherm Message Types
#define OT_READ_DATA     0
#define OT_WRITE_DATA    1
#define OT_READ_ACK      4
#define OT_WRITE_ACK     5

// OpenTherm Data-IDs
#define ID_STATUS        0
#define ID_TSET          1
#define ID_REL_MOD       17
#define ID_TROOM         24
#define ID_TBOILER       25
#define ID_TOUTSIDE      27

typedef enum { OT_IDLE, OT_TX_BUSY, OT_RX_WAIT, OT_RX_DONE } ot_state_t;

static volatile ot_state_t ot_state = OT_IDLE;
static volatile uint64_t   tx_manchester_bits; // 34 bits * 2 half-bits = 68 half-bits
static volatile uint8_t    tx_half_idx;
static volatile uint32_t   rx_frame;
static volatile uint8_t    rx_bit_cnt;
static volatile uint16_t   last_edge_us;
static volatile uint8_t    half_bit_accum;
static int32_t             pi_integral_x100 = 0;

static uint32_t ot_build_frame(uint8_t msg_type, uint8_t data_id, uint16_t data_val) {
    uint32_t f = ((uint32_t)(msg_type & 0x07) << 28) |
                 ((uint32_t)data_id << 16) | data_val;
    // Compute even parity over bits 30..0
    uint32_t v = f;
    uint8_t ones = 0;
    while (v) { ones ^= (v & 1); v >>= 1; }
    if (ones) f |= (1UL << 31);
    return f;
}

static bool ot_check_parity(uint32_t f) {
    uint8_t ones = 0;
    while (f) { ones ^= (f & 1); f >>= 1; }
    return (ones == 0);
}

void ot_init(void) {
    RCC_PB2PeriphClockCmd(RCC_PB2Periph_GPIOD | RCC_PB2Periph_AFIO | RCC_PB2Periph_TIM1, ENABLE);
    RCC_PB1PeriphClockCmd(RCC_PB1Periph_TIM2, ENABLE);

    GPIO_InitTypeDef gpio = {0};
    // PD5: OT_TX Push-Pull Output (idle LOW)
    gpio.GPIO_Pin = OT_TX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_30MHz;
    GPIO_Init(OT_TX_PORT, &gpio);
    GPIO_ResetBits(OT_TX_PORT, OT_TX_PIN);

    // PD4: OT_RX Floating Input (external 22k pull-up R7)
    gpio.GPIO_Pin = OT_RX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(OT_RX_PORT, &gpio);

    // TIM1: Free-running 1 MHz (1 us) timestamp timer (8 MHz / 8 = 1 MHz)
    TIM_TimeBaseInitTypeDef tb = {0};
    tb.TIM_Prescaler = (SystemCoreClock / 1000000UL) - 1;
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_Period = 0xFFFF;
    TIM_TimeBaseInit(TIM1, &tb);
    TIM_Cmd(TIM1, ENABLE);

    // TIM2: 500 us half-bit TX ticker (enabled only during TX)
    tb.TIM_Period = 499;
    TIM_TimeBaseInit(TIM2, &tb);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

    // EXTI4 on PD4 (Both edges for Manchester RX)
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOD, GPIO_PinSource4);
    EXTI_InitTypeDef exti = {0};
    exti.EXTI_Line = EXTI_Line4;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);

    NVIC_EnableIRQ(TIM2_IRQn);
    NVIC_EnableIRQ(EXTI7_0_IRQn);
}

// 500 us TX Half-Bit ISR
void TIM2_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM2_IRQHandler(void) {
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET) {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
        if (tx_half_idx < 68) {
            uint8_t bit = (tx_manchester_bits >> (67 - tx_half_idx)) & 1;
            if (bit) GPIO_SetBits(OT_TX_PORT, OT_TX_PIN);
            else     GPIO_ResetBits(OT_TX_PORT, OT_TX_PIN);
            tx_half_idx++;
        } else {
            GPIO_ResetBits(OT_TX_PORT, OT_TX_PIN); // Ensure idle LOW
            TIM_Cmd(TIM2, DISABLE);
            rx_frame = 0;
            rx_bit_cnt = 0;
            half_bit_accum = 0;
            last_edge_us = TIM1->CNT;
            ot_state = OT_RX_WAIT;
        }
    }
}

// Called from EXTI7_0_IRQHandler when EXTI_Line4 triggers
void ot_rx_edge_isr(void) {
    if (ot_state != OT_RX_WAIT) return;
    uint16_t now = TIM1->CNT;
    uint16_t dt = now - last_edge_us;
    last_edge_us = now;

    // Manchester active-low RX: pin LOW = bus 1, pin HIGH = bus 0
    uint8_t level = (GPIO_ReadInputDataBit(OT_RX_PORT, OT_RX_PIN) == Bit_RESET) ? 1 : 0;

    if (rx_bit_cnt == 0) {
        // Start bit leading edge (0 -> 1 transition at mid-bit)
        rx_bit_cnt = 1;
        half_bit_accum = 0;
        return;
    }

    if (dt >= 350 && dt <= 650) {
        half_bit_accum++;
        if (half_bit_accum == 2) {
            half_bit_accum = 0;
            if (rx_bit_cnt <= 32) {
                rx_frame = (rx_frame << 1) | level;
            }
            rx_bit_cnt++;
        }
    } else if (dt >= 800 && dt <= 1200) {
        half_bit_accum = 0;
        if (rx_bit_cnt <= 32) {
            rx_frame = (rx_frame << 1) | level;
        }
        rx_bit_cnt++;
    } else {
        // Noise or gap reset
        rx_bit_cnt = 0;
        half_bit_accum = 0;
        return;
    }

    if (rx_bit_cnt >= 34) { // 1 start + 32 data + 1 stop
        ot_state = OT_RX_DONE;
    }
}

static bool ot_transact(uint8_t msg_type, uint8_t id, uint16_t val, uint32_t *resp) {
    uint32_t frame = ot_build_frame(msg_type, id, val);

    // Encode 1 start (1) + 32 bits + 1 stop (1) into 68 Manchester half-bits (1 -> 10, 0 -> 01)
    uint64_t m = 0;
    m = (m << 2) | 0b10; // Start bit '1'
    for (int i = 31; i >= 0; i--) {
        uint8_t b = (frame >> i) & 1;
        m = (m << 2) | (b ? 0b10 : 0b01);
    }
    m = (m << 2) | 0b10; // Stop bit '1'

    tx_manchester_bits = m;
    tx_half_idx = 0;
    ot_state = OT_TX_BUSY;

    TIM1->CNT = 0;
    TIM1->INTFR = ~TIM_FLAG_Update;
    TIM2->CNT = 0;
    TIM_Cmd(TIM2, ENABLE);

    // Sleep (__WFI) until RX finishes or 850 ms timeout expires
    uint16_t wraps = 0;
    while (ot_state != OT_RX_DONE) {
        __WFI();
        if (TIM1->INTFR & TIM_FLAG_Update) {
            TIM1->INTFR = ~TIM_FLAG_Update;
            if (++wraps > 13) { // 13 * 65.5 ms = ~850 ms timeout
                ot_state = OT_IDLE;
                return false;
            }
        }
    }

    ot_state = OT_IDLE;
    if (!ot_check_parity(rx_frame)) return false;
    *resp = rx_frame;
    return true;
}

static uint16_t calc_flow_f88(const thermostat_cfg_t *cfg, bool bme_ok, int16_t t_room_x10,
                              bool out_valid, int16_t t_out_x10, bool *ch_en) {
    bool use_weather_curve = (cfg->curve_cu > 0 && out_valid);

    // Safe fault behavior when BME280 is disconnected
    if (!bme_ok) {
        pi_integral_x100 = 0;
        if (!use_weather_curve) {
            // No room sensor AND no outdoor curve -> safely turn CH OFF
            *ch_en = false;
            return 0;
        }
        // Pure outdoor weather curve (no room trim bias)
        *ch_en = true;
        int32_t cold_delta = 100 - t_out_x10; // Pivot at +10.0 °„C
        if (cold_delta < 0) cold_delta = 0;
        int32_t flow_x10 = cfg->offset_of_x10 + ((int32_t)cfg->curve_cu * cold_delta) / 4;
        if (flow_x10 < cfg->offset_of_x10) flow_x10 = cfg->offset_of_x10;
        if (flow_x10 > cfg->flow_max_x10)  flow_x10 = cfg->flow_max_x10;
        return (uint16_t)((flow_x10 << 8) / 10);
    }

    int16_t err_x10 = cfg->t_setpoint_x10 - t_room_x10;
    if (err_x10 <= -4) {
        *ch_en = false;
        pi_integral_x100 = 0;
        return 0;
    }
    *ch_en = true;

    pi_integral_x100 += err_x10;
    if (pi_integral_x100 >  8000) pi_integral_x100 =  8000;
    if (pi_integral_x100 < -8000) pi_integral_x100 = -8000;

    int32_t flow_x10;
    if (use_weather_curve) {
        int32_t cold_delta = 100 - t_out_x10; // Pivot at +10.0 °„C
        if (cold_delta < 0) cold_delta = 0;
        int32_t curve_x10 = cfg->offset_of_x10 + ((int32_t)cfg->curve_cu * cold_delta) / 4;
        int32_t trim_x10  = (err_x10 * (int32_t)cfg->room_influence)
                          + ((pi_integral_x100 * (int32_t)cfg->room_influence) / 200);
        flow_x10 = curve_x10 + trim_x10;
        if (flow_x10 < cfg->offset_of_x10) flow_x10 = cfg->offset_of_x10;
    } else {
        flow_x10 = 250 + (err_x10 * 8) + (pi_integral_x100 / 50);
        if (flow_x10 < 250) flow_x10 = 250;
    }

    if (flow_x10 > cfg->flow_max_x10) flow_x10 = cfg->flow_max_x10;
    return (uint16_t)((flow_x10 << 8) / 10);
}

// Call once every 1,000 ms
void ot_poll_step(thermostat_cfg_t *cfg, bool bme_ok, int16_t t_room_x10, ot_status_t *st) {
    static uint8_t cycle = 0;
    uint32_t resp = 0;
    bool ch_enable = false;

    uint16_t tset_f88 = calc_flow_f88(cfg, bme_ok, t_room_x10, st->outdoor_valid, st->t_outdoor_x10, &ch_enable);
    st->target_flow_f88 = tset_f88;

    // 1. Always exchange Mandatory Status (ID 0) every 1 s
    uint16_t master_flags = ((ch_enable ? 1 : 0) << 8) | (1 << 9); // CH enable + DHW enable
    if (ot_transact(OT_READ_DATA, ID_STATUS, master_flags, &resp)) {
        st->bus_ok       = true;
        st->fault_active = (resp & 0x01) != 0;
        st->ch_active    = (resp & 0x02) != 0;
        st->dhw_active   = (resp & 0x04) != 0;
    } else {
        st->bus_ok = false;
        return;
    }

    // 2. Round-robin secondary Data-IDs on subsequent 1 s ticks
    switch (cycle++ & 0x03) {
        case 0: // Write Target Boiler Flow Temp (ID 1)
            ot_transact(OT_WRITE_DATA, ID_TSET, tset_f88, &resp);
            break;
        case 1: // Read Outdoor NTC Temp (ID 27)
            if (ot_transact(OT_READ_DATA, ID_TOUTSIDE, 0, &resp) && ((resp >> 28) & 0x7) == OT_READ_ACK) {
                int16_t t_out = (int16_t)(((int32_t)(int16_t)(resp & 0xFFFF) * 10) >> 8);
                if (t_out >= -400 && t_out <= 600) {
                    st->t_outdoor_x10 = t_out;
                    st->outdoor_valid = true;
                } else {
                    st->outdoor_valid = false;
                }
            } else {
                st->outdoor_valid = false;
            }
            break;
        case 2: // Read Boiler Flow Temp (ID 25) & Modulation (ID 17)
            if (ot_transact(OT_READ_DATA, ID_TBOILER, 0, &resp) && ((resp >> 28) & 0x7) == OT_READ_ACK) {
                st->t_boiler_x10 = (int16_t)(((int32_t)(int16_t)(resp & 0xFFFF) * 10) >> 8);
            }
            break;
        case 3: // Write Room Temp (ID 24) only if BME280 is valid + Read Relative Modulation (ID 17)
            if (bme_ok) {
                ot_transact(OT_WRITE_DATA, ID_TROOM, (uint16_t)((t_room_x10 << 8) / 10), &resp);
            }
            if (ot_transact(OT_READ_DATA, ID_REL_MOD, 0, &resp) && ((resp >> 28) & 0x7) == OT_READ_ACK) {
                st->modulation_pct = (uint8_t)((resp & 0xFFFF) >> 8);
            }
            break;
    }
}
