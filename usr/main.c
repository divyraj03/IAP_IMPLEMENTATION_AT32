/**
 * @file main.c
 * @brief Custom Bootloader for AT32F403AVCT7 - Power Control + DFU Jump (AN0008 Method 1)
 * @date 2026 (adapted from Robot Controller v3.1 config + AN0008)
 */

#include "at32f403a_407.h"
#include "at32f403a_407_clock.h"   // for system_clock_config()
#include <stdbool.h>                // bool, true, false
#include <string.h>                 // strncmp()
#include <stdio.h>
#include "main.h"
// === Configuration ===
#define APP_ADDRESS             0x08080000          // Your main application start
#define FACTORY_BOOT_ADDRESS    0x1FFFB000          // Factory bootloader (AN0008)
#define DFU_TRIGGER_CMD         "DFU"               // Serial command to enter DFU

// === Power Button & Latch Config (from your config.h) ===

// PUSHBUTTON SIGNAL INPUT (PE4)
#define PUSHBUTTON_SIGNAL_PORT GPIOE
#define PUSHBUTTON_SIGNAL_PIN  GPIO_PINS_4
#define BUTTON_ACTIVE_STATE    true          // true = HIGH when pressed
#define BUTTON_SHORT_PRESS_MS  1000
#define BUTTON_LONG_PRESS_MS   5000
#define BUTTON_DEBOUNCE_MS     50
#define SIGNAL_DETECT_LOW_MS   100

// LATCH PINS
#define LATCH_PIN1_PORT     GPIOE
#define LATCH_PIN1_PIN      GPIO_PINS_3
#define LATCH_PIN1_POWER_ON true
#define LATCH_PIN1_POWER_OFF true

#define LATCH_PIN2_PORT     GPIOA
#define LATCH_PIN2_PIN      GPIO_PINS_5
#define LATCH_PIN2_POWER_ON true
#define LATCH_PIN2_POWER_OFF true

#define LATCH_PIN3_PORT     GPIOA
#define LATCH_PIN3_PIN      GPIO_PINS_6
#define LATCH_PIN3_POWER_ON true
#define LATCH_PIN3_POWER_OFF true

#define LATCH_PIN4_PORT     GPIOC
#define LATCH_PIN4_PIN      GPIO_PINS_11
#define LATCH_PIN4_POWER_ON true
#define LATCH_PIN4_POWER_OFF true

#define LATCH_PIN5_PORT     GPIOE
#define LATCH_PIN5_PIN      GPIO_PINS_7
#define LATCH_PIN5_POWER_ON true
#define LATCH_PIN5_POWER_OFF true
#define PE7_TIMED_OFF_ENABLE true
#define PE7_OFF_DELAY_MS     5000

#define LATCH_PIN6_PORT     GPIOE
#define LATCH_PIN6_PIN      GPIO_PINS_1
#define LATCH_PIN6_POWER_ON true
#define LATCH_PIN6_POWER_OFF true
#define PE1_TIMED_OFF_ENABLE true
#define PE1_OFF_DELAY_MS     5000

// === Power State Machine ===
typedef enum {
    POWER_STATE_OFF,
    POWER_STATE_SIGNAL_DETECTED,
    POWER_STATE_LATCHED_ON,
    POWER_STATE_SIGNAL_OFF_WAIT,
    POWER_STATE_TIMED_OFF_DELAY
} PowerState_t;

static PowerState_t power_state = POWER_STATE_OFF;
static uint32_t signal_start_time = 0;
static uint32_t signal_high_duration = 0;
static bool signal_prev_state = false;
static uint32_t debounce_timer = 0;
static uint32_t timed_off_start = 0;
volatile uint32_t system_tick;   // Global millisecond tick counter


// === AN0008 Method 1: Jump to factory bootloader ===
void jump_to_bootloader_direct(void)
{
    uint32_t stack_ptr = *(uint32_t *)FACTORY_BOOT_ADDRESS;
    uint32_t reset_handler = *(uint32_t *)(FACTORY_BOOT_ADDRESS + 4);

    __set_MSP(stack_ptr);
    void (*jump_func)(void) = (void (*)(void))reset_handler;
    jump_func();
}

// === Cleanup before any jump (AN0008 Method 1 preconditions) ===
void prepare_for_jump(void)
{
    /* Disable all peripheral clocks (reset + disable enable bits) */
    CRM->apb2rst = 0xFFFFFFFF; CRM->apb2rst = 0;
    CRM->apb1rst = 0xFFFFFFFF; CRM->apb1rst = 0;
    CRM->apb2en  = 0;
    CRM->apb1en  = 0;

    /* Disable PLL and switch to HSI */
    crm_clock_source_enable(CRM_CLOCK_SOURCE_PLL, FALSE);
    crm_clock_source_enable(CRM_CLOCK_SOURCE_HICK, TRUE);
    while (crm_flag_get(CRM_HICK_STABLE_FLAG) == RESET);
    crm_sysclk_switch(CRM_SCLK_HICK);

    /* Clear clock interrupt flags */
    CRM->clkint_bit.lickstblfc = TRUE;
    CRM->clkint_bit.lextstblfc = TRUE;
    CRM->clkint_bit.hickstblfc = TRUE;
    CRM->clkint_bit.hextstblfc = TRUE;
    CRM->clkint_bit.pllstblfc  = TRUE;
    CRM->clkint_bit.cfdfc      = TRUE;

    /* Disable SysTick & clear NVIC */
    SysTick->CTRL = 0;
    NVIC->ICER[0] = 0xFFFFFFFF;
    NVIC->ICPR[0] = 0xFFFFFFFF;
}

// === Send string over USART1 ===
void usart1_send_str(const char *str)
{
    while (*str) {
        while (usart_flag_get(USART1, USART_TDBE_FLAG) == RESET);
        usart_data_transmit(USART1, (uint16_t)(*str++));
    }
}

// === Initialize latches (all OFF at start) ===
void latch_pins_init(void)
{
    gpio_init_type cfg;
    gpio_default_para_init(&cfg);

    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOE_PERIPH_CLOCK, TRUE);

    cfg.gpio_mode = GPIO_MODE_OUTPUT;
    cfg.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    cfg.gpio_pull = GPIO_PULL_NONE;
    cfg.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;

    cfg.gpio_pins = LATCH_PIN1_PIN; gpio_init(LATCH_PIN1_PORT, &cfg);
    gpio_bits_write(LATCH_PIN1_PORT, LATCH_PIN1_PIN, LATCH_PIN1_POWER_OFF);

    cfg.gpio_pins = LATCH_PIN2_PIN; gpio_init(LATCH_PIN2_PORT, &cfg);
    gpio_bits_write(LATCH_PIN2_PORT, LATCH_PIN2_PIN, LATCH_PIN2_POWER_OFF);

    cfg.gpio_pins = LATCH_PIN3_PIN; gpio_init(LATCH_PIN3_PORT, &cfg);
    gpio_bits_write(LATCH_PIN3_PORT, LATCH_PIN3_PIN, LATCH_PIN3_POWER_OFF);

    cfg.gpio_pins = LATCH_PIN4_PIN; gpio_init(LATCH_PIN4_PORT, &cfg);
    gpio_bits_write(LATCH_PIN4_PORT, LATCH_PIN4_PIN, LATCH_PIN4_POWER_OFF);

    cfg.gpio_pins = LATCH_PIN5_PIN; gpio_init(LATCH_PIN5_PORT, &cfg);
    gpio_bits_write(LATCH_PIN5_PORT, LATCH_PIN5_PIN, LATCH_PIN5_POWER_OFF);

    cfg.gpio_pins = LATCH_PIN6_PIN; gpio_init(LATCH_PIN6_PORT, &cfg);
    gpio_bits_write(LATCH_PIN6_PORT, LATCH_PIN6_PIN, LATCH_PIN6_POWER_OFF);
}

// === Set all latches ON or OFF ===
void set_latch_pins(bool power_on)
{
    confirm_state state = power_on ? TRUE : FALSE;

    gpio_bits_write(LATCH_PIN1_PORT, LATCH_PIN1_PIN, (LATCH_PIN1_POWER_ON == 1) == state ? TRUE : FALSE);
    gpio_bits_write(LATCH_PIN2_PORT, LATCH_PIN2_PIN, (LATCH_PIN2_POWER_ON == 1) == state ? TRUE : FALSE);
    gpio_bits_write(LATCH_PIN3_PORT, LATCH_PIN3_PIN, (LATCH_PIN3_POWER_ON == 1) == state ? TRUE : FALSE);
    gpio_bits_write(LATCH_PIN4_PORT, LATCH_PIN4_PIN, (LATCH_PIN4_POWER_ON == 1) == state ? TRUE : FALSE);
    gpio_bits_write(LATCH_PIN5_PORT, LATCH_PIN5_PIN, (LATCH_PIN5_POWER_ON == 1) == state ? TRUE : FALSE);
    gpio_bits_write(LATCH_PIN6_PORT, LATCH_PIN6_PIN, (LATCH_PIN6_POWER_ON == 1) == state ? TRUE : FALSE);
}

// === Process power button (PE4) ===
void process_power_signal(void)
{
    bool active = (gpio_input_data_bit_read(PUSHBUTTON_SIGNAL_PORT, PUSHBUTTON_SIGNAL_PIN) == (BUTTON_ACTIVE_STATE ? SET : RESET));

    if (active != signal_prev_state) {
        debounce_timer = system_tick;
        signal_prev_state = active;
    }

    if ((system_tick - debounce_timer) < BUTTON_DEBOUNCE_MS) return;

    switch (power_state) {
        case POWER_STATE_OFF:
            if (active) {
                power_state = POWER_STATE_SIGNAL_DETECTED;
                signal_start_time = system_tick;
            }
            break;

        case POWER_STATE_SIGNAL_DETECTED:
            if (!active) {
                signal_high_duration = system_tick - signal_start_time;
                if (signal_high_duration >= BUTTON_SHORT_PRESS_MS) {
                    set_latch_pins(true);
                    power_state = POWER_STATE_LATCHED_ON;
                    usart1_send_str("Power ON (short press)\r\n");
                } else {
                    power_state = POWER_STATE_OFF;
                }
            } else if ((system_tick - signal_start_time) >= BUTTON_LONG_PRESS_MS) {
                set_latch_pins(false);
                power_state = POWER_STATE_OFF;
                usart1_send_str("Power OFF (long press)\r\n");
            }
            break;

        case POWER_STATE_LATCHED_ON:
            if (active) {
                power_state = POWER_STATE_SIGNAL_OFF_WAIT;
                signal_start_time = system_tick;
            }
            if (PE7_TIMED_OFF_ENABLE || PE1_TIMED_OFF_ENABLE) {
                if (timed_off_start == 0) timed_off_start = system_tick;
                if ((system_tick - timed_off_start) >= PE7_OFF_DELAY_MS) {
                    if (PE7_TIMED_OFF_ENABLE) {
                        gpio_bits_write(LATCH_PIN5_PORT, LATCH_PIN5_PIN, LATCH_PIN5_POWER_OFF);
                    }
                    if (PE1_TIMED_OFF_ENABLE) {
                        gpio_bits_write(LATCH_PIN6_PORT, LATCH_PIN6_PIN, LATCH_PIN6_POWER_OFF);
                    }
                    power_state = POWER_STATE_TIMED_OFF_DELAY;
                    usart1_send_str("Timed OFF activated (PE7/PE1)\r\n");
                }
            }
            break;

        case POWER_STATE_SIGNAL_OFF_WAIT:
            if (!active) {
                signal_high_duration = system_tick - signal_start_time;
                if (signal_high_duration >= BUTTON_LONG_PRESS_MS) {
                    set_latch_pins(false);
                    power_state = POWER_STATE_OFF;
                    timed_off_start = 0;
                    usart1_send_str("Power OFF (long press)\r\n");
                } else {
                    power_state = POWER_STATE_LATCHED_ON;
                }
            }
            break;

        case POWER_STATE_TIMED_OFF_DELAY:
            if (!active) {
                power_state = POWER_STATE_OFF;
                timed_off_start = 0;
            }
            break;

        default:
            power_state = POWER_STATE_OFF;
            break;
    }
}

// === Serial command handler (DFU + latches) ===
bool handle_serial_command(const char *buf)
{
    if (strncmp(buf, "DFU", 3) == 0) {
        usart1_send_str("Entering DFU mode (AN0008 Method 1)...\r\n");
        prepare_for_jump();
        jump_to_bootloader_direct();
        // Code never reaches here
        return true;
    }
    if (strncmp(buf, "LON", 3) == 0) {
        set_latch_pins(true);
        usart1_send_str("Latches ON\r\n");
        return true;
    }
    if (strncmp(buf, "LOFF", 4) == 0) {
        set_latch_pins(false);
        usart1_send_str("Latches OFF\r\n");
        return true;
    }
    return false;
}

// === SysTick init (1 ms) ===
void systick_init(void)
{
    SysTick->LOAD = (SystemCoreClock / 1000) - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk   |
                    SysTick_CTRL_ENABLE_Msk;
}

// === Main ===
int main(void)
{
    system_clock_config();
    systick_init();                         // 1 ms ticks

    // Enable clocks
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOE_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_USART1_PERIPH_CLOCK, TRUE);

    // USART1 GPIO: PA9 TX, PA10 RX
    gpio_init_type cfg;
    gpio_default_para_init(&cfg);

    cfg.gpio_pins = GPIO_PINS_9;
    cfg.gpio_mode = GPIO_MODE_MUX;
    gpio_init(GPIOA, &cfg);

    cfg.gpio_pins = GPIO_PINS_10;
    cfg.gpio_mode = GPIO_MODE_INPUT;
    gpio_init(GPIOA, &cfg);

    // USART1 115200 8N1
    usart_init(USART1, 115200, USART_DATA_8BITS, USART_STOP_1_BIT);
    usart_transmitter_enable(USART1, TRUE);
    usart_receiver_enable(USART1, TRUE);
    usart_enable(USART1, TRUE);

    usart1_send_str("\r\nBootloader Ready - Power + DFU Support\r\n");
    usart1_send_str("Commands: LON / LOFF / DFU\r\n");

    latch_pins_init();

    char rx_buf[16] = {0};
    uint8_t rx_idx = 0;

    while (1) {
        process_power_signal();

        // Serial receive
        if (usart_flag_get(USART1, USART_RDBF_FLAG) != RESET) {
            uint8_t ch = (uint8_t)usart_data_receive(USART1);
            if (ch == '\r' || ch == '\n' || rx_idx >= 15) {
                rx_buf[rx_idx] = '\0';
                handle_serial_command(rx_buf);
                rx_idx = 0;
            } else if (rx_idx < 15) {
                rx_buf[rx_idx++] = (char)ch;
            }
        }

        // Status every ~1 second
        if ((system_tick % 1000) == 0) {
            usart1_send_str("Power: ");
            usart1_send_str(power_state == POWER_STATE_LATCHED_ON ? "ON" : "OFF");
            usart1_send_str("  Tick: ");
            char tick_str[16];
            sprintf(tick_str, "%lu\r\n", system_tick);
            usart1_send_str(tick_str);
        }
    }
}
