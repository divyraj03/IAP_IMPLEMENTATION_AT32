/**
 * @file main.c
 * @brief Custom IAP Bootloader for AT32F403A/407 (256 KB flash)
 * - Bootloader ~16 KB @ 0x08000000
 * - Application expected @ 0x08004000 (offset 0x4000)
 * - Detailed logging + manual JUMP command + SysTick disable before jump
 */
#include "at32f403a_407.h"
#include "at32f403a_407_clock.h"
#include "at32f403a_407_flash.h"
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

// === IAP Configuration ===
#define APP_ADDRESS 0x08004000UL
#define IAP_FLAG_ADDRESS 0x08003FFCUL
#define IAP_FLAG_UPDATE 0x5555AAAAUL
#define IAP_FLAG_NORMAL 0x00000000UL
#define IAP_BUFFER_SIZE 1024
#define MAX_FIRMWARE_SIZE (240 * 1024UL)

// === Power & Latch Config ===
#define PUSHBUTTON_SIGNAL_PORT GPIOE
#define PUSHBUTTON_SIGNAL_PIN GPIO_PINS_4
#define BUTTON_ACTIVE_STATE true
#define BUTTON_SHORT_PRESS_MS 1000
#define BUTTON_LONG_PRESS_MS 5000
#define BUTTON_DEBOUNCE_MS 50
#define SIGNAL_DETECT_LOW_MS 100

#define LATCH_PIN1_PORT GPIOE
#define LATCH_PIN1_PIN GPIO_PINS_3
#define LATCH_PIN1_POWER_ON true
#define LATCH_PIN1_POWER_OFF true

#define LATCH_PIN2_PORT GPIOA
#define LATCH_PIN2_PIN GPIO_PINS_5
#define LATCH_PIN2_POWER_ON true
#define LATCH_PIN2_POWER_OFF true

#define LATCH_PIN3_PORT GPIOA
#define LATCH_PIN3_PIN GPIO_PINS_6
#define LATCH_PIN3_POWER_ON true
#define LATCH_PIN3_POWER_OFF true

#define LATCH_PIN4_PORT GPIOC
#define LATCH_PIN4_PIN GPIO_PINS_11
#define LATCH_PIN4_POWER_ON true
#define LATCH_PIN4_POWER_OFF true

#define LATCH_PIN5_PORT GPIOE
#define LATCH_PIN5_PIN GPIO_PINS_7
#define LATCH_PIN5_POWER_ON true
#define LATCH_PIN5_POWER_OFF true
#define PE7_TIMED_OFF_ENABLE true
#define PE7_OFF_DELAY_MS 5000

#define LATCH_PIN6_PORT GPIOE
#define LATCH_PIN6_PIN GPIO_PINS_1
#define LATCH_PIN6_POWER_ON true
#define LATCH_PIN6_POWER_OFF true
#define PE1_TIMED_OFF_ENABLE true
#define PE1_OFF_DELAY_MS 5000

typedef enum {
    POWER_STATE_OFF,
    POWER_STATE_SIGNAL_DETECTED,
    POWER_STATE_LATCHED_ON,
    POWER_STATE_SIGNAL_OFF_WAIT,
    POWER_STATE_TIMED_OFF_DELAY
} PowerState_t;

// === Globals ===
static PowerState_t power_state = POWER_STATE_OFF;
static uint32_t signal_start_time = 0;
static uint32_t signal_high_duration = 0;
static bool signal_prev_state = false;
static uint32_t debounce_timer = 0;
static uint32_t timed_off_start = 0;
volatile uint32_t system_tick = 0;
static uint8_t rx_buffer[IAP_BUFFER_SIZE];
static uint32_t rx_index = 0;

// === Function prototypes ===
void systick_init(void);
void usart1_send_str(const char *str);
void usart1_send_byte(uint8_t b);
void usart1_send_hex32(const char *prefix, uint32_t value);
void latch_pins_init(void);
void set_latch_pins(bool power_on);
void process_power_signal(void);
uint32_t get_iap_flag(void);
flash_status_type set_iap_flag(uint32_t value);
flash_status_type flash_program_block(uint32_t addr, const uint8_t *data, uint32_t len);
void enter_iap_mode(void);
void jump_to_app(void);

// === Logging helper ===
void usart1_send_hex32(const char *prefix, uint32_t value) {
    char buf[40];
    sprintf(buf, "%s0x%08lX\r\n", prefix, value);
    usart1_send_str(buf);
}

// === Main ===
int main(void) {
    system_clock_config();
    systick_init();
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOE_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_USART1_PERIPH_CLOCK, TRUE);

    gpio_init_type cfg;
    gpio_default_para_init(&cfg);
    cfg.gpio_pins = GPIO_PINS_9;
    cfg.gpio_mode = GPIO_MODE_MUX;
    gpio_init(GPIOA, &cfg);
    cfg.gpio_pins = GPIO_PINS_10;
    cfg.gpio_mode = GPIO_MODE_INPUT;
    gpio_init(GPIOA, &cfg);

    usart_init(USART1, 115200, USART_DATA_8BITS, USART_STOP_1_BIT);
    usart_transmitter_enable(USART1, TRUE);
    usart_receiver_enable(USART1, TRUE);
    usart_enable(USART1, TRUE);

    usart1_send_str("\r\n===== IAP BOOTLOADER STARTED =====\r\n");
    usart1_send_str("AT32F403A - 256KB flash - App @ 0x08004000\r\n");
    usart1_send_str("Build: " __DATE__ " " __TIME__ "\r\n");
    usart1_send_str("Commands: LON LOFF UPDATE JUMP\r\n");

    latch_pins_init();

    uint32_t flag = get_iap_flag();
    usart1_send_str("IAP flag @ 0x08003FFC = ");
    usart1_send_hex32("", flag);

    if (flag == IAP_FLAG_UPDATE) {
        usart1_send_str("UPDATE FLAG DETECTED → Entering IAP mode\r\n");
        enter_iap_mode();
    } else {
        usart1_send_str("No update flag → normal mode (type JUMP to force application start)\r\n");
    }

    usart1_send_str("Entering normal bootloader loop\r\n");

    while (1) {
        process_power_signal();

        if (usart_flag_get(USART1, USART_RDBF_FLAG) != RESET) {
            uint8_t ch = (uint8_t)usart_data_receive(USART1);
            if (ch == '\r' || ch == '\n' || rx_index >= sizeof(rx_buffer)-1) {
                rx_buffer[rx_index] = '\0';
                usart1_send_str("RX: \"");
                usart1_send_str((char*)rx_buffer);
                usart1_send_str("\"\r\n");

                if (strncmp((char*)rx_buffer, "UPDATE", 6) == 0) {
                    usart1_send_str("UPDATE → setting flag + reset\r\n");
                    set_iap_flag(IAP_FLAG_UPDATE);
                    NVIC_SystemReset();
                }
                else if (strncmp((char*)rx_buffer, "LON", 3) == 0) {
                    usart1_send_str("LON → latches ON\r\n");
                    set_latch_pins(true);
                }
                else if (strncmp((char*)rx_buffer, "LOFF", 4) == 0) {
                    usart1_send_str("LOFF → latches OFF\r\n");
                    set_latch_pins(false);
                }
                else if (strcmp((char*)rx_buffer, "JUMP") == 0) {
                    usart1_send_str("JUMP command → forcing jump to application\r\n");
                    jump_to_app();
                    usart1_send_str("Jump returned (failed) → back to loop\r\n");
                }
                else {
                    usart1_send_str("Unknown command\r\n");
                }
                rx_index = 0;
            }
            else if (rx_index < sizeof(rx_buffer)-1) {
                rx_buffer[rx_index++] = ch;
            }
        }

        if (system_tick % 1000 == 0) {
            char buf[64];
            sprintf(buf, "Tick %lu Power:%s\r\n",
                    system_tick,
                    power_state == POWER_STATE_LATCHED_ON ? "ON" : "OFF");
            usart1_send_str(buf);
        }
    }
}

// === Jump to Application - FIXED VERSION ===
void jump_to_app(void) {
    usart1_send_str("jump_to_app() entered\r\n");
    usart1_send_str("Reading vectors from 0x08004000:\r\n");

    volatile uint32_t msp = *(uint32_t *)APP_ADDRESS;
    volatile uint32_t reset_addr = *(uint32_t *)(APP_ADDRESS + 4);

    usart1_send_str("MSP = "); usart1_send_hex32("", msp);
    usart1_send_str("Reset PC = "); usart1_send_hex32("", reset_addr);

    bool msp_ok = (msp >= 0x20000000UL) && (msp <= 0x20037FFFUL) && (msp % 8 == 0);
    bool pc_ok  = (reset_addr >= APP_ADDRESS) && (reset_addr < 0x08040000UL) && (reset_addr & 1);

    usart1_send_str("MSP valid? "); usart1_send_str(msp_ok ? "YES\r\n" : "NO\r\n");
    usart1_send_str("PC valid? ");  usart1_send_str(pc_ok  ? "YES\r\n" : "NO\r\n");

    if (!msp_ok || !pc_ok) {
        usart1_send_str("Invalid vectors → jump aborted\r\n");
        return;
    }

    usart1_send_str("Disabling SysTick...\r\n");
    SysTick->CTRL = 0;
    SysTick->VAL  = 0;
    NVIC_ClearPendingIRQ(SysTick_IRQn);

    usart1_send_str("Disabling global interrupts...\r\n");
    __disable_irq();

    usart1_send_str("Turning off USART1...\r\n");
 //   usart_transmitter_enable(USART1, FALSE);
 //   usart_receiver_enable(USART1, FALSE);
 //   usart_enable(USART1, FALSE);

    // ────────────────────────────────────────────────
    //   MOST IMPORTANT FIX: set vector table offset
    // ────────────────────────────────────────────────
    usart1_send_str("Setting VTOR = 0x08004000\r\n");
    SCB->VTOR = APP_ADDRESS;
    __DSB();    // Ensure write completes
    __ISB();    // Flush instruction pipeline

    // Extra safety: disable most clocks (app will re-enable what it needs)
    crm_periph_reset(CRM_USART1_PERIPH_CLOCK, TRUE);
    crm_periph_reset(CRM_USART1_PERIPH_CLOCK, FALSE);

    usart1_send_str("Setting MSP...\r\n");
    __set_MSP(msp);

    usart1_send_str("JUMPING to 0x"); usart1_send_hex32("", reset_addr);

    // Jump
    ((void (*)(void))reset_addr)();

    // Should never reach here
    __enable_irq();
    usart1_send_str("!!! JUMP RETURNED - impossible !!!\r\n");
}

// === IAP Mode === (unchanged - matches your current flasher protocol)
void enter_iap_mode(void) {
    usart1_send_str("===== IAP MODE =====\r\nWaiting for size(4B LE) + data + checksum(2B LE)\r\n");
    uint32_t file_size = 0;
    uint8_t tmp[4];
    for (int i = 0; i < 4; i++) {
        while (usart_flag_get(USART1, USART_RDBF_FLAG) == RESET);
        tmp[i] = usart_data_receive(USART1);
    }
    file_size = tmp[0] | (tmp[1]<<8) | (tmp[2]<<16) | (tmp[3]<<24);
    char buf[64];
    sprintf(buf, "File size: %lu bytes\r\n", file_size);
    usart1_send_str(buf);
    if (file_size == 0 || file_size > MAX_FIRMWARE_SIZE) {
        usart1_send_str("Invalid size\r\n");
        goto fail;
    }
    uint32_t received = 0;
    uint32_t addr = APP_ADDRESS;
    uint16_t csum = 0;
    flash_unlock();
    usart1_send_str("Flash unlocked\r\n");
    usart1_send_str("Erasing application area...\r\n");
    uint32_t erase = APP_ADDRESS;
    while (erase < APP_ADDRESS + file_size + 0x2000) {
        flash_sector_erase(erase);
        flash_operation_wait_for(5000);
        erase += 0x800;
    }
    usart1_send_str("Erase complete\r\n");
    while (received < file_size) {
        uint32_t chunk = (file_size - received > IAP_BUFFER_SIZE) ? IAP_BUFFER_SIZE : file_size - received;
        for (uint32_t i = 0; i < chunk; i++) {
            while (usart_flag_get(USART1, USART_RDBF_FLAG) == RESET);
            rx_buffer[i] = usart_data_receive(USART1);
            csum += rx_buffer[i];
        }
        flash_program_block(addr, rx_buffer, chunk);
        addr += chunk;
        received += chunk;
        sprintf(buf, "Received & programmed %lu / %lu\r\n", received, file_size);
        usart1_send_str(buf);
    }
    uint16_t rx_csum = 0;
    for (int i = 0; i < 2; i++) {
        while (usart_flag_get(USART1, USART_RDBF_FLAG) == RESET);
        ((uint8_t*)&rx_csum)[i] = usart_data_receive(USART1);
    }
    sprintf(buf, "Calc checksum: 0x%04X RX: 0x%04X\r\n", csum, rx_csum);
    usart1_send_str(buf);
    if (rx_csum != csum) {
        usart1_send_str("Checksum FAIL\r\n");
        goto fail_locked;
    }
    usart1_send_str("Firmware OK - sending K\r\n");
    usart1_send_byte('K');
    set_iap_flag(IAP_FLAG_NORMAL);
    flash_lock();
    usart1_send_str("Flag cleared - resetting\r\n");
    NVIC_SystemReset();
fail_locked:
    flash_lock();
fail:
    usart1_send_byte('E');
    set_iap_flag(IAP_FLAG_NORMAL);
    while (1);
}

// === Flash helpers ===
flash_status_type flash_program_block(uint32_t addr, const uint8_t *data, uint32_t len) {
    flash_status_type status;
    uint32_t words = (len + 3) / 4;
    for (uint32_t i = 0; i < words; i++) {
        uint32_t word = 0xFFFFFFFF;
        uint32_t remain = len - i * 4;
        if (remain >= 4) {
            word = ((uint32_t*)data)[i];
        } else if (remain > 0) {
            memcpy(&word, data + i * 4, remain);
        }
        status = flash_word_program(addr + i * 4, word);
        if (status != FLASH_OPERATE_DONE) return status;
        status = flash_operation_wait_for(1000);
        if (status != FLASH_OPERATE_DONE) return status;
        if (*(volatile uint32_t*)(addr + i * 4) != word) {
            usart1_send_str("!!! Verify error at ");
            usart1_send_hex32("", addr + i * 4);
            return FLASH_PROGRAM_ERROR;
        }
    }
    return FLASH_OPERATE_DONE;
}

uint32_t get_iap_flag(void) {
    return *(volatile uint32_t *)IAP_FLAG_ADDRESS;
}

flash_status_type set_iap_flag(uint32_t value) {
    flash_unlock();
    flash_status_type status = flash_word_program(IAP_FLAG_ADDRESS, value);
    if (status == FLASH_OPERATE_DONE) {
        status = flash_operation_wait_for(1000);
    }
    flash_lock();
    return status;
}

// === Peripherals & Power logic ===
void systick_init(void) {
    SysTick->LOAD = (SystemCoreClock / 1000) - 1;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}

void usart1_send_str(const char *str) {
    while (*str) {
        while (usart_flag_get(USART1, USART_TDBE_FLAG) == RESET);
        usart_data_transmit(USART1, (uint16_t)(*str++));
    }
}

void usart1_send_byte(uint8_t byte) {
    while (usart_flag_get(USART1, USART_TDBE_FLAG) == RESET);
    usart_data_transmit(USART1, byte);
}

void latch_pins_init(void) {
    gpio_init_type cfg;
    gpio_default_para_init(&cfg);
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

void set_latch_pins(bool power_on) {
    confirm_state state = power_on ? TRUE : FALSE;
    gpio_bits_write(LATCH_PIN1_PORT, LATCH_PIN1_PIN, (LATCH_PIN1_POWER_ON == power_on) ? state : !state);
    gpio_bits_write(LATCH_PIN2_PORT, LATCH_PIN2_PIN, (LATCH_PIN2_POWER_ON == power_on) ? state : !state);
    gpio_bits_write(LATCH_PIN3_PORT, LATCH_PIN3_PIN, (LATCH_PIN3_POWER_ON == power_on) ? state : !state);
    gpio_bits_write(LATCH_PIN4_PORT, LATCH_PIN4_PIN, (LATCH_PIN4_POWER_ON == power_on) ? state : !state);
    gpio_bits_write(LATCH_PIN5_PORT, LATCH_PIN5_PIN, (LATCH_PIN5_POWER_ON == power_on) ? state : !state);
    gpio_bits_write(LATCH_PIN6_PORT, LATCH_PIN6_PIN, (LATCH_PIN6_POWER_ON == power_on) ? state : !state);
}

void process_power_signal(void) {
    bool active = (gpio_input_data_bit_read(PUSHBUTTON_SIGNAL_PORT, PUSHBUTTON_SIGNAL_PIN) ==
                   (BUTTON_ACTIVE_STATE ? SET : RESET));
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
                    usart1_send_str("Timed OFF (PE7/PE1)\r\n");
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
