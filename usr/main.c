/**
 * @file main.c
 * @brief Custom IAP Bootloader for AT32F403AVCT7 - Power Control + Simple Serial IAP
 * @note Restored exact original power/latch behavior + fixed LON/LOFF
 */

#include "at32f403a_407.h"
#include "at32f403a_407_clock.h"
#include "at32f403a_407_flash.h"
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

// === Configuration =============================================================

#define APP_ADDRESS             0x08080000UL
#define IAP_FLAG_ADDRESS        0x08003FFCUL    // Last word of 16 KB bootloader
#define IAP_FLAG_UPDATE         0x5555AAAAUL
#define IAP_FLAG_NORMAL         0x00000000UL

#define IAP_BUFFER_SIZE         1024
#define MAX_FIRMWARE_SIZE       (480 * 1024UL)

// Power Button & Latch Config (exact original defines)
#define PUSHBUTTON_SIGNAL_PORT  GPIOE
#define PUSHBUTTON_SIGNAL_PIN   GPIO_PINS_4
#define BUTTON_ACTIVE_STATE     true
#define BUTTON_SHORT_PRESS_MS   1000
#define BUTTON_LONG_PRESS_MS    5000
#define BUTTON_DEBOUNCE_MS      50
#define SIGNAL_DETECT_LOW_MS    100     // not used in logic but kept for compatibility

// Latch pins (exact original)
#define LATCH_PIN1_PORT GPIOE
#define LATCH_PIN1_PIN  GPIO_PINS_3
#define LATCH_PIN1_POWER_ON  true
#define LATCH_PIN1_POWER_OFF true

#define LATCH_PIN2_PORT GPIOA
#define LATCH_PIN2_PIN  GPIO_PINS_5
#define LATCH_PIN2_POWER_ON  true
#define LATCH_PIN2_POWER_OFF true

#define LATCH_PIN3_PORT GPIOA
#define LATCH_PIN3_PIN  GPIO_PINS_6
#define LATCH_PIN3_POWER_ON  true
#define LATCH_PIN3_POWER_OFF true

#define LATCH_PIN4_PORT GPIOC
#define LATCH_PIN4_PIN  GPIO_PINS_11
#define LATCH_PIN4_POWER_ON  true
#define LATCH_PIN4_POWER_OFF true

#define LATCH_PIN5_PORT GPIOE
#define LATCH_PIN5_PIN  GPIO_PINS_7
#define LATCH_PIN5_POWER_ON  true
#define LATCH_PIN5_POWER_OFF true
#define PE7_TIMED_OFF_ENABLE    true
#define PE7_OFF_DELAY_MS        5000

#define LATCH_PIN6_PORT GPIOE
#define LATCH_PIN6_PIN  GPIO_PINS_1
#define LATCH_PIN6_POWER_ON  true
#define LATCH_PIN6_POWER_OFF true
#define PE1_TIMED_OFF_ENABLE    true
#define PE1_OFF_DELAY_MS        5000

// Power State Machine (same as original)
typedef enum {
    POWER_STATE_OFF,
    POWER_STATE_SIGNAL_DETECTED,
    POWER_STATE_LATCHED_ON,
    POWER_STATE_SIGNAL_OFF_WAIT,
    POWER_STATE_TIMED_OFF_DELAY
} PowerState_t;

// === Globals ===================================================================

static PowerState_t power_state = POWER_STATE_OFF;
static uint32_t signal_start_time = 0;
static uint32_t signal_high_duration = 0;
static bool signal_prev_state = false;
static uint32_t debounce_timer = 0;
static uint32_t timed_off_start = 0;
volatile uint32_t system_tick = 0;

static uint8_t rx_buffer[IAP_BUFFER_SIZE];
static uint32_t rx_index = 0;

// === Prototypes ================================================================

void systick_init(void);
void usart1_send_str(const char *str);
void usart1_send_byte(uint8_t byte);
void latch_pins_init(void);
void set_latch_pins(bool power_on);
void process_power_signal(void);
uint32_t get_iap_flag(void);
flash_status_type set_iap_flag(uint32_t value);
void jump_to_app(void);
flash_status_type flash_program_block(uint32_t addr, const uint8_t *data, uint32_t len);
void enter_iap_mode(void);


// === Main =====================================================================

int main(void) {
    system_clock_config();
    systick_init();

    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOE_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_USART1_PERIPH_CLOCK, TRUE);

    // USART1 GPIO
    gpio_init_type cfg;
    gpio_default_para_init(&cfg);
    cfg.gpio_pins = GPIO_PINS_9;
    cfg.gpio_mode = GPIO_MODE_MUX;
    gpio_init(GPIOA, &cfg);

    cfg.gpio_pins = GPIO_PINS_10;
    cfg.gpio_mode = GPIO_MODE_INPUT;
    cfg.gpio_pull = GPIO_PULL_UP;
    gpio_init(GPIOA, &cfg);

    usart_init(USART1, 115200, USART_DATA_8BITS, USART_STOP_1_BIT);
    usart_transmitter_enable(USART1, TRUE);
    usart_receiver_enable(USART1, TRUE);
    usart_enable(USART1, TRUE);

    usart1_send_str("\r\nCustom IAP Bootloader - Power + Latch restored\r\n");
    usart1_send_str("Commands: LON / LOFF / UPDATE\r\n");

    latch_pins_init();  // All latches OFF at start

    uint32_t flag = get_iap_flag();
    if (flag == IAP_FLAG_UPDATE) {
        usart1_send_str("IAP flag set → entering upgrade mode\r\n");
        enter_iap_mode();
    }

    while (1) {
        process_power_signal();

        // Serial command handling
        if (usart_flag_get(USART1, USART_RDBF_FLAG) != RESET) {
            uint8_t ch = (uint8_t)usart_data_receive(USART1);

            if (ch == '\r' || ch == '\n' || rx_index >= sizeof(rx_buffer)-1) {
                rx_buffer[rx_index] = '\0';

                if (strncmp((char*)rx_buffer, "UPDATE", 6) == 0) {
                    usart1_send_str("Update requested → reboot to IAP\r\n");
                    set_iap_flag(IAP_FLAG_UPDATE);
                    NVIC_SystemReset();
                }
                else if (strncmp((char*)rx_buffer, "LON", 3) == 0) {
                    set_latch_pins(true);
                    usart1_send_str("Latches ON\r\n");
                }
                else if (strncmp((char*)rx_buffer, "LOFF", 4) == 0) {
                    set_latch_pins(false);
                    usart1_send_str("Latches OFF\r\n");
                }

                rx_index = 0;
            }
            else if (rx_index < sizeof(rx_buffer)-1) {
                rx_buffer[rx_index++] = ch;
            }
        }

        // Periodic status
        if (system_tick % 2000 == 0) {
            usart1_send_str("Power: ");
            usart1_send_str(power_state == POWER_STATE_LATCHED_ON ? "ON" : "OFF");
            usart1_send_str(" Tick: ");
            char buf[16];
            sprintf(buf, "%lu\r\n", system_tick);
            usart1_send_str(buf);
        }
    }
}

// === IAP Functions (unchanged from previous working version) ==================

void enter_iap_mode(void) {
    usart1_send_str("IAP MODE - waiting for file (size 4B + data + csum 2B)\r\n");

    uint32_t file_size = 0;
    uint8_t tmp[4];

    for (int i = 0; i < 4; i++) {
        while (usart_flag_get(USART1, USART_RDBF_FLAG) == RESET);
        tmp[i] = usart_data_receive(USART1);
    }
    file_size = tmp[0] | (tmp[1]<<8) | (tmp[2]<<16) | (tmp[3]<<24);

    if (file_size == 0 || file_size > MAX_FIRMWARE_SIZE) {
        usart1_send_str("Invalid size\r\n");
        goto fail;
    }

    char msg[64];
    sprintf(msg, "Receiving %lu bytes...\r\n", file_size);
    usart1_send_str(msg);

    uint32_t received = 0;
    uint32_t flash_addr = APP_ADDRESS;
    uint16_t calc_checksum = 0;

    flash_unlock();
    flash_bank2_erase();
    if (flash_bank2_operation_wait_for(ERASE_TIMEOUT) != FLASH_OPERATE_DONE) {
        usart1_send_str("Erase failed\r\n");
        goto fail_locked;
    }

    while (received < file_size) {
        uint32_t chunk = (file_size - received > IAP_BUFFER_SIZE) ? IAP_BUFFER_SIZE : (file_size - received);

        for (uint32_t i = 0; i < chunk; i++) {
            while (usart_flag_get(USART1, USART_RDBF_FLAG) == RESET);
            rx_buffer[i] = usart_data_receive(USART1);
            calc_checksum += rx_buffer[i];
        }

        flash_status_type st = flash_program_block(flash_addr, rx_buffer, chunk);
        if (st != FLASH_OPERATE_DONE) {
            usart1_send_str("Program error\r\n");
            goto fail_locked;
        }

        flash_addr += chunk;
        received += chunk;

        if ((received % (file_size / 10UL + 1)) < chunk) {
            sprintf(msg, "%lu%%\r\n", (received * 100UL) / file_size);
            usart1_send_str(msg);
        }
    }

    uint16_t rx_checksum = 0;
    for (int i = 0; i < 2; i++) {
        while (usart_flag_get(USART1, USART_RDBF_FLAG) == RESET);
        ((uint8_t*)&rx_checksum)[i] = usart_data_receive(USART1);
    }

    if (rx_checksum != calc_checksum) {
        usart1_send_str("Checksum error\r\n");
        goto fail_locked;
    }

    usart1_send_str("OK - firmware received\r\n");
    usart1_send_byte('K');

    set_iap_flag(IAP_FLAG_NORMAL);
    flash_lock();
    NVIC_SystemReset();

fail_locked:
    flash_lock();
fail:
    usart1_send_byte('E');
    set_iap_flag(IAP_FLAG_NORMAL);
    while (1);
}

flash_status_type flash_program_block(uint32_t addr, const uint8_t *data, uint32_t len) {
    flash_status_type status;
    uint32_t words = (len + 3) / 4;

    for (uint32_t i = 0; i < words; i++) {
        uint32_t word = 0xFFFFFFFF;
        uint32_t remain = len - i*4;
        if (remain >= 4) {
            word = ((uint32_t*)data)[i];
        } else if (remain > 0) {
            memcpy(&word, data + i*4, remain);
        }

        status = flash_word_program(addr + i*4, word);
        if (status != FLASH_OPERATE_DONE) return status;
        status = flash_operation_wait_for(PROGRAMMING_TIMEOUT);
        if (status != FLASH_OPERATE_DONE) return status;

        if (*(volatile uint32_t*)(addr + i*4) != word) {
            return FLASH_PROGRAM_ERROR;
        }
    }
    return FLASH_OPERATE_DONE;
}

uint32_t get_iap_flag(void) {
    return *(volatile uint32_t *)IAP_FLAG_ADDRESS;
}

flash_status_type set_iap_flag(uint32_t value) {
    flash_status_type status;
    flash_unlock();
    status = flash_word_program(IAP_FLAG_ADDRESS, value);
    if (status == FLASH_OPERATE_DONE) {
        status = flash_operation_wait_for(PROGRAMMING_TIMEOUT);
    }
    flash_lock();
    return status;
}

void jump_to_app(void) {
    nvic_vector_table_set(NVIC_VECTTAB_FLASH, 0x80000);
    uint32_t sp = *(uint32_t *)APP_ADDRESS;
    uint32_t pc = *(uint32_t *)(APP_ADDRESS + 4);
    if ((sp & 0x2FFE0000) == 0x20000000) {
        __set_MSP(sp);
        ((void(*)(void))pc)();
    }
}

// === Power & Latch functions – restored to original behavior ==================

void systick_init(void) {
    SysTick->LOAD = (SystemCoreClock / 1000) - 1;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

void usart1_send_str(const char *str) {
    while (*str) {
        while (usart_flag_get(USART1, USART_TDBE_FLAG) == RESET);
        usart_data_transmit(USART1, *str++);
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

    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOE_PERIPH_CLOCK, TRUE);

    #define INIT_LATCH(p, pin, onv, offv) \
        cfg.gpio_pins = pin; \
        gpio_init(p, &cfg); \
        gpio_bits_write(p, pin, offv ? FALSE : TRUE)

    INIT_LATCH(LATCH_PIN1_PORT, LATCH_PIN1_PIN, LATCH_PIN1_POWER_ON, LATCH_PIN1_POWER_OFF);
    INIT_LATCH(LATCH_PIN2_PORT, LATCH_PIN2_PIN, LATCH_PIN2_POWER_ON, LATCH_PIN2_POWER_OFF);
    INIT_LATCH(LATCH_PIN3_PORT, LATCH_PIN3_PIN, LATCH_PIN3_POWER_ON, LATCH_PIN3_POWER_OFF);
    INIT_LATCH(LATCH_PIN4_PORT, LATCH_PIN4_PIN, LATCH_PIN4_POWER_ON, LATCH_PIN4_POWER_OFF);
    INIT_LATCH(LATCH_PIN5_PORT, LATCH_PIN5_PIN, LATCH_PIN5_POWER_ON, LATCH_PIN5_POWER_OFF);
    INIT_LATCH(LATCH_PIN6_PORT, LATCH_PIN6_PIN, LATCH_PIN6_POWER_ON, LATCH_PIN6_POWER_OFF);
}

void set_latch_pins(bool power_on) {
    confirm_state s = power_on ? TRUE : FALSE;

    gpio_bits_write(LATCH_PIN1_PORT, LATCH_PIN1_PIN, (LATCH_PIN1_POWER_ON == power_on) ? s : !s);
    gpio_bits_write(LATCH_PIN2_PORT, LATCH_PIN2_PIN, (LATCH_PIN2_POWER_ON == power_on) ? s : !s);
    gpio_bits_write(LATCH_PIN3_PORT, LATCH_PIN3_PIN, (LATCH_PIN3_POWER_ON == power_on) ? s : !s);
    gpio_bits_write(LATCH_PIN4_PORT, LATCH_PIN4_PIN, (LATCH_PIN4_POWER_ON == power_on) ? s : !s);
    gpio_bits_write(LATCH_PIN5_PORT, LATCH_PIN5_PIN, (LATCH_PIN5_POWER_ON == power_on) ? s : !s);
    gpio_bits_write(LATCH_PIN6_PORT, LATCH_PIN6_PIN, (LATCH_PIN6_POWER_ON == power_on) ? s : !s);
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
                    timed_off_start = system_tick;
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
            if ((PE7_TIMED_OFF_ENABLE || PE1_TIMED_OFF_ENABLE) &&
                timed_off_start != 0 &&
                (system_tick - timed_off_start >= PE7_OFF_DELAY_MS)) {

                if (PE7_TIMED_OFF_ENABLE) {
                    gpio_bits_write(LATCH_PIN5_PORT, LATCH_PIN5_PIN, LATCH_PIN5_POWER_OFF ? FALSE : TRUE);
                }
                if (PE1_TIMED_OFF_ENABLE) {
                    gpio_bits_write(LATCH_PIN6_PORT, LATCH_PIN6_PIN, LATCH_PIN6_POWER_OFF ? FALSE : TRUE);
                }
                power_state = POWER_STATE_TIMED_OFF_DELAY;
                usart1_send_str("Timed OFF activated (PE7/PE1)\r\n");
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
