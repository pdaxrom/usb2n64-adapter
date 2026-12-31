/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2019 Ha Thach (tinyusb.org)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 */

#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/critical_section.h"
#include "pico/bootrom.h"
#include "hardware/clocks.h"
#include "hardware/watchdog.h"
#include "hardware/structs/iobank0.h"
#include "hardware/structs/ioqspi.h"
#include "hardware/structs/sio.h"
#include "hardware/irq.h"
#include "hardware/structs/systick.h"
#include "hardware/pio.h"
#include "hardware/flash.h"
#include "hardware/dma.h"

#include "bsp/board.h"
#include "tusb.h"

#include "n64send.pio.h"
#include "input_state.h"
#include "ota.h"

#define USE_GPIO_IRQ

#define N64_DIO_PIN             14
#define N64_SYS_CLK_KHZ         200000UL
#define TICKS_1US               (N64_SYS_CLK_KHZ / 1000UL)

#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES   (2 * 1024 * 1024)
#endif

#define FLASH_TARGET_SIZE       (32 * 1024)
#define FLASH_TARGET_OFFSET     (PICO_FLASH_SIZE_BYTES - FLASH_TARGET_SIZE)

_Static_assert(OTA_STAGING_OFFSET + OTA_MAX_IMAGE_SIZE <= FLASH_TARGET_OFFSET,
               "OTA staging overlaps memory pak");

#define N64SEND_DATA(d0, d1, b) \
    ((((uint32_t)((b) - 1u)) << 16) | (((uint32_t)(d0) & 0xFFu) << 8) | ((uint32_t)(d1) & 0xFFu))

enum {
    USB_UNKNOWN = 0,
    USB_XPAD,
    USB_HID_GAMEPAD,
    USB_MOUSE,
    USB_KEYBOARD
};

const uint8_t *flash_target_contents = (const uint8_t *) (XIP_BASE + FLASH_TARGET_OFFSET);

static critical_section_t input_lock;

static uint8_t _dev_addr = 0;

static volatile uint8_t input_device = USB_UNKNOWN;

static uint16_t m_vid = 0;
static uint16_t m_pid = 0;

static volatile bool rumble_desired = false;
static bool rumble_applied = false;
static bool prev_xlogo = false;

static volatile uint8_t buttons[2] = { 0, 0 };
static volatile uint8_t sticks[2] = { 0, 0 };
static volatile int16_t mouse_dx = 0;
static volatile int16_t mouse_dy = 0;

static volatile uint16_t randnet_keys[3];
static volatile bool     randnet_error = false;
static volatile bool     randnet_home = false;
static volatile uint8_t  randnet_led_status = 0;

static volatile bool    use_rumble_pack = false;
static volatile bool    composite_kbd_mouse = false;
static volatile uint8_t memory_pak_dirty_sectors = 0;

static uint8_t data_block[32];
static uint8_t memory_pak[32768];
static uint8_t ota_tx_buf[OTA_MAX_TX_LEN];
static uint8_t ota_rx_buf[OTA_MAX_RX_LEN];
static uint32_t ota_saved_ints = 0;

static PIO pio;
static uint sm;
static uint pio_offset;

static uint32_t pio_dma_chan;

// 16 words (data) + 1 word (crc) + 1 word (stop)
static uint32_t dma_buffer[18] __attribute__((aligned (16)));

//--------------------------------------------------------------------+
// INPUT STATE MANAGEMENT
//--------------------------------------------------------------------+

static int8_t analog_value(int16_t val)
{
    int32_t scaled = val / 0x190;

    if (scaled < 10 && scaled > -10) return 0;

    if (scaled >  0x50) scaled =  0x50;
    if (scaled < -0x50) scaled = -0x50;

    return (int8_t)scaled;
}

void update_gamepad(const xpad_controller_t *info)
{
    if (info == NULL) {
        return;
    }

    uint8_t b = 0;
    uint8_t b1 = 0;

    if (info->buttons & XPAD_HAT_UP)    b |= 0x08; // D-U    D-UP
    if (info->buttons & XPAD_HAT_DOWN)  b |= 0x04; // D-D    D-D
    if (info->buttons & XPAD_HAT_LEFT)  b |= 0x02; // D-L    D-L
    if (info->buttons & XPAD_HAT_RIGHT) b |= 0x01; // D-R    D-R

    if (analog_value(info->ry) > 40)    b1 |= 0x08; // RS-U  C-U
    if (analog_value(info->ry) < -40)   b1 |= 0x04; // RS-D  C-D
    if (analog_value(info->rx) < -40)   b1 |= 0x02; // RS-L  C-L
    if (analog_value(info->rx) > 40)    b1 |= 0x01; // RS-R  C-R

    if (info->buttons & XPAD_PAD_A)     b |= 0x80; // A      A
    if (info->buttons & XPAD_PAD_B)     b |= 0x40; // B      B
    if (info->lt > 512)                 b |= 0x20; // LT     Z
    if (info->rt > 512)                 b |= 0x20; // RT     Z
    if (info->buttons & XPAD_START)     b |= 0x10; // START  START

    if (info->buttons & XPAD_PAD_LB)    b1 |= 0x20; // LB     L
    if (info->buttons & XPAD_PAD_RB)    b1 |= 0x10; // RB     R

    uint8_t const lx = (uint8_t)analog_value(info->lx);
    uint8_t const ly = (uint8_t)analog_value(info->ly);
    bool const xlogo = (info->buttons & XPAD_XLOGO) != 0;

    critical_section_enter_blocking(&input_lock);
    buttons[0] = b;
    buttons[1] = b1;
    sticks[0] = lx;
    sticks[1] = ly;
    if (xlogo && !prev_xlogo) {
        use_rumble_pack = !use_rumble_pack;
        if (!use_rumble_pack) {
            rumble_desired = false;
        }
    }
    prev_xlogo = xlogo;
    critical_section_exit(&input_lock);
}

void tuh_xpad_mount_cb(uint8_t dev_addr)
{
    _dev_addr = dev_addr;

    tuh_vid_pid_get(dev_addr, &m_vid, &m_pid);

    printf("A xpad device %04X:%04X with address %d is mounted\r\n", m_vid, m_pid, dev_addr);

    critical_section_enter_blocking(&input_lock);
    prev_xlogo = false;
    rumble_desired = false;
    composite_kbd_mouse = false;
    input_device = USB_XPAD;
    critical_section_exit(&input_lock);

    rumble_applied = false;
}

void tuh_xpad_umount_cb(uint8_t dev_addr)
{
    printf("A xpad device with address %d is unmounted\r\n", dev_addr);

    if (dev_addr == _dev_addr) {
        _dev_addr = 0;
        rumble_applied = false;
        disable_input_device();
    }
}

void tuh_xpad_read_cb(uint8_t dev_addr, uint8_t *report, xpad_controller_t *info)
{
    (void) dev_addr;
    (void) report;

    update_gamepad(info);
}

static void xpad_task(void)
{
    critical_section_enter_blocking(&input_lock);
    bool const desired = rumble_desired;
    uint8_t const dev = input_device;
    critical_section_exit(&input_lock);

    if (desired != rumble_applied) {
        if (dev == USB_XPAD && _dev_addr != 0) {
            if (tuh_xpad_vibro(_dev_addr, desired)) {
                rumble_applied = desired;
            }
        } else {
            rumble_applied = desired;
        }
    }
}

static bool __no_inline_not_in_flash_func(get_bootsel_button)(void)
{
    const uint CS_PIN_INDEX = 1u;

    uint32_t const flags = save_and_disable_interrupts();

    hw_write_masked(&ioqspi_hw->io[CS_PIN_INDEX].ctrl,
                    GPIO_OVERRIDE_LOW << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB,
                    IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS);

    for (volatile int i = 0; i < 1000; ++i) {
        tight_loop_contents();
    }

    bool const button_state = !(sio_hw->gpio_hi_in & (1u << CS_PIN_INDEX));

    hw_write_masked(&ioqspi_hw->io[CS_PIN_INDEX].ctrl,
                    GPIO_OVERRIDE_NORMAL << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB,
                    IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS);

    restore_interrupts(flags);

    return button_state;
}

static void bootsel_button_task(void)
{
    static uint32_t last_poll_ms = 0;
    static bool last_raw = false;
    static bool debounced = false;

    if (ota_is_active()) {
        return;
    }

    uint32_t const now = board_millis();
    if (now - last_poll_ms < 20u) {
        return;
    }
    last_poll_ms = now;

    bool const raw = get_bootsel_button();
    if (raw != last_raw) {
        last_raw = raw;
        return;
    }

    if (raw == debounced) {
        return;
    }
    debounced = raw;

    if (!debounced) {
        return;
    }

    uint8_t new_dev = USB_UNKNOWN;
    bool new_rumble = false;
    bool toggled_composite = false;
    bool toggled_rumble = false;

    critical_section_enter_blocking(&input_lock);
    if (composite_kbd_mouse) {
        new_dev = (input_device == USB_KEYBOARD) ? USB_MOUSE : USB_KEYBOARD;
        input_device = new_dev;
        buttons[0] = 0;
        buttons[1] = 0;
        sticks[0] = 0;
        sticks[1] = 0;
        mouse_dx = 0;
        mouse_dy = 0;
        randnet_keys[0] = 0;
        randnet_keys[1] = 0;
        randnet_keys[2] = 0;
        randnet_error = false;
        randnet_home = false;
        toggled_composite = true;
    } else if (input_device == USB_XPAD || input_device == USB_HID_GAMEPAD) {
        use_rumble_pack = !use_rumble_pack;
        if (!use_rumble_pack) {
            rumble_desired = false;
        }
        new_rumble = use_rumble_pack;
        toggled_rumble = true;
    }
    critical_section_exit(&input_lock);

    if (toggled_composite) {
        printf("Composite mode switched to: %s\n", (new_dev == USB_MOUSE) ? "Mouse" : "Keyboard");
    } else if (toggled_rumble) {
        printf("Pak mode switched to: %s\n", new_rumble ? "Rumble Pak" : "Memory Pak");
    }
}

static void led_blinking_task(void)
{
    bool const fast = (composite_kbd_mouse && input_device == USB_MOUSE) ||
                      (!composite_kbd_mouse && use_rumble_pack);
    const uint32_t interval_ms = fast ? 500u : 1000u;
    static uint32_t start_ms = 0;
    static bool led_state = false;

    if (board_millis() - start_ms < interval_ms) return;
    start_ms += interval_ms;

    board_led_write(led_state);
    led_state = !led_state;
}

void usb_host_process(void)
{
    multicore_lockout_victim_init();
    tusb_init();

    while (1) {
        tuh_task();

        bootsel_button_task();
        led_blinking_task();

#if CFG_TUH_XPAD
        xpad_task();
#endif

#if CFG_TUH_HID
        hid_app_task();
#endif
    }
}

void set_hid_capabilities(bool has_kbd, bool has_mouse, bool has_gamepad)
{
    bool changed = false;
    bool is_composite = false;
    uint8_t active_dev = USB_UNKNOWN;

    critical_section_enter_blocking(&input_lock);
    if (input_device == USB_XPAD && !has_kbd && !has_mouse && !has_gamepad) {
        critical_section_exit(&input_lock);
        return;
    }

    is_composite = (has_kbd && has_mouse);
    composite_kbd_mouse = is_composite;

    uint8_t next_dev = USB_UNKNOWN;
    if (has_gamepad) {
        next_dev = USB_HID_GAMEPAD;
    } else if (is_composite) {
        if (input_device == USB_KEYBOARD || input_device == USB_MOUSE) {
            next_dev = input_device;
        } else {
            next_dev = USB_KEYBOARD;
        }
    } else if (has_kbd) {
        next_dev = USB_KEYBOARD;
    } else if (has_mouse) {
        next_dev = USB_MOUSE;
    }

    if (next_dev != input_device) {
        buttons[0] = 0;
        buttons[1] = 0;
        sticks[0] = 0;
        sticks[1] = 0;
        mouse_dx = 0;
        mouse_dy = 0;
        randnet_keys[0] = 0;
        randnet_keys[1] = 0;
        randnet_keys[2] = 0;
        randnet_error = false;
        randnet_home = false;
        prev_xlogo = false;
        rumble_desired = false;
        input_device = next_dev;
        changed = true;
    }
    active_dev = input_device;
    critical_section_exit(&input_lock);

    if (changed) {
        if (is_composite) {
            printf("HID mode: Composite Keyboard+Mouse (active: %s)\n",
                   (active_dev == USB_MOUSE) ? "Mouse" : "Keyboard");
        } else if (active_dev == USB_HID_GAMEPAD) {
            printf("HID mode: Gamepad\n");
        } else if (active_dev == USB_KEYBOARD) {
            printf("HID mode: Keyboard\n");
        } else if (active_dev == USB_MOUSE) {
            printf("HID mode: Mouse\n");
        } else {
            printf("HID mode: None\n");
        }
    }
}

void disable_input_device(void)
{
    critical_section_enter_blocking(&input_lock);
    input_device = USB_UNKNOWN;
    composite_kbd_mouse = false;
    buttons[0] = 0;
    buttons[1] = 0;
    sticks[0] = 0;
    sticks[1] = 0;
    mouse_dx = 0;
    mouse_dy = 0;
    randnet_keys[0] = 0;
    randnet_keys[1] = 0;
    randnet_keys[2] = 0;
    randnet_error = false;
    randnet_home = false;
    prev_xlogo = false;
    rumble_desired = false;
    critical_section_exit(&input_lock);
}

void update_keys(const uint16_t keys[3], bool error, bool home)
{
    critical_section_enter_blocking(&input_lock);
    randnet_keys[0] = keys[0];
    randnet_keys[1] = keys[1];
    randnet_keys[2] = keys[2];
    randnet_error = error;
    randnet_home = home;
    critical_section_exit(&input_lock);
}

void update_mouse(uint8_t butts, int8_t x, int8_t y, int8_t wheel, int8_t acpan)
{
    uint8_t b = 0;
    uint8_t b1 = 0;

    if (butts & MOUSE_BUTTON_LEFT)   b |= 0x80; // MOUSE LB  A
    if (butts & MOUSE_BUTTON_RIGHT)  b |= 0x40; // MOUSE RB  B
    if (butts & MOUSE_BUTTON_MIDDLE) b |= 0x10; // MOUSE MB  START
    if (wheel > 0) b1 |= 0x08;                  // MOUSE W-U C-U
    if (wheel < 0) b1 |= 0x04;                  // MOUSE W-D C-D
    if (acpan > 0) b1 |= 0x02;                  // MOUSE W-L C-L
    if (acpan < 0) b1 |= 0x01;                  // MOUSE W-R C-R

    critical_section_enter_blocking(&input_lock);
    buttons[0] = b;
    buttons[1] = b1;
    int32_t dx = (int32_t)mouse_dx + (int32_t)x;
    int32_t dy = (int32_t)mouse_dy - (int32_t)y;
    if (dx >  127) dx =  127;
    if (dx < -127) dx = -127;
    if (dy >  127) dy =  127;
    if (dy < -127) dy = -127;
    mouse_dx = (int16_t)dx;
    mouse_dy = (int16_t)dy;
    critical_section_exit(&input_lock);
}

//--------------------------------------------------------------------+
// N64 JOYBUS PROTOCOL (CORE 0)
//--------------------------------------------------------------------+

static uint16_t __not_in_flash_func(calc_address_crc)(uint16_t address)
{
    static const uint16_t xor_table[16] = {
        0x0, 0x0, 0x0, 0x0, 0x0, 0x15, 0x1F, 0x0B,
        0x16, 0x19, 0x07, 0x0E, 0x1C, 0x0D, 0x1A, 0x01
    };
    uint16_t crc = 0;

    address &= ~0x1Fu;

    for (int i = 15; i >= 5; i--) {
        if ((address >> i) & 0x1u) {
            crc ^= xor_table[i];
        }
    }

    crc &= 0x1Fu;

    return address | crc;
}

static uint8_t __not_in_flash_func(calc_data_crc)(const uint8_t *data)
{
    uint8_t ret = 0;

    for (int i = 0; i <= 32; i++) {
        for (int j = 7; j >= 0; j--) {
            uint8_t tmp = (ret & 0x80u) ? 0x85u : 0x00u;

            ret <<= 1;

            if (i < 32) {
                if (data[i] & (0x01u << j)) {
                    ret |= 0x01u;
                }
            }
            ret ^= tmp;
        }
    }

    return ret;
}

static inline void __not_in_flash_func(wait_ticks)(uint32_t count)
{
    uint32_t const start = systick_hw->cvr;
    while (((start - systick_hw->cvr) & 0xFFFFFFu) < count) {
    }
}

static inline bool __not_in_flash_func(wait_next_bit)(void)
{
    int timeout = 300;
    while (!gpio_get(N64_DIO_PIN)) {
        if (--timeout <= 0) {
            return false;
        }
    }

    timeout = 300;
    while (gpio_get(N64_DIO_PIN)) {
        if (--timeout <= 0) {
            return false;
        }
    }

    return true;
}

static inline void __not_in_flash_func(pio_dma_send)(uint32_t word_count)
{
    pio_sm_exec(pio, sm, pio_encode_jmp(pio_offset + n64send_dma_offset_loop));
    dma_channel_transfer_from_buffer_now(pio_dma_chan, dma_buffer, word_count);
    dma_channel_wait_for_finish_blocking(pio_dma_chan);
    while (pio_sm_get_pc(pio, sm) != (pio_offset + n64send_dma_offset_stop)) {
    }
}

static inline void __not_in_flash_func(pio_dma_send_bytes)(const uint8_t *buf, uint8_t len)
{
    if (len == 0u || len > 32u) {
        return;
    }
    uint32_t word_idx = 0u;
    uint8_t i = 0u;
    while ((uint8_t)(i + 1u) < len) {
        dma_buffer[word_idx++] = N64SEND_DATA(buf[i], buf[i + 1u], 16);
        i = (uint8_t)(i + 2u);
    }
    if (i < len) {
        dma_buffer[word_idx++] = N64SEND_DATA(buf[i], 0x00, 8);
    }
    dma_buffer[word_idx++] = 0;
    pio_dma_send(word_idx);
}

static bool __not_in_flash_func(read_raw_bytes)(uint8_t *buf, uint8_t count)
{
    for (uint8_t byte_idx = 0u; byte_idx < count; byte_idx++) {
        uint8_t byte = 0u;
        for (uint8_t bit = 0u; bit < 8u; bit++) {
            wait_ticks(TICKS_1US * 2);
            byte = (uint8_t)((byte << 1) | (gpio_get(N64_DIO_PIN) ? 1u : 0u));
            if (!wait_next_bit()) {
                return false;
            }
        }
        buf[byte_idx] = byte;
    }
    return true;
}

static int __not_in_flash_func(read_data_block)(uint8_t *block)
{
    uint8_t byte = 0;
    int bits_read = 0;
    int bytes_read = 0;

    while (1) {
        wait_ticks(TICKS_1US * 2);
        byte <<= 1;
        byte |= (gpio_get(N64_DIO_PIN) ? 1u : 0u);

        bits_read++;

        if (bits_read == 8) {
            block[bytes_read++] = byte;
            byte = 0;
            bits_read = 0;
            if (bytes_read == 32) {
                uint8_t const crc = calc_data_crc(block);

                dma_buffer[0] = N64SEND_DATA(crc, 0x00, 8);
                dma_buffer[1] = 0;
                pio_dma_send(2);

                return bytes_read;
            }
        }

        if (!wait_next_bit()) {
            return -3;
        }
    }
}

static void __not_in_flash_func(write_data_block)(const uint8_t *block)
{
    uint8_t const crc = calc_data_crc(block);

    for (int i = 0; i < 32; i += 2) {
        dma_buffer[i >> 1] = N64SEND_DATA(block[i + 0], block[i + 1], 16);
    }
    dma_buffer[16] = N64SEND_DATA(crc, 0x00, 8);
    dma_buffer[17] = 0;

    pio_dma_send(18);
}

static uint32_t __not_in_flash_func(read_command)(void)
{
    int bits_read = 0;
    uint32_t command = 0;

    while (1) {
        wait_ticks(TICKS_1US * 2);
        command <<= 1;
        command |= (gpio_get(N64_DIO_PIN) ? 1u : 0u);

        bits_read++;

        if (bits_read == 8) {
            uint8_t const extra = ota_cmd_extra_tx_bytes((uint8_t)command);
            if (extra > 0u) {
                if (!wait_next_bit()) {
                    return (uint32_t)-1;
                }
                if (!read_raw_bytes(ota_tx_buf + 1, extra)) {
                    return (uint32_t)-3;
                }
                ota_tx_buf[0] = (uint8_t)command;
                wait_ticks(TICKS_1US * 3); // skip console stop bit
                uint8_t const rx_len = ota_handle_command(ota_tx_buf, (uint8_t)(1u + extra), ota_rx_buf);
                if (rx_len > 0u) {
                    pio_dma_send_bytes(ota_rx_buf, rx_len);
                }
                return command;
            }
        }

        if (bits_read == 9) {
            uint32_t const cmd8 = command >> 1;
            if (cmd8 != 0x02u && cmd8 != 0x03u && cmd8 != 0x13u) {
                command = cmd8;

                wait_ticks(TICKS_1US * 4);

                if (command == 0x00u || command == 0xFFu) {
                    critical_section_enter_blocking(&input_lock);
                    uint8_t const dev = input_device;
                    critical_section_exit(&input_lock);

                    if (dev == USB_MOUSE) {
                        dma_buffer[0] = N64SEND_DATA(0x02, 0x00, 16);
                        dma_buffer[1] = N64SEND_DATA(0x01, 0x00, 8);
                    } else if (dev == USB_KEYBOARD) {
                        dma_buffer[0] = N64SEND_DATA(0x00, 0x02, 16);
                        dma_buffer[1] = N64SEND_DATA(0x01, 0x00, 8);
                    } else {
                        dma_buffer[0] = N64SEND_DATA(0x05, 0x00, 16);
                        dma_buffer[1] = N64SEND_DATA(0x01, 0x00, 8);
                    }
                    dma_buffer[2] = 0;
                    pio_dma_send(3);
                } else if (command == 0x01u) {
                    critical_section_enter_blocking(&input_lock);
                    uint8_t const dev = input_device;
                    uint8_t const b0  = buttons[0];
                    uint8_t const b1  = buttons[1];
                    uint8_t       s0  = sticks[0];
                    uint8_t       s1  = sticks[1];
                    if (dev == USB_MOUSE) {
                        s0 = (uint8_t)(int8_t)mouse_dx;
                        s1 = (uint8_t)(int8_t)mouse_dy;
                        mouse_dx = 0;
                        mouse_dy = 0;
                    }
                    critical_section_exit(&input_lock);

                    if (dev != USB_KEYBOARD) {
                        dma_buffer[0] = N64SEND_DATA(b0, b1, 16);
                        dma_buffer[1] = N64SEND_DATA(s0, s1, 16);
                        dma_buffer[2] = 0;
                        pio_dma_send(3);
                    }
                } else if (command == OTA_CMD_GET_INFO || command == OTA_CMD_STATUS) {
                    ota_tx_buf[0] = (uint8_t)command;
                    uint8_t const rx_len = ota_handle_command(ota_tx_buf, 1u, ota_rx_buf);
                    if (rx_len > 0u) {
                        pio_dma_send_bytes(ota_rx_buf, rx_len);
                    }
                }

                return command;
            }
        }

        if (!wait_next_bit()) {
            return (uint32_t)-1;
        }

        // command 0x02 / 0x03 + address 2 bytes
        if (bits_read == 24) {
            uint16_t const raw_addr = (uint16_t)(command & 0xFFFFu);
            uint32_t const addr = command & 0xFFE0u;

            if ((command >> 16) == 0x03u) {
                if (read_data_block(data_block) != 32) {
                    return (uint32_t)-2;
                }

                if (calc_address_crc(raw_addr) != raw_addr) {
                    return (uint32_t)-4;
                }

                if (addr < 0x8000u) {
                    memmove(&memory_pak[addr], data_block, 32);
                    memory_pak_dirty_sectors |= (uint8_t)(1u << (addr >> 12));
                } else if (use_rumble_pack && addr == 0xC000u) {
                    critical_section_enter_blocking(&input_lock);
                    rumble_desired = (data_block[0] != 0x00);
                    critical_section_exit(&input_lock);
                }
            } else if ((command >> 16) == 0x02u) {
                if (calc_address_crc(raw_addr) != raw_addr) {
                    return (uint32_t)-4;
                }

                wait_ticks(TICKS_1US * 3); // skip console stop bit

                if (addr < 0x8000u) {
                    memmove(data_block, &memory_pak[addr], 32);
                } else if (use_rumble_pack && addr == 0x8000u) {
                    memset(data_block, 0x80, 32);
                } else {
                    memset(data_block, 0x00, 32);
                }
                write_data_block(data_block);
            }
            return command;
        } else if (bits_read == 16) {
            if ((command >> 8) == 0x13u) {
                wait_ticks(TICKS_1US * 3); // skip console stop bit

                randnet_led_status = (uint8_t)(command & 0xFFu);

                critical_section_enter_blocking(&input_lock);
                uint8_t const dev  = input_device;
                uint16_t const k0  = randnet_keys[0];
                uint16_t const k1  = randnet_keys[1];
                uint16_t const k2  = randnet_keys[2];
                bool const err     = randnet_error;
                bool const home    = randnet_home;
                critical_section_exit(&input_lock);

                if (dev == USB_KEYBOARD) {
                    uint8_t const status_byte = (uint8_t)((err ? 0x10u : 0x00u) | (home ? 0x01u : 0x00u));

                    dma_buffer[0] = N64SEND_DATA((uint8_t)(k0 >> 8), (uint8_t)(k0 & 0xFFu), 16);
                    dma_buffer[1] = N64SEND_DATA((uint8_t)(k1 >> 8), (uint8_t)(k1 & 0xFFu), 16);
                    dma_buffer[2] = N64SEND_DATA((uint8_t)(k2 >> 8), (uint8_t)(k2 & 0xFFu), 16);
                    dma_buffer[3] = N64SEND_DATA(status_byte, 0, 8);
                    dma_buffer[4] = 0;

                    pio_dma_send(5);
                }
                return command;
            }
        }
    }
}

static void __not_in_flash_func(gpio_irq_handler)(void)
{
    io_irq_ctrl_hw_t *irq_ctrl_base = get_core_num() ?
                                           &iobank0_hw->proc1_irq_ctrl : &iobank0_hw->proc0_irq_ctrl;

    uint const gpio = N64_DIO_PIN;
    io_ro_32 *status_reg = &irq_ctrl_base->ints[gpio / 8];
    uint const events = (*status_reg >> (4u * (gpio % 8))) & 0xFu;

    if (events & GPIO_IRQ_EDGE_FALL) {
        (void)read_command();
    }

    if (events != 0) {
        gpio_acknowledge_irq(gpio, events);
    }
}

static void __not_in_flash_func(save_dirty_memory_pak)(void)
{
    uint8_t const dirty = memory_pak_dirty_sectors;
    if (dirty == 0u) {
        return;
    }

    printf("Save memory pak (sectors 0x%02X)... ", dirty);

    multicore_lockout_start_blocking();
    uint32_t const ints = save_and_disable_interrupts();

    for (uint8_t sec = 0; sec < (FLASH_TARGET_SIZE / FLASH_SECTOR_SIZE); sec++) {
        if (dirty & (1u << sec)) {
            uint32_t const offset = FLASH_TARGET_OFFSET + (uint32_t)sec * FLASH_SECTOR_SIZE;
            flash_range_erase(offset, FLASH_SECTOR_SIZE);
            flash_range_program(offset, &memory_pak[sec * FLASH_SECTOR_SIZE], FLASH_SECTOR_SIZE);
        }
    }

    memory_pak_dirty_sectors &= (uint8_t)~dirty;

    restore_interrupts(ints);
    multicore_lockout_end_blocking();
    printf("done\n");
}

static const uint8_t *__not_in_flash_func(hal_flash_read_ptr)(uint32_t flash_offset)
{
    return (const uint8_t *)(XIP_BASE + flash_offset);
}

static void __not_in_flash_func(hal_flash_erase_sector)(uint32_t flash_offset)
{
    flash_range_erase(flash_offset, FLASH_SECTOR_SIZE);
}

static void __not_in_flash_func(hal_flash_program_sector)(uint32_t flash_offset, const uint8_t *ram_buf)
{
    flash_range_program(flash_offset, ram_buf, FLASH_SECTOR_SIZE);
}

static void __not_in_flash_func(hal_lock_begin)(void)
{
    multicore_lockout_start_blocking();
    ota_saved_ints = save_and_disable_interrupts();
}

static void __not_in_flash_func(hal_lock_end)(void)
{
    restore_interrupts(ota_saved_ints);
    multicore_lockout_end_blocking();
}

static void __not_in_flash_func(hal_pre_reboot_hook)(void)
{
    sleep_ms(10);
    save_dirty_memory_pak();
}

static void __not_in_flash_func(hal_reboot_app)(void)
{
    watchdog_reboot(0, 0, 0);
    while (1) {
        tight_loop_contents();
    }
}

static void __not_in_flash_func(hal_reboot_bootsel)(void)
{
    reset_usb_boot(0, 0);
}

static bool __not_in_flash_func(hal_is_mempack_dirty)(void)
{
    return memory_pak_dirty_sectors != 0u;
}

static const ota_hal_t rp2040_ota_hal = {
    .flash_read_ptr       = hal_flash_read_ptr,
    .flash_erase_sector   = hal_flash_erase_sector,
    .flash_program_sector = hal_flash_program_sector,
    .lock_begin           = hal_lock_begin,
    .lock_end             = hal_lock_end,
    .pre_reboot_hook      = hal_pre_reboot_hook,
    .reboot_app           = hal_reboot_app,
    .reboot_bootsel       = hal_reboot_bootsel,
    .is_mempack_dirty     = hal_is_mempack_dirty,
};

static void __not_in_flash_func(main_loop)(void)
{
    while (1) {
#ifdef USE_GPIO_IRQ
        __wfi();
#else
        while (!gpio_get(N64_DIO_PIN)) {
        }

        while (gpio_get(N64_DIO_PIN)) {
        }

        (void)read_command();
#endif
        ota_poll();

        if (!ota_is_active() && memory_pak_dirty_sectors != 0 && !gpio_get(N64_DIO_PIN)) {
            uint64_t const t_start = time_us_64();
            bool stayed_low = true;

            while ((time_us_64() - t_start) < 100000ULL) {
                if (gpio_get(N64_DIO_PIN)) {
                    stayed_low = false;
                    break;
                }
            }

            if (stayed_low) {
                save_dirty_memory_pak();
            }
        }
    }
}

int main(void)
{
    set_sys_clock_khz(N64_SYS_CLK_KHZ, true);

    systick_hw->csr = 0x0;
    systick_hw->rvr = 0xFFFFFF;
    systick_hw->cvr = 0x0;
    systick_hw->csr = 0x5;

    board_init();

    printf("USB to N64 adapter v%u.%u.%u (git %08lx%s)\n",
           FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH,
           (unsigned long)FW_GIT_HASH, FW_GIT_DIRTY ? "-dirty" : "");

    if (watchdog_caused_reboot()) {
        TU_LOG2("Rebooted by Watchdog!\n");
    } else {
        TU_LOG2("Clean boot\n");
    }

    printf("clock sys = %lu\n", (unsigned long)clock_get_hz(clk_sys));

    printf("Load memory pak ... ");
    memory_pak_dirty_sectors = 0;
    memmove(memory_pak, flash_target_contents, FLASH_TARGET_SIZE);
    printf("done\n");

    gpio_init(N64_DIO_PIN);
    gpio_put(N64_DIO_PIN, 0);
    gpio_pull_up(N64_DIO_PIN);
    gpio_set_dir(N64_DIO_PIN, GPIO_IN);

    {
        printf("PIO DMA enabled\n");

        pio = pio0;
        pio_offset = pio_add_program(pio, &n64send_dma_program);
        sm = pio_claim_unused_sm(pio, true);
        pio_dma_chan = dma_claim_unused_channel(true);

        dma_channel_config pio_dma_chan_config = dma_channel_get_default_config(pio_dma_chan);
        channel_config_set_transfer_data_size(&pio_dma_chan_config, DMA_SIZE_32);
        channel_config_set_read_increment(&pio_dma_chan_config, true);
        channel_config_set_write_increment(&pio_dma_chan_config, false);
        channel_config_set_dreq(&pio_dma_chan_config, pio_get_dreq(pio, sm, true));

        dma_channel_configure(
            pio_dma_chan,
            &pio_dma_chan_config,
            &pio->txf[sm],
            NULL,
            0,
            false
        );

        pio_sm_config c = n64send_dma_program_get_default_config(pio_offset);

        sm_config_set_in_shift(&c, false, false, 32);
        sm_config_set_out_shift(&c, false, false, 32);

        sm_config_set_in_pins(&c, N64_DIO_PIN);
        sm_config_set_out_pins(&c, N64_DIO_PIN, 1);
        sm_config_set_set_pins(&c, N64_DIO_PIN, 1);

        pio_gpio_init(pio, N64_DIO_PIN);

        pio_sm_set_consecutive_pindirs(pio, sm, N64_DIO_PIN, 1, false);

        sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / 12000000.0f);

        sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);

        pio_sm_init(pio, sm, pio_offset, &c);
        pio_sm_set_enabled(pio, sm, true);
    }

    critical_section_init(&input_lock);
    ota_init(&rp2040_ota_hal);

    multicore_reset_core1();
    multicore_launch_core1(usb_host_process);

    TU_LOG2("Controller enabled.\n");

#ifdef USE_GPIO_IRQ
    gpio_acknowledge_irq(N64_DIO_PIN, GPIO_IRQ_EDGE_FALL);
    gpio_set_irq_enabled(N64_DIO_PIN, GPIO_IRQ_EDGE_FALL, true);

    irq_set_exclusive_handler(IO_IRQ_BANK0, gpio_irq_handler);
    irq_set_enabled(IO_IRQ_BANK0, true);

    printf("GPIO IRQ enabled\n");
#endif

    main_loop();

    return 0;
}
