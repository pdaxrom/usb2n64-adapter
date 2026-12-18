#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CFG_TUSB_MCU OPT_MCU_LPC54XXX
#include "tusb.h"
#include "hid_parser.h"

static void test_mouse_with_padding_and_consumer_ac_pan(void)
{
    static const uint8_t desc[] = {
        0x05, 0x01,        // Usage Page (Generic Desktop)
        0x09, 0x02,        // Usage (Mouse)
        0xA1, 0x01,        // Collection (Application)
        0x09, 0x01,        //   Usage (Pointer)
        0xA1, 0x00,        //   Collection (Physical)
        0x05, 0x09,        //     Usage Page (Button)
        0x19, 0x01,        //     Usage Min (1)
        0x29, 0x03,        //     Usage Max (3)
        0x15, 0x00,        //     Logical Min (0)
        0x25, 0x01,        //     Logical Max (1)
        0x75, 0x01,        //     Report Size (1)
        0x95, 0x03,        //     Report Count (3)
        0x81, 0x02,        //     Input (Data,Var,Abs)
        0x75, 0x05,        //     Report Size (5)
        0x95, 0x01,        //     Report Count (1)
        0x81, 0x01,        //     Input (Const,Array,Abs) -- padding!
        0x05, 0x01,        //     Usage Page (Generic Desktop)
        0x09, 0x30,        //     Usage (X)
        0x09, 0x31,        //     Usage (Y)
        0x09, 0x38,        //     Usage (Wheel)
        0x15, 0x81,        //     Logical Min (-127)
        0x25, 0x7F,        //     Logical Max (127)
        0x75, 0x08,        //     Report Size (8)
        0x95, 0x03,        //     Report Count (3)
        0x81, 0x06,        //     Input (Data,Var,Rel)
        0x05, 0x0C,        //     Usage Page (Consumer)
        0x0A, 0x38, 0x02,  //     Usage (AC Pan 0x0238)
        0x95, 0x01,        //     Report Count (1)
        0x81, 0x06,        //     Input (Data,Var,Rel)
        0xC0,              //   End Collection
        0xC0               // End Collection
    };

    hid_report_info_t reports[4];
    uint8_t n = hid_parse_report_descriptor(reports, 4, desc, sizeof(desc));
    assert(n == 1);
    assert(reports[0].usage_page == HID_USAGE_PAGE_DESKTOP);
    assert(reports[0].usage == HID_USAGE_DESKTOP_MOUSE);

    const hid_report_item_t *btn = NULL;
    assert(hid_parse_find_bit_item_by_page(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 0, &btn));
    assert(btn->bit_offset == 0);
    assert(hid_parse_find_bit_item_by_page(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 2, &btn));
    assert(btn->bit_offset == 2);
    // Padding bits must NOT match as button 3 or 4
    assert(!hid_parse_find_bit_item_by_page(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 3, &btn));
    assert(!hid_parse_find_bit_item_by_page(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 4, &btn));

    const hid_report_item_t *x = NULL, *y = NULL, *wheel = NULL, *acpan = NULL, *wrong_page = NULL;
    assert(hid_parse_find_item_by_usage(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_X, &x));
    assert(hid_parse_find_item_by_usage(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_Y, &y));
    assert(hid_parse_find_item_by_usage(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_WHEEL, &wheel));
    assert(hid_parse_find_item_by_usage(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_CONSUMER, HID_USAGE_CONSUMER_AC_PAN, &acpan));
    // Usage page disambiguation: Desktop 0x0238 does not exist
    assert(!hid_parse_find_item_by_usage(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_CONSUMER_AC_PAN, &wrong_page));
    // Consumer 0x0030 does not collide with Desktop X (0x0030)
    assert(!hid_parse_find_item_by_usage(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_CONSUMER, HID_USAGE_DESKTOP_X, &wrong_page));

    assert(x->bit_offset == 8);
    assert(y->bit_offset == 16);
    assert(wheel->bit_offset == 24);
    assert(acpan->bit_offset == 32);

    const uint8_t pkt[5] = { 0x05, 0xFB, 0x10, 0xFF, 0x02 }; // buttons=1|4, X=-5, Y=16, Wheel=-1, ACPan=2
    int32_t v = 0;
    assert(hid_parse_get_item_value(btn, pkt, sizeof(pkt), &v) && v == 1);
    assert(hid_parse_get_item_value(x, pkt, sizeof(pkt), &v) && v == -5);
    assert(hid_parse_get_item_value(y, pkt, sizeof(pkt), &v) && v == 16);
    assert(hid_parse_get_item_value(wheel, pkt, sizeof(pkt), &v) && v == -1);
    assert(hid_parse_get_item_value(acpan, pkt, sizeof(pkt), &v) && v == 2);
}

static void test_gamepad_push_pop_4byte_and_mixed_reports(void)
{
    static const uint8_t desc[] = {
        0x05, 0x01,                    // Usage Page (Generic Desktop)
        0x09, 0x05,                    // Usage (Gamepad)
        0xA1, 0x01,                    // Collection (Application)
        // Output report (LED/rumble) should NOT shift Input bit offsets
        0x05, 0x08,                    //   Usage Page (LEDs)
        0x09, 0x01,                    //   Usage (Num Lock)
        0x15, 0x00,                    //   Logical Min (0)
        0x25, 0x01,                    //   Logical Max (1)
        0x75, 0x08,                    //   Report Size (8)
        0x95, 0x02,                    //   Report Count (2)
        0x91, 0x02,                    //   Output (Data,Var,Abs)
        // Feature report should NOT shift Input bit offsets
        0xB1, 0x02,                    //   Feature (Data,Var,Abs)
        // Push global state and restore later
        0x05, 0x01,                    //   Usage Page (Generic Desktop)
        0x15, 0x80,                    //   Logical Min (-128)
        0x25, 0x7F,                    //   Logical Max (127)
        0x75, 0x08,                    //   Report Size (8)
        0x95, 0x02,                    //   Report Count (2)
        0xA4,                          //   Push
        0x09, 0x30,                    //   Usage (X) - signed -128..127
        0x09, 0x31,                    //   Usage (Y)
        0x81, 0x02,                    //   Input (Data,Var,Abs)
        // 4-byte item (bSize == 3) for 10-bit unsigned axis 0..1023
        0x17, 0x00, 0x00, 0x00, 0x00,  //   Logical Min (0) [4-byte]
        0x27, 0xFF, 0x03, 0x00, 0x00,  //   Logical Max (1023) [4-byte]
        0x75, 0x0A,                    //   Report Size (10)
        0x95, 0x01,                    //   Report Count (1)
        0x09, 0x32,                    //   Usage (Z)
        0x81, 0x02,                    //   Input (Data,Var,Abs)
        // Hat switch 1..8 (4 bits) + 2-bit padding
        0x15, 0x01,                    //   Logical Min (1)
        0x25, 0x08,                    //   Logical Max (8)
        0x75, 0x04,                    //   Report Size (4)
        0x09, 0x39,                    //   Usage (Hat switch)
        0x81, 0x42,                    //   Input (Data,Var,Abs,Null)
        0x75, 0x02,                    //   Report Size (2)
        0x81, 0x03,                    //   Input (Const,Var,Abs)
        // Pop back to -128..127, size 8, count 2 -> should yield Rz & Rx? Let's use Rz
        0xB4,                          //   Pop
        0x95, 0x01,                    //   Report Count (1)
        0x09, 0x35,                    //   Usage (Rz)
        0x81, 0x02,                    //   Input (Data,Var,Abs)
        0xC0                           // End Collection
    };

    hid_report_info_t reports[4];
    uint8_t n = hid_parse_report_descriptor(reports, 4, desc, sizeof(desc));
    assert(n == 1);

    const hid_report_item_t *x = NULL, *y = NULL, *z = NULL, *hat = NULL, *rz = NULL;
    assert(hid_parse_find_item_by_usage(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_X, &x));
    assert(hid_parse_find_item_by_usage(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_Y, &y));
    assert(hid_parse_find_item_by_usage(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_Z, &z));
    assert(hid_parse_find_item_by_usage(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_HAT_SWITCH, &hat));
    assert(hid_parse_find_item_by_usage(&reports[0], RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_RZ, &rz));

    // Input offsets must start at 0 regardless of Output/Feature reports
    assert(x->bit_offset == 0 && x->bit_size == 8 && x->attributes.logical.min == -128);
    assert(y->bit_offset == 8 && y->bit_size == 8);
    assert(z->bit_offset == 16 && z->bit_size == 10 && z->attributes.logical.min == 0 && z->attributes.logical.max == 1023);
    assert(hat->bit_offset == 26 && hat->bit_size == 4 && hat->attributes.logical.min == 1 && hat->attributes.logical.max == 8);
    // 26 + 4 + 2 padding = 32
    assert(rz->bit_offset == 32 && rz->bit_size == 8 && rz->attributes.logical.min == -128 && rz->attributes.logical.max == 127);

    // Byte 0: -128 (0x80), Byte 1: 127 (0x7F), Byte 2-3: 10-bit Z=1000 (0x3E8), 4-bit hat=5 at bits 26..29 -> (5 << 2) | (0x3E8 >> 8) = 0x17, Byte 4: -10 (0xF6)
    const uint8_t pkt[5] = { 0x80, 0x7F, 0xE8, 0x17, 0xF6 };
    int32_t v = 0;
    assert(hid_parse_get_item_value(x, pkt, sizeof(pkt), &v) && v == -128);
    assert(hid_parse_get_item_value(y, pkt, sizeof(pkt), &v) && v == 127);
    assert(hid_parse_get_item_value(z, pkt, sizeof(pkt), &v) && v == 1000);
    assert(hid_parse_get_item_value(hat, pkt, sizeof(pkt), &v) && v == 5);
    assert(hid_parse_get_item_value(rz, pkt, sizeof(pkt), &v) && v == -10);
}

static void test_composite_multiple_report_ids(void)
{
    static const uint8_t desc[] = {
        0x05, 0x01,        // Usage Page (Generic Desktop)
        0x09, 0x02,        // Usage (Mouse)
        0xA1, 0x01,        // Collection (Application)
        0x85, 0x01,        //   Report ID (1)
        0x09, 0x30,        //   Usage (X)
        0x15, 0x81,        //   Logical Min (-127)
        0x25, 0x7F,        //   Logical Max (127)
        0x75, 0x08,        //   Report Size (8)
        0x95, 0x01,        //   Report Count (1)
        0x81, 0x06,        //   Input (Data,Var,Rel)
        0x85, 0x02,        //   Report ID (2)
        0x09, 0x38,        //   Usage (Wheel)
        0x81, 0x06,        //   Input (Data,Var,Rel)
        0xC0               // End Collection
    };

    hid_report_info_t reports[4];
    uint8_t n = hid_parse_report_descriptor(reports, 4, desc, sizeof(desc));
    assert(n == 2);
    assert(reports[0].report_id == 1 && reports[0].num_items == 1);
    assert(reports[1].report_id == 2 && reports[1].num_items == 1);
    assert(reports[0].item[0].bit_offset == 0);
    assert(reports[1].item[0].bit_offset == 0);
    assert(reports[0].item[0].attributes.usage.usage == HID_USAGE_DESKTOP_X);
    assert(reports[1].item[0].attributes.usage.usage == HID_USAGE_DESKTOP_WHEEL);
}

static void test_malformed_truncated_overflow_and_bounds(void)
{
    // Truncated 4-byte item, truncated 2-byte item, long item
    static const uint8_t trunc1[] = { 0x17, 0x01, 0x02 }; // expects 4 bytes, only 2 left
    static const uint8_t long_trunc[] = { 0xFE, 0x05, 0x01, 0x02 }; // long item len=5, only 2 left
    hid_report_info_t reports[2];

    assert(hid_parse_report_descriptor(reports, 2, trunc1, sizeof(trunc1)) == 0);
    assert(hid_parse_report_descriptor(reports, 2, long_trunc, sizeof(long_trunc)) == 0);
    assert(hid_parse_report_descriptor(NULL, 2, trunc1, sizeof(trunc1)) == 0);
    assert(hid_parse_report_descriptor(reports, 0, trunc1, sizeof(trunc1)) == 0);

    // > MAX_REPORT_ITEMS (40 items) must cap cleanly without overflow
    static const uint8_t many_items[] = {
        0x05, 0x01,        // Usage Page (Generic Desktop)
        0x09, 0x05,        // Usage (Gamepad)
        0xA1, 0x01,        // Collection (Application)
        0x05, 0x09,        //   Usage Page (Button)
        0x19, 0x01,        //   Usage Min (1)
        0x29, 0x28,        //   Usage Max (40)
        0x15, 0x00,        //   Logical Min (0)
        0x25, 0x01,        //   Logical Max (1)
        0x75, 0x01,        //   Report Size (1)
        0x95, 0x28,        //   Report Count (40)
        0x81, 0x02,        //   Input (Data,Var,Abs)
        0xC0               // End Collection
    };
    uint8_t n = hid_parse_report_descriptor(reports, 2, many_items, sizeof(many_items));
    assert(n == 1);
    assert(reports[0].num_items == MAX_REPORT_ITEMS);

    // Bounds check & 32-bit value extraction in hid_parse_get_item_value
    hid_report_item_t item32;
    memset(&item32, 0, sizeof(item32));
    item32.bit_offset = 0;
    item32.bit_size = 32;
    item32.attributes.logical.min = -2147483647 - 1;
    uint8_t buf32[4] = { 0x78, 0x56, 0x34, 0x12 };
    int32_t v = 0;
    assert(!hid_parse_get_item_value(&item32, buf32, 3, &v)); // short buffer rejected
    assert(hid_parse_get_item_value(&item32, buf32, 4, &v));
    assert(v == 0x12345678);

    item32.bit_size = 0;
    assert(!hid_parse_get_item_value(&item32, buf32, 4, &v));
    item32.bit_size = 33;
    assert(!hid_parse_get_item_value(&item32, buf32, 4, &v));
}

int main(void)
{
    test_mouse_with_padding_and_consumer_ac_pan();
    test_gamepad_push_pop_4byte_and_mixed_reports();
    test_composite_multiple_report_ids();
    test_malformed_truncated_overflow_and_bounds();
    printf("All HID parser unit tests passed.\n");
    return 0;
}
