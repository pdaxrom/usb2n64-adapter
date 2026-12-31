/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2021, Ha Thach (tinyusb.org)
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

#include <string.h>

#include "bsp/board.h"
#include "tusb.h"

#include "hid_parser.h"
#include "hid_app.h"
#include "input_state.h"

//--------------------------------------------------------------------+
// MACRO TYPEDEF CONSTANT ENUM DECLARATION
//--------------------------------------------------------------------+

#define MAX_REPORT  8

static uint16_t const keycode2randnet[256] =  { HID_KEYCODE_TO_RANDNET };

// Each HID instance can have multiple reports
static struct
{
  bool mounted;
  bool has_keyboard;
  bool has_mouse;
  bool has_gamepad;
  uint8_t report_count;
  hid_report_info_t report_info[MAX_REPORT];
} hid_info[CFG_TUH_HID];

typedef struct {
    const hid_report_item_t *lx;
    const hid_report_item_t *ly;
    const hid_report_item_t *rx;
    const hid_report_item_t *ry;
    const hid_report_item_t *hat;
    const hid_report_item_t *a;
    const hid_report_item_t *b;
    const hid_report_item_t *x;
    const hid_report_item_t *y;
    const hid_report_item_t *lb;
    const hid_report_item_t *rb;
    const hid_report_item_t *lt;
    const hid_report_item_t *rt;
    const hid_report_item_t *start;
    const hid_report_item_t *select;
    const hid_report_item_t *sl;
    const hid_report_item_t *sr;
} gamepad_items_t;

typedef struct {
    const hid_report_item_t *x;
    const hid_report_item_t *y;
    const hid_report_item_t *wheel;
    const hid_report_item_t *acpan;
    const hid_report_item_t *lb;
    const hid_report_item_t *mb;
    const hid_report_item_t *rb;
    const hid_report_item_t *bw;
    const hid_report_item_t *fw;
} mouse_items_t;

static gamepad_items_t gamepad_items;
static xpad_controller_t gamepad_old_info;
static bool gamepad_inited;

static mouse_items_t mouse_items;
static bool mouse_inited;

static bool keyboard_inited;

static void process_kbd_boot_report(hid_keyboard_report_t const *report);
static void process_mouse_boot_report(hid_mouse_report_t const * report);
static void process_generic_report(uint8_t dev_addr, uint8_t instance, uint8_t const* report, uint16_t len);

void hid_app_task(void)
{
  // nothing to do
}

//--------------------------------------------------------------------+
// TinyUSB Callbacks
//--------------------------------------------------------------------+

static void update_hid_capabilities(void)
{
  bool any_kbd = false;
  bool any_mouse = false;
  bool any_gamepad = false;

  for (uint8_t i = 0; i < CFG_TUH_HID; i++) {
    if (hid_info[i].mounted) {
      any_kbd     = any_kbd     || hid_info[i].has_keyboard;
      any_mouse   = any_mouse   || hid_info[i].has_mouse;
      any_gamepad = any_gamepad || hid_info[i].has_gamepad;
    }
  }

  set_hid_capabilities(any_kbd, any_mouse, any_gamepad);
}

// Invoked when device with hid interface is mounted
// Report descriptor is also available for use. tuh_hid_parse_report_descriptor()
// can be used to parse common/simple enough descriptor.
// Note: if report descriptor length > CFG_TUH_ENUMERATION_BUFSIZE, it will be skipped
// therefore report_desc = NULL, desc_len = 0
void tuh_hid_mount_cb(uint8_t dev_addr, uint8_t instance, uint8_t const* desc_report, uint16_t desc_len)
{
  printf("HID device address = %d, instance = %d is mounted\r\n", dev_addr, instance);

  if (instance >= CFG_TUH_HID) {
    printf("HID instance %u exceeds CFG_TUH_HID (%u)\r\n", instance, CFG_TUH_HID);
    return;
  }

  // Interface protocol (hid_interface_protocol_enum_t)
  const char* protocol_str[] = { "None", "Keyboard", "Mouse" };
  uint8_t const itf_protocol = tuh_hid_interface_protocol(dev_addr, instance);
  uint8_t const protocol_mode = tuh_hid_get_protocol(dev_addr, instance);
  const char* proto_name = (itf_protocol < TU_ARRAY_SIZE(protocol_str)) ? protocol_str[itf_protocol] : "Unknown";

  printf("HID Interface Protocol = %s\r\n", proto_name);
  printf("HID Interface Mode     = %s\r\n", protocol_mode ? "Report" : "Boot");

  memset(&hid_info[instance], 0, sizeof(hid_info[instance]));
  hid_info[instance].mounted = true;

  if (protocol_mode == HID_PROTOCOL_BOOT && itf_protocol == HID_ITF_PROTOCOL_KEYBOARD) {
    hid_info[instance].has_keyboard = true;
  } else if (protocol_mode == HID_PROTOCOL_BOOT && itf_protocol == HID_ITF_PROTOCOL_MOUSE) {
    hid_info[instance].has_mouse = true;
  } else {
    uint8_t const rpt_count = hid_parse_report_descriptor(hid_info[instance].report_info, MAX_REPORT, desc_report, desc_len);
    hid_info[instance].report_count = rpt_count;
    printf("HID has %u reports \r\n", rpt_count);

    for (uint8_t r = 0; r < rpt_count; r++) {
      hid_report_info_t const *ri = &hid_info[instance].report_info[r];
      if (ri->usage_page == HID_USAGE_PAGE_DESKTOP) {
        if (ri->usage == HID_USAGE_DESKTOP_KEYBOARD) {
          hid_info[instance].has_keyboard = true;
        } else if (ri->usage == HID_USAGE_DESKTOP_MOUSE) {
          hid_info[instance].has_mouse = true;
        } else if (ri->usage == HID_USAGE_DESKTOP_GAMEPAD || ri->usage == HID_USAGE_DESKTOP_JOYSTICK) {
          hid_info[instance].has_gamepad = true;
        }
      }
    }

    if (itf_protocol == HID_ITF_PROTOCOL_KEYBOARD) {
      hid_info[instance].has_keyboard = true;
    } else if (itf_protocol == HID_ITF_PROTOCOL_MOUSE) {
      hid_info[instance].has_mouse = true;
    }
  }

  if (hid_info[instance].has_keyboard) {
    keyboard_inited = false;
  }
  if (hid_info[instance].has_mouse) {
    mouse_inited = false;
  }
  if (hid_info[instance].has_gamepad) {
    gamepad_inited = false;
    memset(&gamepad_old_info, 0, sizeof(gamepad_old_info));
  }

  update_hid_capabilities();

  // request to receive report
  // tuh_hid_report_received_cb() will be invoked when report is available
  if ( !tuh_hid_receive_report(dev_addr, instance) )
  {
    printf("Error: cannot request to receive report\r\n");
  }
}

// Invoked when device with hid interface is un-mounted
void tuh_hid_umount_cb(uint8_t dev_addr, uint8_t instance)
{
  printf("HID device address = %d, instance = %d is unmounted\r\n", dev_addr, instance);

  if (instance < CFG_TUH_HID) {
    if (hid_info[instance].has_keyboard) {
      keyboard_inited = false;
    }
    if (hid_info[instance].has_mouse) {
      mouse_inited = false;
    }
    if (hid_info[instance].has_gamepad) {
      gamepad_inited = false;
      memset(&gamepad_old_info, 0, sizeof(gamepad_old_info));
    }
    memset(&hid_info[instance], 0, sizeof(hid_info[instance]));
  }

  update_hid_capabilities();
}

// Invoked when received report from device via interrupt endpoint
void tuh_hid_report_received_cb(uint8_t dev_addr, uint8_t instance, uint8_t const* report, uint16_t len)
{
  if (instance >= CFG_TUH_HID) {
    return;
  }

  uint8_t const itf_protocol = tuh_hid_interface_protocol(dev_addr, instance);
  uint8_t const protocol_mode = tuh_hid_get_protocol(dev_addr, instance);

  if (protocol_mode == HID_PROTOCOL_BOOT && itf_protocol == HID_ITF_PROTOCOL_KEYBOARD) {
      TU_LOG2("HID receive boot keyboard report\r\n");
      if (len >= sizeof(hid_keyboard_report_t)) {
          process_kbd_boot_report( (hid_keyboard_report_t const*) report );
      }
  } else if (protocol_mode == HID_PROTOCOL_BOOT && itf_protocol == HID_ITF_PROTOCOL_MOUSE) {
      TU_LOG2("HID receive boot mouse report\r\n");
      if (len >= sizeof(hid_mouse_report_t)) {
          process_mouse_boot_report( (hid_mouse_report_t const*) report );
      }
  } else {
      // Generic report requires matching ReportID and contents with previous parsed report info
      process_generic_report(dev_addr, instance, report, len);
  }

  // continue to request to receive report
  if ( !tuh_hid_receive_report(dev_addr, instance) )
  {
    printf("Error: cannot request to receive report\r\n");
  }
}

//--------------------------------------------------------------------+
// Keyboard
//--------------------------------------------------------------------+

static void process_kbd_boot_report(hid_keyboard_report_t const *report)
{
    static const struct {
        uint8_t  mask;
        uint16_t code;
    } modifiers[] = {
        { KEYBOARD_MODIFIER_LEFTSHIFT,  0x0E01 },
        { KEYBOARD_MODIFIER_LEFTCTRL,   0x1107 },
        { KEYBOARD_MODIFIER_LEFTALT,    0x1008 },
        { KEYBOARD_MODIFIER_LEFTGUI,    0x0F07 },
        { KEYBOARD_MODIFIER_RIGHTCTRL,  0x1107 },
        { KEYBOARD_MODIFIER_RIGHTSHIFT, 0x0E06 },
        { KEYBOARD_MODIFIER_RIGHTALT,   0x1008 },
        { KEYBOARD_MODIFIER_RIGHTGUI,   0x0F07 },
    };

    uint16_t keys[3] = { 0 };
    uint8_t pressed = 0;
    bool home = false;

    for (size_t i = 0; i < TU_ARRAY_SIZE(modifiers); i++) {
        if (report->modifier & modifiers[i].mask) {
            if (pressed < 3) {
                keys[pressed] = modifiers[i].code;
            }
            pressed++;
        }
    }

    for (uint8_t i = 0; i < 6; i++) {
        uint8_t const kc = report->keycode[i];
        if (kc != 0) {
            uint16_t const rk = keycode2randnet[kc];
            if (rk == 0xFFFF) {
                home = true;
            } else if (rk != 0) {
                if (pressed < 3) {
                    keys[pressed] = rk;
                }
                pressed++;
            }
        }
    }

    update_keys(keys, (pressed > 3), home);
}

//--------------------------------------------------------------------+
// Mouse
//--------------------------------------------------------------------+

static void process_mouse_boot_report(hid_mouse_report_t const * report)
{
  TU_LOG2_MEM((uint8_t *)report, sizeof(hid_mouse_report_t), 2);

  update_mouse(report->buttons, report->x, report->y, report->wheel, 0);
}

//--------------------------------------------------------------------+
// Generic Report
//--------------------------------------------------------------------+

static int16_t to_signed_value(const hid_report_item_t *item, const uint8_t *report, uint16_t len)
{
    int32_t value = 0;

    if (!hid_parse_get_item_value(item, report, len, &value)) {
        return 0;
    }

    int64_t const lmin = item->attributes.logical.min;
    int64_t const lmax = item->attributes.logical.max;
    if (lmax <= lmin) {
        return 0;
    }

    if (value < lmin) value = (int32_t)lmin;
    if (value > lmax) value = (int32_t)lmax;

    int64_t const range  = lmax - lmin;
    int64_t       scaled = (((int64_t)value - lmin) * 65534) / range - 32767;

    if (scaled >  32767) scaled =  32767;
    if (scaled < -32767) scaled = -32767;

    return (int16_t)scaled;
}

static bool to_bit_value(const hid_report_item_t *item, const uint8_t *report, uint16_t len)
{
    int32_t value = 0;

    if (!hid_parse_get_item_value(item, report, len, &value)) {
        return false;
    }

    return value != 0;
}

static int8_t to_signed_value8(const hid_report_item_t *item, const uint8_t *report, uint16_t len)
{
    int32_t value = 0;

    if (hid_parse_get_item_value(item, report, len, &value)) {
        value = (value > 127) ? 127 : (value < -127) ? -127 : value;
    }

    return (int8_t)value;
}

static void mouse_setup(const hid_report_info_t *info)
{
    mouse_items_t *items = &mouse_items;
    memset(items, 0, sizeof(mouse_items_t));

    if (!hid_parse_find_item_by_usage(info, RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_X, &items->x)) {
        printf("No X\n");
    }

    if (!hid_parse_find_item_by_usage(info, RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_Y, &items->y)) {
        printf("No Y\n");
    }

    if (!hid_parse_find_item_by_usage(info, RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_WHEEL, &items->wheel)) {
        printf("No wheel\n");
    }

    if (!hid_parse_find_item_by_usage(info, RI_MAIN_INPUT, HID_USAGE_PAGE_CONSUMER, HID_USAGE_CONSUMER_AC_PAN, &items->acpan)) {
        printf("No AC PAN\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 0, &items->lb)) {
        printf("No LB\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 1, &items->rb)) {
        printf("No RB\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 2, &items->mb)) {
        printf("No MB\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 3, &items->bw)) {
        printf("No BW\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 4, &items->fw)) {
        printf("No FW\n");
    }
}

static void process_mouse_report(const hid_report_info_t *rpt_info, uint8_t const* report, uint16_t len)
{
    mouse_items_t *items = &mouse_items;
    uint8_t butts = 0;
    int8_t x, y, wheel, acpan;

    if (!mouse_inited) {
        mouse_setup(rpt_info);
        mouse_inited = true;
    }

    if (to_bit_value(items->lb, report, len)) butts |= 0x01;
    if (to_bit_value(items->rb, report, len)) butts |= 0x02;
    if (to_bit_value(items->mb, report, len)) butts |= 0x04;
    if (to_bit_value(items->bw, report, len)) butts |= 0x08;
    if (to_bit_value(items->fw, report, len)) butts |= 0x10;

    x = to_signed_value8(items->x, report, len);
    y = to_signed_value8(items->y, report, len);
    wheel = to_signed_value8(items->wheel, report, len);
    acpan = to_signed_value8(items->acpan, report, len);

    update_mouse(butts, x, y, wheel, acpan);
}

static void gamepad_setup(const hid_report_info_t *info)
{
    gamepad_items_t *items = &gamepad_items;
    memset(items, 0, sizeof(gamepad_items_t));

    if (!hid_parse_find_item_by_usage(info, RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_X, &items->lx)) {
        printf("No LX\n");
    }

    if (!hid_parse_find_item_by_usage(info, RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_Y, &items->ly)) {
        printf("No LY\n");
    }

    if (!hid_parse_find_item_by_usage(info, RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_Z, &items->rx)) {
        if (!hid_parse_find_item_by_usage(info, RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_RX, &items->rx)) {
            printf("No RX\n");
        }
    }

    if (!hid_parse_find_item_by_usage(info, RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_RZ, &items->ry)) {
        if (!hid_parse_find_item_by_usage(info, RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_RY, &items->ry)) {
            printf("No RY\n");
        }
    }

    if (!hid_parse_find_item_by_usage(info, RI_MAIN_INPUT, HID_USAGE_PAGE_DESKTOP, HID_USAGE_DESKTOP_HAT_SWITCH, &items->hat)) {
        printf("No HAT\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 0, &items->a)) {
        printf("No A\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 1, &items->b)) {
        printf("No B\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 2, &items->x)) {
        printf("No X\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 3, &items->y)) {
        printf("No Y\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 4, &items->lb)) {
        printf("No LB\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 5, &items->rb)) {
        printf("No RB\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 6, &items->lt)) {
        printf("No LT\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 7, &items->rt)) {
        printf("No RT\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 9, &items->start)) {
        printf("No START\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 8, &items->select)) {
        printf("No SELECT\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 10, &items->sl)) {
        printf("No SL\n");
    }

    if (!hid_parse_find_bit_item_by_page(info, RI_MAIN_INPUT, HID_USAGE_PAGE_BUTTON, 11, &items->sr)) {
        printf("No SR\n");
    }
}

static void process_gamepad_report(const hid_report_info_t *rpt_info, uint8_t const* report, uint16_t len)
{
    xpad_controller_t info;
    gamepad_items_t *items = &gamepad_items;
    int32_t value;

    if (!gamepad_inited) {
        gamepad_setup(rpt_info);
        gamepad_inited = true;
    }

    memset(&info, 0, sizeof(xpad_controller_t));

    if (to_bit_value(items->a, report, len))      info.buttons |= XPAD_PAD_A;
    if (to_bit_value(items->b, report, len))      info.buttons |= XPAD_PAD_B;
    if (to_bit_value(items->x, report, len))      info.buttons |= XPAD_PAD_X;
    if (to_bit_value(items->y, report, len))      info.buttons |= XPAD_PAD_Y;
    if (to_bit_value(items->lb, report, len))     info.buttons |= XPAD_PAD_LB;
    if (to_bit_value(items->rb, report, len))     info.buttons |= XPAD_PAD_RB;
    if (to_bit_value(items->start, report, len))  info.buttons |= XPAD_START;
    if (to_bit_value(items->select, report, len)) info.buttons |= XPAD_XLOGO;
    if (to_bit_value(items->sl, report, len))     info.buttons |= XPAD_STICK_L;
    if (to_bit_value(items->sr, report, len))     info.buttons |= XPAD_STICK_R;

    if (to_bit_value(items->lt, report, len)) info.lt = 1027; else info.lt = 0;
    if (to_bit_value(items->rt, report, len)) info.rt = 1027; else info.rt = 0;

    if (items->hat != NULL && hid_parse_get_item_value(items->hat, report, len, &value)) {
        int32_t const lmin = items->hat->attributes.logical.min;
        int32_t const lmax = items->hat->attributes.logical.max;
        if (value >= lmin && value <= lmax) {
            int32_t dir = value - lmin;
            if ((lmax - lmin) == 3) {
                dir *= 2;
            }
            switch (dir) {
            case 0: info.buttons |= XPAD_HAT_UP; break;
            case 1: info.buttons |= XPAD_HAT_UP | XPAD_HAT_RIGHT; break;
            case 2: info.buttons |= XPAD_HAT_RIGHT; break;
            case 3: info.buttons |= XPAD_HAT_RIGHT | XPAD_HAT_DOWN; break;
            case 4: info.buttons |= XPAD_HAT_DOWN; break;
            case 5: info.buttons |= XPAD_HAT_DOWN | XPAD_HAT_LEFT; break;
            case 6: info.buttons |= XPAD_HAT_LEFT; break;
            case 7: info.buttons |= XPAD_HAT_LEFT | XPAD_HAT_UP; break;
            default: break;
            }
        }
    }

    info.lx =  to_signed_value(items->lx, report, len);
    info.ly = -to_signed_value(items->ly, report, len);
    info.rx =  to_signed_value(items->rx, report, len);
    info.ry = -to_signed_value(items->ry, report, len);

    if (memcmp(&info, &gamepad_old_info, sizeof(xpad_controller_t))) {
        update_gamepad(&info);
        memcpy(&gamepad_old_info, &info, sizeof(xpad_controller_t));
    }
}

static void process_keyboard_report(const hid_report_info_t *rpt_info, uint8_t const* report, uint16_t len)
{
    (void) rpt_info;

    if (!keyboard_inited) {
        keyboard_inited = true;
    }

    if (len >= sizeof(hid_keyboard_report_t)) {
        process_kbd_boot_report( (hid_keyboard_report_t const*) report );
    }
}

static void process_generic_report(uint8_t dev_addr, uint8_t instance, uint8_t const* report, uint16_t len)
{
  (void) dev_addr;

  if (instance >= CFG_TUH_HID || report == NULL || len == 0) {
    return;
  }

  uint8_t const rpt_count = hid_info[instance].report_count;
  hid_report_info_t* rpt_info_arr = hid_info[instance].report_info;
  hid_report_info_t* rpt_info = NULL;

  if ( rpt_count == 1 && rpt_info_arr[0].report_id == 0)
  {
    // Simple report without report ID as 1st byte
    rpt_info = &rpt_info_arr[0];
  }else
  {
    // Composite report, 1st byte is report ID, data starts from 2nd byte
    uint8_t const rpt_id = report[0];

    // Find report id in the array
    for(uint8_t i=0; i<rpt_count; i++)
    {
      if (rpt_id == rpt_info_arr[i].report_id )
      {
        rpt_info = &rpt_info_arr[i];
        break;
      }
    }

    report++;
    len--;
  }

  if (!rpt_info)
  {
    printf("Couldn't find the report info for this report !\r\n");
    return;
  }

  if ( rpt_info->usage_page == HID_USAGE_PAGE_DESKTOP )
  {
    switch (rpt_info->usage)
    {
      case HID_USAGE_DESKTOP_KEYBOARD:
        TU_LOG1("HID receive keyboard report\r\n");
        process_keyboard_report(rpt_info, report, len);
      break;

      case HID_USAGE_DESKTOP_MOUSE:
        TU_LOG1("HID receive mouse report\r\n");
        process_mouse_report(rpt_info, report, len);
      break;

      case HID_USAGE_DESKTOP_JOYSTICK:
        TU_LOG1("HID receive joystick report\r\n");
        TU_LOG2_MEM((uint8_t *)report, 8, 2);
        process_gamepad_report(rpt_info, report, len);
      break;

      case HID_USAGE_DESKTOP_GAMEPAD:
        TU_LOG1("HID receive gamepad report\r\n");
        TU_LOG2_MEM((uint8_t *)report, 8, 2);
        process_gamepad_report(rpt_info, report, len);
      break;

      default: break;
    }
  }
}
