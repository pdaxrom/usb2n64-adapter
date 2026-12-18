//
// build parser test
// gcc hid_parser.c -o hid_parser -DPARSER_TEST -Ipico-sdk/lib/tinyusb/src/ -I. -Wall -Wextra
//

#include <string.h>

#ifdef PARSER_TEST
#define CFG_TUSB_MCU OPT_MCU_LPC54XXX
#endif

#ifndef CFG_TUSB_MCU
#include "bsp/board.h"
#endif

#include "tusb.h"

#include "hid_parser.h"

#define HID_GLOBAL_STACK_SIZE  4
#define HID_MAX_TRACKED_REPORTS 16

typedef struct {
    uint16_t usage_page;
    int32_t  logical_min;
    int32_t  logical_max;
    int32_t  physical_min;
    int32_t  physical_max;
    uint8_t  report_size;
    uint8_t  report_count;
    uint8_t  report_id;
} hid_global_state_t;

typedef struct {
    uint16_t usages[MAX_REPORT_ITEMS];
    uint8_t  usage_count;
    uint16_t usage_min;
    uint16_t usage_max;
    bool     has_usage_range;
} hid_local_state_t;

static int main_tag_to_type_idx(uint8_t tag)
{
    switch (tag) {
    case RI_MAIN_INPUT:   return 0;
    case RI_MAIN_OUTPUT:  return 1;
    case RI_MAIN_FEATURE: return 2;
    default:              return -1;
    }
}

static uint8_t select_report_slot(hid_report_info_t *arr, uint8_t max_reports,
                                  uint8_t *used_reports, uint8_t cur_idx,
                                  uint8_t report_id, uint16_t app_usage_page,
                                  uint8_t app_usage)
{
    if (report_id != 0 && cur_idx < max_reports &&
        arr[cur_idx].report_id == 0 && arr[cur_idx].num_items == 0) {
        arr[cur_idx].report_id = report_id;
        return cur_idx;
    }

    for (uint8_t i = 0; i < *used_reports; i++) {
        if (arr[i].report_id == report_id) {
            return i;
        }
    }

    if (*used_reports < max_reports) {
        uint8_t idx = (*used_reports)++;
        arr[idx].report_id = report_id;
        arr[idx].usage_page = app_usage_page;
        arr[idx].usage = app_usage;
        return idx;
    }

    return max_reports;
}

//--------------------------------------------------------------------+
// Report Descriptor Parser
//--------------------------------------------------------------------+

uint8_t hid_parse_report_descriptor(hid_report_info_t* report_info_arr, uint8_t arr_count, uint8_t const* desc_report, uint16_t desc_len)
{
    if (report_info_arr == NULL || arr_count == 0 || desc_report == NULL || desc_len == 0) {
        return 0;
    }

    uint8_t const max_reports = (arr_count > HID_MAX_TRACKED_REPORTS) ? HID_MAX_TRACKED_REPORTS : arr_count;

    // Report Item 6.2.2.2 USB HID 1.11
    union TU_ATTR_PACKED
    {
        uint8_t byte;
        struct TU_ATTR_PACKED
        {
            uint8_t size : 2;
            uint8_t type : 2;
            uint8_t tag  : 4;
        };
    } header;

    memset(report_info_arr, 0, arr_count * sizeof(hid_report_info_t));

    uint16_t bit_offsets[HID_MAX_TRACKED_REPORTS][3];
    memset(bit_offsets, 0, sizeof(bit_offsets));

    hid_global_state_t global;
    memset(&global, 0, sizeof(global));

    hid_global_state_t global_stack[HID_GLOBAL_STACK_SIZE];
    uint8_t global_sp = 0;

    hid_local_state_t local;
    memset(&local, 0, sizeof(local));

    uint8_t  used_reports = 0;
    uint8_t  cur_idx = 0;
    bool     slot_active = false;
    uint8_t  collection_depth = 0;
    uint16_t app_usage_page = 0;
    uint8_t  app_usage = 0;

    while (desc_len > 0)
    {
        header.byte = *desc_report++;
        desc_len--;

        // Long item (USB HID 1.11 section 6.2.2.3)
        if (header.byte == 0xFE) {
            if (desc_len < 2) {
                break;
            }
            uint8_t const long_len = desc_report[0];
            if (desc_len < (uint16_t)(2u + long_len)) {
                break;
            }
            desc_report += 2u + long_len;
            desc_len    -= 2u + long_len;
            continue;
        }

        uint8_t const tag          = header.tag;
        uint8_t const type         = header.type;
        uint8_t const size         = header.size;
        uint8_t const payload_size = (size == 3) ? 4 : size;

        if (desc_len < payload_size) {
            break;
        }

        uint32_t data = 0;
        int32_t sdata = 0;
        switch (payload_size) {
        case 1:
            data  = (uint32_t)desc_report[0];
            sdata = (int32_t)(int8_t)desc_report[0];
            break;
        case 2:
            data  = ((uint32_t)desc_report[1] << 8) | (uint32_t)desc_report[0];
            sdata = (int32_t)(int16_t)data;
            break;
        case 4:
            data  = ((uint32_t)desc_report[3] << 24) |
                    ((uint32_t)desc_report[2] << 16) |
                    ((uint32_t)desc_report[1] << 8)  |
                    (uint32_t)desc_report[0];
            sdata = (int32_t)data;
            break;
        default:
            break;
        }

        TU_LOG2("tag = %d, type = %d, size = %d, data = ", tag, type, payload_size);
        for (uint32_t i = 0; i < payload_size; i++) {
            TU_LOG(3, "%02X ", desc_report[i]);
        }
        TU_LOG2("\r\n");

        switch (type)
        {
        case RI_TYPE_MAIN:
            switch (tag)
            {
            case RI_MAIN_INPUT:
            case RI_MAIN_OUTPUT:
            case RI_MAIN_FEATURE:
            {
                int const type_idx = main_tag_to_type_idx(tag);
                TU_LOG2("MAIN %d flags=0x%X\n", tag, (unsigned)data);

                if (cur_idx < max_reports && type_idx >= 0) {
                    hid_report_info_t *info = &report_info_arr[cur_idx];
                    uint16_t offset = bit_offsets[cur_idx][type_idx];

                    if (data & 0x01u) {
                        // Constant (padding) field: advance bit offset without emitting items
                        offset = (uint16_t)(offset + (uint16_t)global.report_count * (uint16_t)global.report_size);
                    } else {
                        for (uint16_t i = 0; i < global.report_count; i++) {
                            uint16_t item_usage = 0;
                            if (local.has_usage_range) {
                                uint32_t u = (uint32_t)local.usage_min + i;
                                item_usage = (u <= local.usage_max) ? (uint16_t)u : local.usage_max;
                            } else if (local.usage_count > 0) {
                                item_usage = (i < local.usage_count) ? local.usages[i] : local.usages[local.usage_count - 1];
                            }

                            if (info->num_items < MAX_REPORT_ITEMS) {
                                hid_report_item_t *it = &info->item[info->num_items++];
                                it->bit_offset = offset;
                                it->bit_size   = global.report_size;
                                it->item_type  = tag;
                                it->item_flags = (uint16_t)data;
                                it->attributes.logical.min  = global.logical_min;
                                it->attributes.logical.max  = global.logical_max;
                                it->attributes.physical.min = global.physical_min;
                                it->attributes.physical.max = global.physical_max;
                                it->attributes.usage.page   = global.usage_page;
                                it->attributes.usage.usage  = item_usage;
                            } else {
                                TU_LOG2("%s: too many items!\n", __func__);
                            }
                            offset = (uint16_t)(offset + global.report_size);
                        }
                    }
                    bit_offsets[cur_idx][type_idx] = offset;
                }
                memset(&local, 0, sizeof(local));
                break;
            }

            case RI_MAIN_COLLECTION:
                if (collection_depth == 0) {
                    if (app_usage_page == 0) {
                        app_usage_page = global.usage_page;
                    }
                    if (!slot_active) {
                        if (global.report_id != 0) {
                            cur_idx = select_report_slot(report_info_arr, max_reports,
                                                         &used_reports, used_reports,
                                                         global.report_id, app_usage_page, app_usage);
                        } else if (used_reports < max_reports) {
                            cur_idx = used_reports++;
                            report_info_arr[cur_idx].usage_page = app_usage_page;
                            report_info_arr[cur_idx].usage      = app_usage;
                        } else {
                            cur_idx = max_reports;
                        }
                        slot_active = true;
                    }
                }
                collection_depth++;
                memset(&local, 0, sizeof(local));
                break;

            case RI_MAIN_COLLECTION_END:
                if (collection_depth > 0) {
                    collection_depth--;
                    if (collection_depth == 0) {
                        slot_active    = false;
                        cur_idx        = used_reports;
                        app_usage_page = 0;
                        app_usage      = 0;
                    }
                }
                memset(&local, 0, sizeof(local));
                break;

            default:
                memset(&local, 0, sizeof(local));
                break;
            }
            break;

        case RI_TYPE_GLOBAL:
            switch (tag)
            {
            case RI_GLOBAL_USAGE_PAGE:
                if (collection_depth == 0) {
                    app_usage_page = (uint16_t)data;
                }
                global.usage_page = (uint16_t)data;
                break;

            case RI_GLOBAL_LOGICAL_MIN:
                global.logical_min = sdata;
                break;
            case RI_GLOBAL_LOGICAL_MAX:
                global.logical_max = sdata;
                break;
            case RI_GLOBAL_PHYSICAL_MIN:
                global.physical_min = sdata;
                break;
            case RI_GLOBAL_PHYSICAL_MAX:
                global.physical_max = sdata;
                break;

            case RI_GLOBAL_REPORT_ID:
                global.report_id = (uint8_t)data;
                if (slot_active && global.report_id != 0) {
                    cur_idx = select_report_slot(report_info_arr, max_reports,
                                                 &used_reports, cur_idx,
                                                 global.report_id, app_usage_page, app_usage);
                }
                break;

            case RI_GLOBAL_REPORT_SIZE:
                global.report_size = (uint8_t)data;
                break;

            case RI_GLOBAL_REPORT_COUNT:
                global.report_count = (uint8_t)data;
                break;

            case RI_GLOBAL_PUSH:
                if (global_sp < HID_GLOBAL_STACK_SIZE) {
                    global_stack[global_sp++] = global;
                }
                break;

            case RI_GLOBAL_POP:
                if (global_sp > 0) {
                    global = global_stack[--global_sp];
                }
                break;

            default:
                break;
            }
            break;

        case RI_TYPE_LOCAL:
            switch (tag)
            {
            case RI_LOCAL_USAGE:
                if (collection_depth == 0) {
                    app_usage = (uint8_t)data;
                } else {
                    TU_LOG2("USAGE %02X\n", (unsigned)data);
                    if (local.usage_count < MAX_REPORT_ITEMS) {
                        local.usages[local.usage_count++] = (uint16_t)data;
                    } else {
                        TU_LOG2("%s: too many local usages!\n", __func__);
                    }
                }
                break;

            case RI_LOCAL_USAGE_MIN:
                local.usage_min = (uint16_t)data;
                local.has_usage_range = true;
                break;

            case RI_LOCAL_USAGE_MAX:
                local.usage_max = (uint16_t)data;
                local.has_usage_range = true;
                break;

            default:
                break;
            }
            break;

        default:
            TU_LOG2("%s: Unknown type %02X\n", __func__, type);
            break;
        }

        desc_report += payload_size;
        desc_len    -= payload_size;
    }

    for (uint8_t r = 0; r < used_reports; r++)
    {
        hid_report_info_t *info = &report_info_arr[r];
        TU_LOG2("%u: id = %u, usage_page = %u, usage = %u\r\n", r, info->report_id, info->usage_page, info->usage);
        for (int i = 0; i < info->num_items; i++) {
            TU_LOG2("type %02X\n", info->item[i].item_type);
            TU_LOG2("  offset %d\n", info->item[i].bit_offset);
            TU_LOG2("  size   %d\n", info->item[i].bit_size);
            TU_LOG2("  flags  %04X\n", info->item[i].item_flags);
            TU_LOG2("  page   %04X\n", info->item[i].attributes.usage.page);
            TU_LOG2("  usage  %04X\n", info->item[i].attributes.usage.usage);
            TU_LOG2("  logical min %d\n", (int)info->item[i].attributes.logical.min);
            TU_LOG2("  logical max %d\n", (int)info->item[i].attributes.logical.max);
            TU_LOG2("  physical min %d\n", (int)info->item[i].attributes.physical.min);
            TU_LOG2("  physical max %d\n", (int)info->item[i].attributes.physical.max);
        }
    }

    return used_reports;
}

bool hid_parse_find_item_by_page(const hid_report_info_t* report_info, uint8_t type, uint16_t page, const hid_report_item_t **item)
{
    if (report_info == NULL) {
        return false;
    }

    uint8_t const num_items = (report_info->num_items <= MAX_REPORT_ITEMS) ? report_info->num_items : MAX_REPORT_ITEMS;
    for (uint8_t i = 0; i < num_items; i++) {
        if (report_info->item[i].item_type == type &&
            (report_info->item[i].item_flags & 0x01u) == 0 &&
            report_info->item[i].attributes.usage.page == page) {
            if (item) {
                *item = &report_info->item[i];
            }
            return true;
        }
    }

    return false;
}

bool hid_parse_find_item_by_usage(const hid_report_info_t* report_info, uint8_t type, uint16_t page, uint16_t usage, const hid_report_item_t **item)
{
    if (report_info == NULL) {
        return false;
    }

    uint8_t const num_items = (report_info->num_items <= MAX_REPORT_ITEMS) ? report_info->num_items : MAX_REPORT_ITEMS;
    for (uint8_t i = 0; i < num_items; i++) {
        if (report_info->item[i].item_type == type &&
            (report_info->item[i].item_flags & 0x01u) == 0 &&
            report_info->item[i].attributes.usage.page == page &&
            report_info->item[i].attributes.usage.usage == usage) {
            if (item) {
                *item = &report_info->item[i];
            }
            return true;
        }
    }

    return false;
}

bool hid_parse_find_bit_item_by_page(const hid_report_info_t* report_info, uint8_t type, uint16_t page, uint8_t bit, const hid_report_item_t **item)
{
    if (report_info == NULL) {
        return false;
    }

    uint8_t const num_items = (report_info->num_items <= MAX_REPORT_ITEMS) ? report_info->num_items : MAX_REPORT_ITEMS;
    for (uint8_t i = 0; i < num_items; i++) {
        if (report_info->item[i].item_type == type &&
            (report_info->item[i].item_flags & 0x01u) == 0 &&
            report_info->item[i].attributes.usage.page == page) {
            uint16_t const target = (uint16_t)i + bit;
            if (target < num_items &&
                report_info->item[target].item_type == type &&
                (report_info->item[target].item_flags & 0x01u) == 0 &&
                report_info->item[target].attributes.usage.page == page) {
                if (item) {
                    *item = &report_info->item[target];
                }
                return true;
            }
            return false;
        }
    }

    return false;
}

bool hid_parse_get_item_value(const hid_report_item_t *item, const uint8_t *report, uint16_t len, int32_t *value)
{
    if (item == NULL || report == NULL || value == NULL) {
        return false;
    }

    if (item->bit_size == 0 || item->bit_size > 32) {
        return false;
    }

    uint32_t const end_bit = (uint32_t)item->bit_offset + (uint32_t)item->bit_size;
    if ((end_bit + 7u) / 8u > (uint32_t)len) {
        return false;
    }

    uint8_t  const boffs = item->bit_offset & 0x07u;
    uint16_t       offs  = item->bit_offset >> 3;
    uint8_t        pos   = (uint8_t)(8u - boffs);

    uint32_t raw = (uint32_t)report[offs++] >> boffs;
    while (item->bit_size > pos) {
        raw |= ((uint32_t)report[offs++] << pos);
        pos += 8u;
    }

    uint32_t const mask = (item->bit_size == 32) ? 0xFFFFFFFFu : ((1u << item->bit_size) - 1u);
    raw &= mask;

    if (item->attributes.logical.min < 0 && item->bit_size < 32) {
        uint32_t const sign_bit = 1u << (item->bit_size - 1u);
        if (raw & sign_bit) {
            raw |= ~mask;
        }
    }

    *value = (int32_t)raw;
    return true;
}

#ifdef PARSER_TEST

static const uint8_t hid_report_desc[] = {
0x05, 0x01,        // Usage Page (Generic Desktop Ctrls)
0x09, 0x02,        // Usage (Mouse)
0xA1, 0x01,        // Collection (Application)
0x09, 0x01,        //   Usage (Pointer)
0xA1, 0x00,        //   Collection (Physical)
0x05, 0x09,        //     Usage Page (Button)
0x19, 0x01,        //     Usage Minimum (0x01)
0x29, 0x03,        //     Usage Maximum (0x03)
0x15, 0x00,        //     Logical Minimum (0)
0x25, 0x01,        //     Logical Maximum (1)
0x75, 0x01,        //     Report Size (1)
0x95, 0x03,        //     Report Count (3)
0x81, 0x02,        //     Input (Data,Var,Abs,No Wrap,Linear,Preferred State,No Null Position)
0x75, 0x05,        //     Report Size (5)
0x95, 0x01,        //     Report Count (1)
0x81, 0x01,        //     Input (Const,Array,Abs,No Wrap,Linear,Preferred State,No Null Position)
0x05, 0x01,        //     Usage Page (Generic Desktop Ctrls)
0x09, 0x30,        //     Usage (X)
0x09, 0x31,        //     Usage (Y)
0x09, 0x38,        //     Usage (Wheel)
0x15, 0x81,        //     Logical Minimum (-127)
0x25, 0x7F,        //     Logical Maximum (127)
0x75, 0x08,        //     Report Size (8)
0x95, 0x03,        //     Report Count (3)
0x81, 0x06,        //     Input (Data,Var,Rel,No Wrap,Linear,Preferred State,No Null Position)
0xC0,              //   End Collection
0xC0,              // End Collection
};

#define MAX_REPORT 4

int main(int argc, char *argv[])
{
    (void)argc;
    (void)argv;

    hid_report_info_t info_arr[MAX_REPORT];

    uint8_t num = hid_parse_report_descriptor(info_arr, MAX_REPORT, hid_report_desc, sizeof(hid_report_desc));

    printf("parsed %d report(s)\n", num);

    for (uint8_t r = 0; r < num; r++) {
        printf("report %u: id %02x, usage %02x, usage page %04x\n",
               r, info_arr[r].report_id, info_arr[r].usage, info_arr[r].usage_page);

        for (int i = 0; i < info_arr[r].num_items; i++) {
            printf(" %d\n", i);
            printf("  type         %02x\n", info_arr[r].item[i].item_type);
            printf("  bit offset   %d\n", info_arr[r].item[i].bit_offset);
            printf("  bits size    %d\n", info_arr[r].item[i].bit_size);
            printf("  flags        %04x\n", info_arr[r].item[i].item_flags);
            printf("  usage        %04x\n", info_arr[r].item[i].attributes.usage.usage);
            printf("  usage page   %04x\n", info_arr[r].item[i].attributes.usage.page);
            printf("  unit type    %08x\n", info_arr[r].item[i].attributes.unit.type);
            printf("  unit exp     %02x\n", info_arr[r].item[i].attributes.unit.exponent);
            printf("  logical min  %d\n", (int)info_arr[r].item[i].attributes.logical.min);
            printf("  logical max  %d\n", (int)info_arr[r].item[i].attributes.logical.max);
            printf("  physical min %d\n", (int)info_arr[r].item[i].attributes.physical.min);
            printf("  physical max %d\n", (int)info_arr[r].item[i].attributes.physical.max);
        }
    }

    return 0;
}
#endif
