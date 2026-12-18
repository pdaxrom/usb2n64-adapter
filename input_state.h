#ifndef _INPUT_STATE_H_
#define _INPUT_STATE_H_

#include <stdbool.h>
#include <stdint.h>

#include "tusb.h"

void hid_app_task(void);

void enable_keyboard(void);
void enable_mouse(void);
void enable_hid_gamepad(void);
void disable_input_device(void);

void update_keys(const uint16_t keys[3], bool error, bool home);
void update_mouse(uint8_t butts, int8_t x, int8_t y, int8_t wheel, int8_t acpan);
void update_gamepad(const xpad_controller_t *info);

#endif /* _INPUT_STATE_H_ */
