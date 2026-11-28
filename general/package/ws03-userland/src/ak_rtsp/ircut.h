#pragma once

typedef enum {
    IR_LED_AUTO = 0,
    IR_LED_ON   = 1,
    IR_LED_OFF  = 2,
} ir_led_mode_t;

int  ircut_init(void);
void ircut_switch(int night);
void ircut_switch_ex(int night, int want_ir_led);
void ircut_set_ir_led_mode(ir_led_mode_t mode);
ir_led_mode_t ircut_get_ir_led_mode(void);
