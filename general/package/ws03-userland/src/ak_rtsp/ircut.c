#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>

#include "ircut.h"

/* WS03 wiring: Night pulse = GPIO 17 (~300ms), Day pulse = GPIO 18 (~300ms), IR LED = GPIO 56. */
#define IRCUT_GPIO_NIGHT    17
#define IRCUT_GPIO_DAY      18
#define IR_LED_GPIO         56
#define IRCUT_PULSE_US      300000

static volatile ir_led_mode_t g_ir_led_mode = IR_LED_AUTO;
static volatile int           g_last_want_ir = 0;

static void gpio_write_file(const char *path, const char *val)
{
    int fd = open(path, O_WRONLY);
    if (fd < 0) {
        fprintf(stderr, "[ircut] open %s: %s\n", path, strerror(errno));
        return;
    }
    if (write(fd, val, strlen(val)) < 0)
        fprintf(stderr, "[ircut] write %s: %s\n", path, strerror(errno));
    close(fd);
}

static void gpio_export(int gpio)
{
    char path[64];
    snprintf(path, sizeof(path), "/sys/class/gpio/gpio%d/direction", gpio);
    if (access(path, F_OK) == 0) return;
    char num[8];
    snprintf(num, sizeof(num), "%d", gpio);
    gpio_write_file("/sys/class/gpio/export", num);
    usleep(10000);
}

static void gpio_direction_out(int gpio, int initial)
{
    char path[64];
    snprintf(path, sizeof(path), "/sys/class/gpio/gpio%d/direction", gpio);
    gpio_write_file(path, initial ? "high" : "low");
}

static void gpio_set(int gpio, int value)
{
    char path[64];
    snprintf(path, sizeof(path), "/sys/class/gpio/gpio%d/value", gpio);
    gpio_write_file(path, value ? "1" : "0");
}

static void apply_ir_led(void)
{
    int on = 0;
    if (g_ir_led_mode == IR_LED_ON)       on = 1;
    else if (g_ir_led_mode == IR_LED_OFF) on = 0;
    else                                  on = g_last_want_ir ? 1 : 0;
    gpio_set(IR_LED_GPIO, on);
}

static void ircut_set_state(int night)
{
    int pin = night ? IRCUT_GPIO_NIGHT : IRCUT_GPIO_DAY;
    gpio_set(night ? IRCUT_GPIO_DAY : IRCUT_GPIO_NIGHT, 0);
    gpio_set(pin, 1);
    usleep(IRCUT_PULSE_US);
    gpio_set(pin, 0);
    usleep(100000);
}

int ircut_init(void)
{
    gpio_export(IRCUT_GPIO_NIGHT);
    gpio_direction_out(IRCUT_GPIO_NIGHT, 0);

    gpio_export(IRCUT_GPIO_DAY);
    gpio_direction_out(IRCUT_GPIO_DAY, 0);

    gpio_export(IR_LED_GPIO);
    gpio_direction_out(IR_LED_GPIO, 0);

    usleep(100000);

    if (access("/tmp/ircut_has_reset_flag", F_OK) != 0) {
        printf("[ak_rtsp] ircut: reset pulse — night\n");
        ircut_set_state(1);
        usleep(50000);
        printf("[ak_rtsp] ircut: reset pulse — day\n");
        ircut_set_state(0);
        FILE *f = fopen("/tmp/ircut_has_reset_flag", "w");
        if (f) fclose(f);
    }

    g_last_want_ir = 0;
    apply_ir_led();
    printf("[ak_rtsp] ircut: init done — day mode, IR LED off\n");
    return 0;
}

void ircut_switch_ex(int night, int want_ir_led)
{
    ircut_set_state(night);
    g_last_want_ir = want_ir_led ? 1 : 0;
    apply_ir_led();
    printf("[ak_rtsp] ircut: switched to %s mode (want_ir=%d, override=%d)\n",
           night ? "NIGHT" : "DAY", g_last_want_ir, (int)g_ir_led_mode);
}

void ircut_switch(int night)
{
    ircut_switch_ex(night, night);
}

void ircut_set_ir_led_mode(ir_led_mode_t mode)
{
    g_ir_led_mode = mode;
    apply_ir_led();
}

ir_led_mode_t ircut_get_ir_led_mode(void)
{
    return g_ir_led_mode;
}
