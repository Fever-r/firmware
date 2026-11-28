#include <stdio.h>
#include <stdint.h>
#include <pthread.h>
#include <unistd.h>
#include <time.h>

#include "ak_ioctls.h"
#include "isp.h"
#include "ak_rtsp.h"
#include "ircut.h"
#include "ae.h"
#include "night.h"

#define NIGHT_FPS              10
#define NIGHT_VTS              SENSOR_VTS(NIGHT_FPS)

/* WS03 calibrated defaults (hw_exp measured 2026-11-26 on the WS03, board open):
 * - day-mode readings: full room light 2756-3296 (dim and dark sit at the 8192 ceiling)
 * - night-mode (IR on) readings: full room light 1723, dim 5841-6944, dark 8190 (at the ceiling)
 * - NIGHT_TRIGGER_HW_EXP = 5000 (full-light readings stay in DAY, dim and dark go to NIGHT)
 * - DAY_TRIGGER_HW_EXP = 2500 (full-light 1723 returns to DAY, dim 5841+ stays in NIGHT)
 * - 5-second startup grace window prevents boot AE convergence spike from falsely locking night */
#define NIGHT_TRIGGER_HW_EXP   5000
#define DAY_TRIGGER_HW_EXP     2500
#define CONFIRM_SAMPLES          10
#define LOCK_MS               60000
#define STARTUP_GRACE_MS       5000
#define POLL_US              100000

static volatile int g_night_running;
static pthread_t    g_night_tid;

static night_tuning_t g_tuning = {
    .trigger_hw_exp  = NIGHT_TRIGGER_HW_EXP,
    .day_hw_exp      = DAY_TRIGGER_HW_EXP,
    .confirm_samples = CONFIRM_SAMPLES,
    .lock_ms         = LOCK_MS,
    .override        = NIGHT_MODE_AUTO,
};

/* 0 = day, 1 = night (IR on), 2 = night_no_ir */
static volatile int g_night_state = 0;

void night_get_tuning(night_tuning_t *out) { *out = g_tuning; }
void night_set_tuning(const night_tuning_t *in) { g_tuning = *in; }
int  night_is_night(void) { return g_night_state; }

static long long now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;
}

static void set_frame_rate(int fps, int vts)
{
    uint32_t frame_rate[4] = { (uint32_t)fps, (uint32_t)vts, 8, (uint32_t)fps };
    isp_tunnel(ISP_INNER_SET_FRAME_RATE, frame_rate);
    uint32_t sensor_fps[4] = { (uint32_t)fps, 0, 0, (uint32_t)fps };
    isp_tunnel(ISP_INNER_SET_SENSOR_FPS, sensor_fps);

    ae_tuning_t t;
    ae_get_tuning(&t);
    ae_set_tuning(&t);
}

static void enter_night(int with_ir)
{
    printf("[night] switching to NIGHT mode (with_ir=%d)\n", with_ir);
    ircut_switch_ex(1, with_ir);
    if (g_night_state == 0) {
        set_frame_rate(NIGHT_FPS, NIGHT_VTS);
        if (isp_pipeline_init_night() != 0)
            fprintf(stderr, "[night] night ISP calibration unavailable\n");
        else
            isp_reset_picture_baselines();
        ae_tuning_t t;
        ae_get_tuning(&t);
        ae_set_tuning(&t);
    }
    g_night_state = with_ir ? 1 : 2;
}

static void enter_day(void)
{
    printf("[night] switching to DAY mode\n");
    ircut_switch_ex(0, 0);
    int day_fps = g_cfg_fps > 0 ? g_cfg_fps : ENC_FPS;
    set_frame_rate(day_fps, SENSOR_VTS(day_fps));
    if (isp_pipeline_init() != 0)
        fprintf(stderr, "[night] day ISP calibration reload failed\n");
    else
        isp_reset_picture_baselines();
    ae_tuning_t t;
    ae_get_tuning(&t);
    ae_set_tuning(&t);
    g_night_state = 0;
}

static void *night_loop(void *arg)
{
    (void)arg;
    int       confirm     = 0;
    long long lock_until  = 0;
    long long grace_until = now_ms() + STARTUP_GRACE_MS;

    printf("[night] auto day/night monitor started (poll=%dms, grace=%dms)\n",
           POLL_US / 1000, STARTUP_GRACE_MS);

    while (g_night_running) {
        usleep(POLL_US);

        night_tuning_t t;
        night_get_tuning(&t);

        if (t.override == NIGHT_MODE_FORCE_DAY) {
            if (g_night_state != 0) { enter_day(); confirm = 0; }
            continue;
        }
        if (t.override == NIGHT_MODE_FORCE_NIGHT) {
            if (g_night_state != 1) { enter_night(1); confirm = 0; }
            continue;
        }
        if (t.override == NIGHT_MODE_FORCE_NIGHT_NO_IR) {
            if (g_night_state != 2) { enter_night(0); confirm = 0; }
            continue;
        }

        /* Switching from NIGHT_NO_IR back to AUTO while dark should enable IR LED */
        if (g_night_state == 2) {
            enter_night(1);
            lock_until = now_ms() + t.lock_ms;
            continue;
        }

        long long now = now_ms();
        if (now < grace_until || now < lock_until) {
            confirm = 0;
            continue;
        }

        int      lum;
        uint32_t hw_exp, hw_sgain, hw_isp;
        if (ae_get_last_stats(&lum, &hw_exp, &hw_sgain, &hw_isp) != 0)
            continue;

        int is_n = (g_night_state != 0);
        int trigger = is_n ? (hw_exp < t.day_hw_exp) : (hw_exp > t.trigger_hw_exp);

        if (trigger) {
            if (++confirm >= t.confirm_samples) {
                if (is_n) enter_day();
                else      enter_night(1);
                confirm    = 0;
                lock_until = now + t.lock_ms;
            }
        } else {
            confirm = 0;
        }
    }

    printf("[night] auto day/night monitor stopped\n");
    return NULL;
}

int night_start(void)
{
    g_night_running = 1;
    if (pthread_create(&g_night_tid, NULL, night_loop, NULL) != 0) {
        perror("[night] pthread_create");
        g_night_running = 0;
        return -1;
    }
    return 0;
}

void night_stop(void)
{
    g_night_running = 0;
    pthread_join(g_night_tid, NULL);
}
