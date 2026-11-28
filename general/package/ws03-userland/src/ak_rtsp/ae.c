#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <pthread.h>
#include <unistd.h>

#include "ak_ioctls.h"
#include "isp.h"
#include "ak_rtsp.h"
#include "ae.h"

#define AE_TICK_US      66000
#define AE_WINDOW_TICKS 15

static volatile int g_ae_running;
static pthread_t    g_ae_tid;

static volatile int      g_last_lum      = -1;
static volatile uint32_t g_last_hw_exp   = 0;
static volatile uint32_t g_last_hw_sgain = 0;
static volatile uint32_t g_last_hw_isp   = 0;

int ae_get_last_stats(int *lum, uint32_t *hw_exp, uint32_t *hw_sgain, uint32_t *hw_isp)
{
    if (g_last_lum < 0) return -1;
    *lum      = g_last_lum;
    *hw_exp   = g_last_hw_exp;
    *hw_sgain = g_last_hw_sgain;
    *hw_isp   = g_last_hw_isp;
    return 0;
}

void ae_report_stats(int lum, uint32_t hw_exp, uint32_t hw_sgain, uint32_t hw_isp)
{
    g_last_lum      = lum;
    g_last_hw_exp   = hw_exp;
    g_last_hw_sgain = hw_sgain;
    g_last_hw_isp   = hw_isp;
}

/* WS03 v2 defaults:
 * - exp_max = 2800 (matches DAY_VTS at 15fps; GC20C3's 1039 capped WS03 exposure prematurely)
 * - log_enabled = 0 by default (prevents 1Hz stdout growth in RAM-backed /tmp!) */
static ae_tuning_t g_tuning = {
    .stable_range = 4,
    .hold_range   = 4,
    .speed        = 7,
    .exp_max      = 2800,
    .enabled      = 1,
    .log_enabled  = 0,
};

void ae_set_log_enabled(int on) { g_tuning.log_enabled = on ? 1 : 0; }
void ae_get_tuning(ae_tuning_t *out) { *out = g_tuning; }

int ae_set_tuning(const ae_tuning_t *in)
{
    g_tuning = *in;

    static uint8_t expo[0x720];
    memset(expo, 0, sizeof(expo));
    if (isp_tunnel(ISP_INNER_GET_EXPOSURE, expo) != 0) return -1;
    uint32_t *pub = (uint32_t *)(expo + 0x1c);
    pub[1]  = (uint32_t)g_tuning.exp_max;
    pub[9]  = (uint32_t)g_tuning.stable_range;
    pub[10] = (uint32_t)g_tuning.hold_range;
    pub[11] = (uint32_t)g_tuning.speed;
    return isp_tunnel(ISP_INNER_SET_EXPOSURE, expo);
}

int ae_init_isp_params(void)
{
    static uint8_t expo[0x720];
    memset(expo, 0, sizeof(expo));
    if (isp_tunnel(ISP_INNER_GET_EXPOSURE, expo) != 0) {
        fprintf(stderr, "[ae] get_exposure_attr failed\n");
        return -1;
    }
    uint32_t *priv = (uint32_t *)expo;
    uint32_t *pub  = (uint32_t *)(expo + 0x1c);
    printf("[ae] init: priv[exp=%u type=%u sgain=%u] pub[emax=%u sgain_max=%u]\n",
           priv[1], priv[2], priv[3], pub[1], pub[3]);

    if (ae_set_tuning(&g_tuning) != 0) {
        fprintf(stderr, "[ae] set_exposure_attr failed\n");
        return -1;
    }

    memset(expo, 0, sizeof(expo));
    if (isp_tunnel(ISP_INNER_GET_EXPOSURE, expo) == 0) {
        uint32_t *pub2 = (uint32_t *)(expo + 0x1c);
        printf("[ae] readback: pub[emax=%u step=%u stable_range=%u hold_range=%u speed=%u]\n",
               pub2[1], pub2[8], pub2[9], pub2[10], pub2[11]);
    }

    /* WS03 v2: Keep native sensor_isp.conf AWB calibration active at boot instead of
     * overriding with GC20C3's manual (460,256,504) gains. Manual WB stays available via :8091. */
    uint32_t day_fps = (uint32_t)(g_cfg_fps > 0 ? g_cfg_fps : ENC_FPS);
    uint32_t day_vts = (uint32_t)SENSOR_VTS(day_fps);
    uint32_t frame_rate[4] = { day_fps, day_vts, 8, day_fps };
    if (isp_tunnel(ISP_INNER_SET_FRAME_RATE, frame_rate) == 0)
        printf("[ae] SET_FRAME_RATE OK (%ufps, vts=%u)\n", day_fps, day_vts);

    uint32_t fps[4] = { day_fps, 0, 0, day_fps };
    if (isp_tunnel(ISP_INNER_SET_SENSOR_FPS, fps) == 0)
        printf("[ae] SET_SENSOR_FPS OK (%ufps)\n", day_fps);

    isp_reapply_awb_ex();

    /* WS03 fix: 3D NR reference dimensions must match 2304x1296 (was hardcoded 1920x1080) */
    uint32_t nr_ref[2] = { ENC_WIDTH, ENC_HEIGHT };
    if (isp_tunnel(ISP_INNER_3D_NR_REF, nr_ref) == 0)
        printf("[ae] 3D_NR_REF OK (%ux%u)\n", ENC_WIDTH, ENC_HEIGHT);

    return 0;
}

static void *ae_loop(void *arg)
{
    uint8_t  run_info[36];
    static uint8_t expo[0x720];
    int      tick = 0;

    int      win_n = 0;
    int      lum_min = 256, lum_max = -1, lum_last = -1, lum_prev = -1;
    uint32_t exp_min = 0xffffffffu, exp_max = 0;
    int      reversals = 0;
    int      dir = 0;

    (void)arg;
    printf("[ae] hardware AE tick started (~15Hz GET_EXPOSURE, log=%d)\n", g_tuning.log_enabled);

    while (g_ae_running) {
        usleep(AE_TICK_US);
        if (!g_tuning.enabled) continue;

        memset(expo, 0, sizeof(expo));
        if (isp_tunnel(ISP_INNER_GET_EXPOSURE, expo) != 0) continue;

        memset(run_info, 0, sizeof(run_info));
        if (isp_tunnel(ISP_INNER_GET_AE_RUN_INFO, run_info) != 0) continue;

        int      lum      = run_info[0];
        uint32_t hw_exp   = *(uint32_t *)(run_info + 4);
        uint32_t hw_sgain = *(uint32_t *)(run_info + 8);
        uint32_t hw_isp   = *(uint32_t *)(run_info + 12);

        ae_report_stats(lum, hw_exp, hw_sgain, hw_isp);

        if (lum < lum_min) lum_min = lum;
        if (lum > lum_max) lum_max = lum;
        if (hw_exp < exp_min) exp_min = hw_exp;
        if (hw_exp > exp_max) exp_max = hw_exp;
        lum_last = lum;

        if (lum_prev >= 0 && lum != lum_prev) {
            int new_dir = (lum > lum_prev) ? 1 : -1;
            if (dir != 0 && new_dir != dir) reversals++;
            dir = new_dir;
        }
        lum_prev = lum;
        win_n++;

        if (++tick < AE_WINDOW_TICKS) continue;
        tick = 0;

        if (g_tuning.log_enabled) {
            uint32_t priv_exp = ((uint32_t *)expo)[1];
            printf("[ae] window n=%2d  lum[min=%3d max=%3d last=%3d]  "
                   "hw_exp[min=%5u max=%5u]  reversals=%d  sgain=%.1fx isp=%.1fx priv_exp=%u%s\n",
                   win_n, lum_min, lum_max, lum_last, exp_min, exp_max, reversals,
                   hw_sgain/256.0f, hw_isp/256.0f, priv_exp,
                   (reversals >= 4 || lum_max - lum_min >= 100) ? "  <-- HUNTING" : "");
        }

        win_n = 0; lum_min = 256; lum_max = -1; lum_prev = -1;
        exp_min = 0xffffffffu; exp_max = 0; reversals = 0; dir = 0;
    }

    printf("[ae] hardware AE tick stopped\n");
    return NULL;
}

int ae_start(void)
{
    g_ae_running = 1;
    if (pthread_create(&g_ae_tid, NULL, ae_loop, NULL) != 0) {
        perror("[ae] pthread_create");
        g_ae_running = 0;
        return -1;
    }
    return 0;
}

void ae_stop(void)
{
    g_ae_running = 0;
    pthread_join(g_ae_tid, NULL);
}
