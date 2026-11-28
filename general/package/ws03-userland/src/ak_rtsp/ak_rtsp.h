#pragma once
/* Shared constants, device paths, and global state for ak_rtsp v2 (WS03). */

#include <stdint.h>
#include <stdbool.h>
#include <sys/mman.h>

/* -------------------------------------------------------------------------
 * Device paths
 * ------------------------------------------------------------------------- */
#define DEV_ISP          "/dev/isp-param-0"
#define DEV_SUBDEV       "/dev/v4l-subdev0"
#define DEV_VIDEO_MAIN   "/dev/video-0-0"
#define DEV_VIDEO_SUB    "/dev/video-0-1"
#define DEV_VIDEO_TD     "/dev/video-0-2"
#define DEV_VENC         "/dev/venc"
#define DEV_VENC_CHN0    "/dev/venc-chn0"
#define DEV_VENC_CHN1    "/dev/venc-chn1"
#define SENSOR_ISP_CONF  "/tmp/sensor_isp.conf"
#define DEV_PCM_CAPTURE  "/dev/pcmC0D0c"
#define DEV_PCM_PLAYBACK "/dev/pcmC0D0p"
#define DEV_PCM_LOOPBACK "/dev/pcmC0D0l"

/* -------------------------------------------------------------------------
 * Main & Sub channel encoding parameters (WS03: SC3B2AQ / sc4336 2304x1296)
 * ------------------------------------------------------------------------- */
#define ENC_WIDTH        2304
#define ENC_HEIGHT       1296
/* Confirmed by sensor_sc3b2aq.ko fcn.08000508 (sc4336_fps_to_vts): VTS = 42000 / fps */
#define SENSOR_BASE_VTS  1400
#define SENSOR_BASE_FPS  30
#define SENSOR_VTS(fps)  (SENSOR_BASE_VTS * SENSOR_BASE_FPS / (fps))

#define ENC_FPS          15
#define ENC_GOP          30
#define ENC_VENC_SIZE    1119744
#define ENC_RING_SIZE    4120384

#define SUB_ENC_WIDTH    640
#define SUB_ENC_HEIGHT   360
#define SUB_VENC_SIZE    393216   /* 384 KB ext bitstream ring for 640x360 */
#define SUB_RING_SIZE    1572864  /* fallback DMA ring size */

#define VI_BUF_COUNT     1
#define RTSP_SERVER_PORT 554

/* Runtime startup config (defined in main.c) */
extern int g_cfg_fps;
extern int g_cfg_gop;
extern int g_cfg_kbps;
extern int g_cfg_sub_kbps;
extern int g_cfg_enable_sub;
extern int g_cfg_enable_audio;
extern int g_cfg_audio_peer_pb;

/* Global device file descriptors (defined in main.c) */
extern int g_isp_fd;
extern int g_subdev;
extern int g_vid_main;
extern int g_vid_sub;
extern int g_vid_td;
extern int g_venc_fd;
extern int g_chn0_fd;
extern int g_chn1_fd;

/* VENC DMA state */
extern void     *g_venc_virt;
extern uint32_t  g_venc_phys;
extern void     *g_venc_sub_virt;
extern uint32_t  g_venc_sub_phys;
extern int       g_sub_active;

/* VI capture buffer state */
extern void     *g_vi_bufs[VI_BUF_COUNT];
extern uint32_t  g_vi_buf_sizes[VI_BUF_COUNT];

#define VI_SUB_BUF_COUNT 2
extern void     *g_vi_sub_bufs[VI_SUB_BUF_COUNT];
extern uint32_t  g_vi_sub_buf_sizes[VI_SUB_BUF_COUNT];
extern uint32_t  g_vi_sub_mmap_offsets[VI_SUB_BUF_COUNT];

#define VI_TD_BUF_COUNT  2
extern void     *g_vi_td_bufs[VI_TD_BUF_COUNT];
extern uint32_t  g_vi_td_buf_sizes[VI_TD_BUF_COUNT];
