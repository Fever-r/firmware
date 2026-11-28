#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>

#include "ak_rtsp.h"
#include "ak_ioctls.h"
#include "isp.h"
#include "ircut.h"
#include "ae.h"
#include "night.h"
#include "control.h"
#include "vi.h"
#include "venc.h"
#include "audio.h"
#include "rtsp.h"
#include "version.h"

static volatile sig_atomic_t g_grab_request = 0;
static volatile sig_atomic_t g_quit_request = 0;
static int                   g_grab_counter = 0;

static void sigusr1_handler(int sig) { (void)sig; g_grab_request = 1; }
static void sigterm_handler(int sig) { (void)sig; g_quit_request = 1; }

int g_cfg_fps           = ENC_FPS;
int g_cfg_gop           = ENC_GOP;
int g_cfg_kbps          = 1536;
int g_cfg_sub_kbps      = 512;
int g_cfg_enable_sub    = 1;
int g_cfg_enable_audio  = 1;
int g_cfg_audio_peer_pb = 0;

int g_isp_fd   = -1;
int g_subdev   = -1;
int g_vid_main = -1;
int g_vid_sub  = -1;
int g_vid_td   = -1;
int g_venc_fd  = -1;
int g_chn0_fd  = -1;
int g_chn1_fd  = -1;

void     *g_venc_virt     = MAP_FAILED;
uint32_t  g_venc_phys     = 0;
void     *g_venc_sub_virt = MAP_FAILED;
uint32_t  g_venc_sub_phys = 0;
int       g_sub_active    = 0;

void     *g_vi_bufs[VI_BUF_COUNT];
uint32_t  g_vi_buf_sizes[VI_BUF_COUNT];

void     *g_vi_sub_bufs[VI_SUB_BUF_COUNT];
uint32_t  g_vi_sub_buf_sizes[VI_SUB_BUF_COUNT];
uint32_t  g_vi_sub_mmap_offsets[VI_SUB_BUF_COUNT];

void     *g_vi_td_bufs[VI_TD_BUF_COUNT];
uint32_t  g_vi_td_buf_sizes[VI_TD_BUF_COUNT];

static int open_isp_vi_devices(void)
{
    g_isp_fd   = open(DEV_ISP,        O_RDWR);
    g_subdev   = open(DEV_SUBDEV,     O_RDWR | O_NONBLOCK);
    g_vid_main = open(DEV_VIDEO_MAIN, O_RDWR | O_NONBLOCK);
    g_vid_sub  = open(DEV_VIDEO_SUB,  O_RDWR | O_NONBLOCK);
    g_vid_td   = open(DEV_VIDEO_TD,   O_RDWR | O_NONBLOCK);

    if (g_isp_fd < 0 || g_subdev < 0 || g_vid_main < 0 || g_vid_sub < 0 || g_vid_td < 0) {
        perror("open_isp_vi_devices");
        return -1;
    }
    printf("[ak_rtsp] ISP/VI devices opened\n");
    return 0;
}

static int open_venc_devices(void)
{
    g_venc_fd = open(DEV_VENC,      O_RDWR);
    g_chn0_fd = open(DEV_VENC_CHN0, O_RDWR | O_NONBLOCK);

    if (g_venc_fd < 0 || g_chn0_fd < 0) {
        perror("open_venc_devices");
        return -1;
    }
    printf("[ak_rtsp] VENC devices opened\n");
    return 0;
}

static void close_devices(void)
{
    int i;
    uint32_t chn0 = 0, chn1 = 1;

    if (g_chn1_fd >= 0) ioctl(g_chn1_fd, VENC_IOCTL_DEACTIVATE, &chn1);
    if (g_chn0_fd >= 0) ioctl(g_chn0_fd, VENC_IOCTL_DEACTIVATE, &chn0);

    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (g_vid_main >= 0) ioctl(g_vid_main, VI_IOCTL_STREAMOFF, &type);
    if (g_vid_sub  >= 0) ioctl(g_vid_sub,  VI_IOCTL_STREAMOFF, &type);
    if (g_vid_td   >= 0) ioctl(g_vid_td,   VI_IOCTL_STREAMOFF, &type);

    for (i = 0; i < VI_BUF_COUNT; i++)
        if (g_vi_bufs[i] && g_vi_bufs[i] != MAP_FAILED)
            munmap(g_vi_bufs[i], g_vi_buf_sizes[i]);

    for (i = 0; i < VI_SUB_BUF_COUNT; i++)
        if (g_vi_sub_bufs[i] && g_vi_sub_bufs[i] != MAP_FAILED)
            munmap(g_vi_sub_bufs[i], g_vi_sub_buf_sizes[i]);

    for (i = 0; i < VI_TD_BUF_COUNT; i++)
        if (g_vi_td_bufs[i] && g_vi_td_bufs[i] != MAP_FAILED)
            munmap(g_vi_td_bufs[i], g_vi_td_buf_sizes[i]);

    audio_stop();

    if (g_venc_sub_virt != MAP_FAILED) munmap(g_venc_sub_virt, SUB_VENC_SIZE);
    if (g_venc_virt     != MAP_FAILED) munmap(g_venc_virt, ENC_VENC_SIZE);
    if (g_chn1_fd  >= 0) close(g_chn1_fd);
    if (g_chn0_fd  >= 0) close(g_chn0_fd);
    if (g_venc_fd  >= 0) close(g_venc_fd);
    if (g_vid_td   >= 0) close(g_vid_td);
    if (g_vid_sub  >= 0) close(g_vid_sub);
    if (g_vid_main >= 0) close(g_vid_main);
    if (g_subdev   >= 0) close(g_subdev);
    if (g_isp_fd   >= 0) close(g_isp_fd);
}

int main(int argc, char **argv)
{
    control_start();

    const char *grab_then_exit = NULL;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--verbose-ae") == 0) {
            ae_set_log_enabled(1);
        } else if (strcmp(argv[i], "--no-sub") == 0) {
            g_cfg_enable_sub = 0;
        } else if (strcmp(argv[i], "--no-audio") == 0) {
            g_cfg_enable_audio = 0;
        } else if (strcmp(argv[i], "--audio-peer-playback") == 0) {
            g_cfg_audio_peer_pb = 1;
        } else if (strcmp(argv[i], "--fps") == 0 && i + 1 < argc) {
            int f = atoi(argv[++i]);
            if (f >= 10 && f <= 30) { g_cfg_fps = f; g_cfg_gop = f * 2; }
        } else if (strcmp(argv[i], "--gop") == 0 && i + 1 < argc) {
            int g = atoi(argv[++i]);
            if (g >= 5 && g <= 120) g_cfg_gop = g;
        } else if (strcmp(argv[i], "--kbps") == 0 && i + 1 < argc) {
            int k = atoi(argv[++i]);
            if (k >= 256 && k <= 6144) g_cfg_kbps = k;
        } else if (strcmp(argv[i], "--sub-kbps") == 0 && i + 1 < argc) {
            int k = atoi(argv[++i]);
            if (k >= 128 && k <= 2048) g_cfg_sub_kbps = k;
        } else if (strcmp(argv[i], "--audio-codec") == 0 && i + 1 < argc) {
            audio_codec_t c;
            if (audio_parse_codec(argv[++i], &c) == 0) audio_set_codec(c);
        } else if (strcmp(argv[i], "--grab-then-exit") == 0 && i + 1 < argc) {
            grab_then_exit = argv[++i];
        }
    }

    print_build_info();
    signal(SIGUSR1, sigusr1_handler);
    signal(SIGINT,  sigterm_handler);
    signal(SIGTERM, sigterm_handler);
    signal(SIGPIPE, SIG_IGN);

    venc_reset_stale_channel();

    if (open_isp_vi_devices()  < 0) goto err;
    if (isp_load_sensor_conf() < 0) goto err;
    if (isp_pipeline_init()    < 0) goto err;
    if (ae_init_isp_params()   < 0) goto err;

    ircut_init();
    if (vi_set_channel_attr()  < 0) goto err;
    if (vi_start_capture()     < 0) goto err;
    if (ae_start()             < 0) goto err;

    if (open_venc_devices()    < 0) goto err;
    if (ioctl(g_chn0_fd, 0x406056c7, 1) < 0)
        perror("VENC_IOCTL_SET_CHN_STATE ch0 (non-fatal)");

    if (venc_create_pool()     < 0) goto err;
    if (venc_create_encoder()  < 0) goto err;
    if (venc_bind_vi()         < 0) goto err;
    if (venc_activate()        < 0) goto err;

    if (venc_init_sub_channel() < 0)
        printf("[ak_rtsp] continuing with main stream only\n");

    night_start();

    if (audio_start() < 0)
        printf("[ak_rtsp] audio: init failed, continuing video-only\n");

    if (grab_then_exit) {
        usleep(300000);
        vi_grab_sub_frame(grab_then_exit);
        night_stop();
        ae_stop();
        control_stop();
        close_devices();
        return 0;
    }

    if (rtsp_pump_start() < 0) goto err;

    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) { perror("socket"); goto err_pump; }

    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in server_addr;
    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family      = AF_INET;
    server_addr.sin_addr.s_addr = INADDR_ANY;
    server_addr.sin_port        = htons(RTSP_SERVER_PORT);

    if (bind(server_fd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0 ||
        listen(server_fd, 5) < 0) {
        perror("bind/listen");
        close(server_fd);
        goto err_pump;
    }

    printf("[ak_rtsp] Listening on port %d (main=/ sub=%s)...\n",
           RTSP_SERVER_PORT, g_sub_active ? "/sub" : "disabled");

    while (!g_quit_request) {
        if (g_grab_request) {
            g_grab_request = 0;
            char path[64];
            snprintf(path, sizeof(path), "/tmp/grab_%04d.yuv", ++g_grab_counter);
            vi_grab_sub_frame(path);
        }

        struct pollfd pfd = { .fd = server_fd, .events = POLLIN };
        int p = poll(&pfd, 1, 200);
        if (p < 0) {
            if (errno == EINTR) continue;
            perror("poll");
            break;
        }
        if (p == 0) continue;

        struct sockaddr_storage client_addr;
        socklen_t addr_len = sizeof(client_addr);
        int client_fd = accept(server_fd, (struct sockaddr *)&client_addr, &addr_len);
        if (client_fd < 0) continue;
        spawn_client_thread(client_fd, &client_addr, addr_len);
    }

    close(server_fd);
    rtsp_pump_stop();
    night_stop();
    ae_stop();
    control_stop();
    close_devices();
    return 0;

err_pump:
    rtsp_pump_stop();
err:
    night_stop();
    ae_stop();
    control_stop();
    close_devices();
    return 1;
}
