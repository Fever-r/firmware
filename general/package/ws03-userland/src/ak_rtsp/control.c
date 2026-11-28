#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <pthread.h>
#include <sys/socket.h>
#include <netinet/in.h>

#include "ae.h"
#include "night.h"
#include "ircut.h"
#include "isp.h"
#include "vi.h"
#include "audio.h"
#include "control.h"

#define CONTROL_PORT 8091

static volatile int    g_control_running;
static pthread_t       g_control_tid;
static pthread_t       g_log_tid;
static int             g_server_fd = -1;

static pthread_mutex_t g_client_lock = PTHREAD_MUTEX_INITIALIZER;
static int             g_client_fd = -1;

static int             g_orig_stdout = -1;
static int             g_log_pipe_r  = -1;

static int g_isp_saturation = 0;
static int g_isp_contrast   = 0;
static int g_isp_brightness = 0;
static int g_isp_sharpness  = 0;
static int g_isp_flip       = 0;
static int g_isp_mirror     = 0;

static int      g_wb_manual = 0;
static uint16_t g_wb_rgain  = 460;
static uint16_t g_wb_ggain  = 256;
static uint16_t g_wb_bgain  = 504;

static void *log_pump(void *arg)
{
    (void)arg;
    char   raw[512];
    char   line[1024];
    size_t line_len = 0;

    for (;;) {
        ssize_t n = read(g_log_pipe_r, raw, sizeof(raw));
        if (n <= 0) break;

        (void)write(g_orig_stdout, raw, (size_t)n);

        for (ssize_t i = 0; i < n; i++) {
            char c = raw[i];
            if (c == '\n') {
                line[line_len] = '\0';
                pthread_mutex_lock(&g_client_lock);
                if (g_client_fd >= 0)
                    dprintf(g_client_fd, "LOG %s\n", line);
                pthread_mutex_unlock(&g_client_lock);
                line_len = 0;
            } else if (line_len < sizeof(line) - 1) {
                line[line_len++] = c;
            }
        }
    }
    return NULL;
}

static void reply(int fd, const char *fmt, ...)
{
    char buf[384];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf) - 2, fmt, ap);
    va_end(ap);
    size_t len = strlen(buf);
    buf[len++] = '\n';
    buf[len]   = '\0';
    pthread_mutex_lock(&g_client_lock);
    (void)write(fd, buf, len);
    pthread_mutex_unlock(&g_client_lock);
}

static const char *night_mode_name(night_override_t m)
{
    switch (m) {
    case NIGHT_MODE_FORCE_DAY:         return "day";
    case NIGHT_MODE_FORCE_NIGHT:       return "night";
    case NIGHT_MODE_FORCE_NIGHT_NO_IR: return "night_no_ir";
    default:                           return "auto";
    }
}

static const char *night_state_str(int st)
{
    if (st == 1) return "night";
    if (st == 2) return "night_no_ir";
    return "day";
}

static int night_mode_parse(const char *s, night_override_t *out)
{
    if (!strcmp(s, "auto"))        { *out = NIGHT_MODE_AUTO;              return 0; }
    if (!strcmp(s, "day"))         { *out = NIGHT_MODE_FORCE_DAY;         return 0; }
    if (!strcmp(s, "night"))       { *out = NIGHT_MODE_FORCE_NIGHT;       return 0; }
    if (!strcmp(s, "night_no_ir")) { *out = NIGHT_MODE_FORCE_NIGHT_NO_IR; return 0; }
    return -1;
}

static const char *ir_led_mode_str(ir_led_mode_t m)
{
    if (m == IR_LED_ON)  return "on";
    if (m == IR_LED_OFF) return "off";
    return "auto";
}

static int ir_led_mode_parse(const char *s, ir_led_mode_t *out)
{
    if (!strcmp(s, "auto")) { *out = IR_LED_AUTO; return 0; }
    if (!strcmp(s, "on"))   { *out = IR_LED_ON;   return 0; }
    if (!strcmp(s, "off"))  { *out = IR_LED_OFF;  return 0; }
    return -1;
}

static void do_list(int fd)
{
    ae_tuning_t    a; ae_get_tuning(&a);
    night_tuning_t n; night_get_tuning(&n);
    int            lum = -1;
    uint32_t       hw_exp = 0, hw_sgain = 0, hw_isp = 0;
    (void)ae_get_last_stats(&lum, &hw_exp, &hw_sgain, &hw_isp);

    reply(fd, "ae.stable_range=%d",       a.stable_range);
    reply(fd, "ae.hold_range=%d",         a.hold_range);
    reply(fd, "ae.speed=%d",              a.speed);
    reply(fd, "ae.exp_max=%d",            a.exp_max);
    reply(fd, "ae.enabled=%d",            a.enabled);
    reply(fd, "ae.log=%d",                a.log_enabled);
    reply(fd, "ae.hw_exp=%u",             (unsigned)hw_exp);
    reply(fd, "ae.lum=%d",                lum);
    reply(fd, "wb.mode=%s",               g_wb_manual ? "manual" : "auto");
    reply(fd, "wb.rgain=%u",              (unsigned)g_wb_rgain);
    reply(fd, "wb.ggain=%u",              (unsigned)g_wb_ggain);
    reply(fd, "wb.bgain=%u",              (unsigned)g_wb_bgain);
    reply(fd, "night.mode=%s",            night_mode_name(n.override));
    reply(fd, "night.state=%s",           night_state_str(night_is_night()));
    reply(fd, "night.trigger_hw_exp=%u",  n.trigger_hw_exp);
    reply(fd, "night.day_hw_exp=%u",      n.day_hw_exp);
    reply(fd, "night.confirm_samples=%d", n.confirm_samples);
    reply(fd, "night.lock_ms=%d",         n.lock_ms);
    reply(fd, "ir.led=%s",                ir_led_mode_str(ircut_get_ir_led_mode()));
    reply(fd, "isp.saturation=%d",        g_isp_saturation);
    reply(fd, "isp.contrast=%d",          g_isp_contrast);
    reply(fd, "isp.brightness=%d",        g_isp_brightness);
    reply(fd, "isp.sharpness=%d",         g_isp_sharpness);
    reply(fd, "isp.flip=%d",              g_isp_flip);
    reply(fd, "isp.mirror=%d",            g_isp_mirror);
    reply(fd, "audio.codec=%s",           audio_codec_name(audio_get_codec()));
    reply(fd, "audio.gain=%d",            audio_get_gain_db());
    reply(fd, "audio.mute=%d",            audio_get_mute());
    reply(fd, ".");
}

static void do_get(int fd, const char *param)
{
    ae_tuning_t    a; ae_get_tuning(&a);
    night_tuning_t n; night_get_tuning(&n);
    int            lum = -1;
    uint32_t       hw_exp = 0, hw_sgain = 0, hw_isp = 0;
    (void)ae_get_last_stats(&lum, &hw_exp, &hw_sgain, &hw_isp);

    if      (!strcmp(param, "ae.stable_range"))       reply(fd, "ae.stable_range=%d", a.stable_range);
    else if (!strcmp(param, "ae.hold_range"))         reply(fd, "ae.hold_range=%d", a.hold_range);
    else if (!strcmp(param, "ae.speed"))              reply(fd, "ae.speed=%d", a.speed);
    else if (!strcmp(param, "ae.exp_max"))            reply(fd, "ae.exp_max=%d", a.exp_max);
    else if (!strcmp(param, "ae.enabled"))            reply(fd, "ae.enabled=%d", a.enabled);
    else if (!strcmp(param, "ae.log"))                reply(fd, "ae.log=%d", a.log_enabled);
    else if (!strcmp(param, "ae.hw_exp"))             reply(fd, "ae.hw_exp=%u", (unsigned)hw_exp);
    else if (!strcmp(param, "ae.lum"))                reply(fd, "ae.lum=%d", lum);
    else if (!strcmp(param, "wb.mode"))               reply(fd, "wb.mode=%s", g_wb_manual ? "manual" : "auto");
    else if (!strcmp(param, "wb.rgain"))              reply(fd, "wb.rgain=%u", (unsigned)g_wb_rgain);
    else if (!strcmp(param, "wb.ggain"))              reply(fd, "wb.ggain=%u", (unsigned)g_wb_ggain);
    else if (!strcmp(param, "wb.bgain"))              reply(fd, "wb.bgain=%u", (unsigned)g_wb_bgain);
    else if (!strcmp(param, "night.mode"))            reply(fd, "night.mode=%s", night_mode_name(n.override));
    else if (!strcmp(param, "night.state"))           reply(fd, "night.state=%s", night_state_str(night_is_night()));
    else if (!strcmp(param, "night.trigger_hw_exp"))  reply(fd, "night.trigger_hw_exp=%u", n.trigger_hw_exp);
    else if (!strcmp(param, "night.day_hw_exp"))      reply(fd, "night.day_hw_exp=%u", n.day_hw_exp);
    else if (!strcmp(param, "night.confirm_samples")) reply(fd, "night.confirm_samples=%d", n.confirm_samples);
    else if (!strcmp(param, "night.lock_ms"))         reply(fd, "night.lock_ms=%d", n.lock_ms);
    else if (!strcmp(param, "ir.led"))                reply(fd, "ir.led=%s", ir_led_mode_str(ircut_get_ir_led_mode()));
    else if (!strcmp(param, "isp.saturation"))        reply(fd, "isp.saturation=%d", g_isp_saturation);
    else if (!strcmp(param, "isp.contrast"))          reply(fd, "isp.contrast=%d", g_isp_contrast);
    else if (!strcmp(param, "isp.brightness"))        reply(fd, "isp.brightness=%d", g_isp_brightness);
    else if (!strcmp(param, "isp.sharpness"))         reply(fd, "isp.sharpness=%d", g_isp_sharpness);
    else if (!strcmp(param, "isp.flip"))              reply(fd, "isp.flip=%d", g_isp_flip);
    else if (!strcmp(param, "isp.mirror"))            reply(fd, "isp.mirror=%d", g_isp_mirror);
    else if (!strcmp(param, "audio.codec"))           reply(fd, "audio.codec=%s", audio_codec_name(audio_get_codec()));
    else if (!strcmp(param, "audio.gain"))            reply(fd, "audio.gain=%d", audio_get_gain_db());
    else if (!strcmp(param, "audio.mute"))            reply(fd, "audio.mute=%d", audio_get_mute());
    else                                              reply(fd, "ERR unknown param %s", param);
}

static void do_set(int fd, const char *param, const char *value)
{
    ae_tuning_t    a; ae_get_tuning(&a);
    night_tuning_t n; night_get_tuning(&n);

    if (!strcmp(param, "ae.stable_range")) {
        a.stable_range = atoi(value); ae_set_tuning(&a);
        reply(fd, "OK ae.stable_range=%d", a.stable_range);
    } else if (!strcmp(param, "ae.hold_range")) {
        a.hold_range = atoi(value); ae_set_tuning(&a);
        reply(fd, "OK ae.hold_range=%d", a.hold_range);
    } else if (!strcmp(param, "ae.speed")) {
        a.speed = atoi(value); ae_set_tuning(&a);
        reply(fd, "OK ae.speed=%d", a.speed);
    } else if (!strcmp(param, "ae.exp_max")) {
        a.exp_max = atoi(value); ae_set_tuning(&a);
        reply(fd, "OK ae.exp_max=%d", a.exp_max);
    } else if (!strcmp(param, "ae.enabled")) {
        a.enabled = atoi(value) ? 1 : 0; ae_set_tuning(&a);
        reply(fd, "OK ae.enabled=%d", a.enabled);
    } else if (!strcmp(param, "ae.log")) {
        a.log_enabled = atoi(value) ? 1 : 0; ae_set_log_enabled(a.log_enabled);
        reply(fd, "OK ae.log=%d", a.log_enabled);
    } else if (!strcmp(param, "wb.mode")) {
        if (!strcmp(value, "manual")) {
            g_wb_manual = 1;
            isp_set_wb_manual(g_wb_rgain, g_wb_ggain, g_wb_bgain);
            reply(fd, "OK wb.mode=manual");
        } else if (!strcmp(value, "auto")) {
            g_wb_manual = 0;
            isp_set_wb_auto(night_is_night() != 0);
            reply(fd, "OK wb.mode=auto");
        } else {
            reply(fd, "ERR wb.mode want auto|manual");
        }
    } else if (!strcmp(param, "wb.rgain") || !strcmp(param, "wb.ggain") || !strcmp(param, "wb.bgain")) {
        int g = atoi(value);
        if (g < 64 || g > 2048) { reply(fd, "ERR wb gain range [64,2048]"); return; }
        if (!strcmp(param, "wb.rgain")) g_wb_rgain = (uint16_t)g;
        else if (!strcmp(param, "wb.ggain")) g_wb_ggain = (uint16_t)g;
        else g_wb_bgain = (uint16_t)g;
        if (g_wb_manual) isp_set_wb_manual(g_wb_rgain, g_wb_ggain, g_wb_bgain);
        reply(fd, "OK %s=%d", param, g);
    } else if (!strcmp(param, "night.mode")) {
        night_override_t m;
        if (night_mode_parse(value, &m) != 0) {
            reply(fd, "ERR invalid night.mode %s", value); return;
        }
        n.override = m; night_set_tuning(&n);
        reply(fd, "OK night.mode=%s", night_mode_name(m));
    } else if (!strcmp(param, "night.trigger_hw_exp")) {
        n.trigger_hw_exp = (uint32_t)strtoul(value, NULL, 10); night_set_tuning(&n);
        reply(fd, "OK night.trigger_hw_exp=%u", n.trigger_hw_exp);
    } else if (!strcmp(param, "night.day_hw_exp")) {
        n.day_hw_exp = (uint32_t)strtoul(value, NULL, 10); night_set_tuning(&n);
        reply(fd, "OK night.day_hw_exp=%u", n.day_hw_exp);
    } else if (!strcmp(param, "night.confirm_samples")) {
        n.confirm_samples = atoi(value); night_set_tuning(&n);
        reply(fd, "OK night.confirm_samples=%d", n.confirm_samples);
    } else if (!strcmp(param, "night.lock_ms")) {
        n.lock_ms = atoi(value); night_set_tuning(&n);
        reply(fd, "OK night.lock_ms=%d", n.lock_ms);
    } else if (!strcmp(param, "ir.led")) {
        ir_led_mode_t m;
        if (ir_led_mode_parse(value, &m) != 0) { reply(fd, "ERR ir.led want auto|on|off"); return; }
        ircut_set_ir_led_mode(m);
        reply(fd, "OK ir.led=%s", ir_led_mode_str(m));
    } else if (!strcmp(param, "isp.saturation")) {
        int v = atoi(value);
        if (v < -50 || v > 50 || isp_set_saturation(v) != 0) { reply(fd, "ERR isp.saturation"); return; }
        g_isp_saturation = v; reply(fd, "OK isp.saturation=%d", v);
    } else if (!strcmp(param, "isp.contrast")) {
        int v = atoi(value);
        if (v < -50 || v > 50 || isp_set_contrast(v) != 0) { reply(fd, "ERR isp.contrast"); return; }
        g_isp_contrast = v; reply(fd, "OK isp.contrast=%d", v);
    } else if (!strcmp(param, "isp.brightness")) {
        int v = atoi(value);
        if (v < -50 || v > 50 || isp_set_brightness(v) != 0) { reply(fd, "ERR isp.brightness"); return; }
        g_isp_brightness = v; reply(fd, "OK isp.brightness=%d", v);
    } else if (!strcmp(param, "isp.sharpness")) {
        int v = atoi(value);
        if (v < -50 || v > 50 || isp_set_sharpness(v) != 0) { reply(fd, "ERR isp.sharpness"); return; }
        g_isp_sharpness = v; reply(fd, "OK isp.sharpness=%d", v);
    } else if (!strcmp(param, "isp.flip")) {
        int v = atoi(value) ? 1 : 0;
        if (isp_set_flip_mirror(v, g_isp_mirror) != 0) { reply(fd, "ERR isp.flip failed"); return; }
        g_isp_flip = v; reply(fd, "OK isp.flip=%d", v);
    } else if (!strcmp(param, "isp.mirror")) {
        int v = atoi(value) ? 1 : 0;
        if (isp_set_flip_mirror(g_isp_flip, v) != 0) { reply(fd, "ERR isp.mirror failed"); return; }
        g_isp_mirror = v; reply(fd, "OK isp.mirror=%d", v);
    } else if (!strcmp(param, "audio.codec")) {
        audio_codec_t c;
        if (audio_parse_codec(value, &c) != 0) { reply(fd, "ERR audio.codec want pcmu|pcma|l16|off"); return; }
        audio_set_codec(c);
        reply(fd, "OK audio.codec=%s", audio_codec_name(c));
    } else if (!strcmp(param, "audio.gain")) {
        int db = atoi(value);
        if (db < -20 || db > 20) { reply(fd, "ERR audio.gain range [-20,20]"); return; }
        audio_set_gain_db(db);
        reply(fd, "OK audio.gain=%d", audio_get_gain_db());
    } else if (!strcmp(param, "audio.mute")) {
        audio_set_mute(atoi(value) ? 1 : 0);
        reply(fd, "OK audio.mute=%d", audio_get_mute());
    } else {
        reply(fd, "ERR unknown param %s", param);
    }
}

static void do_snap(int fd, const char *opt_path)
{
    const char *path = (opt_path && *opt_path) ? opt_path : "/tmp/snap.jpg";
    if (path[0] != '/' || strstr(path, "..") != NULL) {
        reply(fd, "ERR invalid snap path");
        return;
    }
    size_t nbytes = 0;
    int gray = (night_is_night() != 0) ? 1 : 0;
    if (vi_capture_sub_jpeg(path, 78, gray, &nbytes) != 0) {
        reply(fd, "ERR snapshot capture failed");
        return;
    }
    reply(fd, "OK snap=%s bytes=%zu", path, nbytes);
}

static int read_line(int fd, char *buf, size_t cap)
{
    size_t i = 0;
    for (;;) {
        char c;
        ssize_t n = recv(fd, &c, 1, 0);
        if (n <= 0) return -1;
        if (c == '\r') continue;
        if (c == '\n') { buf[i] = '\0'; return (int)i; }
        if (i < cap - 1) buf[i++] = c;
    }
}

static void handle_control_client(int fd)
{
    char line[256];
    for (;;) {
        int n = read_line(fd, line, sizeof(line));
        if (n < 0) return;
        if (n == 0) continue;

        char *save = NULL;
        char *cmd = strtok_r(line, " ", &save);
        if (!cmd) continue;

        if (!strcasecmp(cmd, "LIST")) {
            do_list(fd);
        } else if (!strcasecmp(cmd, "GET")) {
            char *param = strtok_r(NULL, " ", &save);
            if (!param) { reply(fd, "ERR GET requires a param name"); continue; }
            do_get(fd, param);
        } else if (!strcasecmp(cmd, "SET")) {
            char *param = strtok_r(NULL, " ", &save);
            char *value = strtok_r(NULL, " ", &save);
            if (!param || !value) { reply(fd, "ERR SET requires param and value"); continue; }
            do_set(fd, param, value);
        } else if (!strcasecmp(cmd, "SNAP")) {
            char *path = strtok_r(NULL, " ", &save);
            do_snap(fd, path);
        } else {
            reply(fd, "ERR unknown command %s", cmd);
        }
    }
}

static void *control_accept_loop(void *arg)
{
    (void)arg;
    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) { perror("[control] socket"); return NULL; }

    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  /* localhost only: no SET from the LAN */
    addr.sin_port        = htons(CONTROL_PORT);

    if (bind(server_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 ||
        listen(server_fd, 2) < 0) {
        perror("[control] bind/listen");
        close(server_fd);
        return NULL;
    }

    g_server_fd = server_fd;
    printf("[control] tuning server listening on 127.0.0.1:%d\n", CONTROL_PORT);

    while (g_control_running) {
        struct sockaddr_in client_addr;
        socklen_t alen = sizeof(client_addr);
        int fd = accept(server_fd, (struct sockaddr *)&client_addr, &alen);
        if (fd < 0) {
            if (errno == EINTR) continue;
            break;
        }

        pthread_mutex_lock(&g_client_lock);
        if (g_client_fd >= 0) close(g_client_fd);
        g_client_fd = fd;
        pthread_mutex_unlock(&g_client_lock);

        handle_control_client(fd);

        pthread_mutex_lock(&g_client_lock);
        if (g_client_fd == fd) { close(fd); g_client_fd = -1; }
        pthread_mutex_unlock(&g_client_lock);
    }

    return NULL;
}

int control_start(void)
{
    g_orig_stdout = dup(STDOUT_FILENO);
    int pipefd[2];
    if (pipe(pipefd) != 0) { perror("[control] pipe"); return -1; }
    if (dup2(pipefd[1], STDOUT_FILENO) < 0) { perror("[control] dup2"); return -1; }
    close(pipefd[1]);
    g_log_pipe_r = pipefd[0];
    setvbuf(stdout, NULL, _IOLBF, 0);

    if (pthread_create(&g_log_tid, NULL, log_pump, NULL) != 0) return -1;
    g_control_running = 1;
    if (pthread_create(&g_control_tid, NULL, control_accept_loop, NULL) != 0) {
        g_control_running = 0;
        return -1;
    }
    return 0;
}

void control_stop(void)
{
    g_control_running = 0;
    if (g_server_fd >= 0) {
        shutdown(g_server_fd, SHUT_RDWR);
        close(g_server_fd);
        g_server_fd = -1;
    }
    pthread_mutex_lock(&g_client_lock);
    if (g_client_fd >= 0) {
        shutdown(g_client_fd, SHUT_RDWR);
        close(g_client_fd);
        g_client_fd = -1;
    }
    pthread_mutex_unlock(&g_client_lock);
    pthread_join(g_control_tid, NULL);
}
