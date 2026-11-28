#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <stdint.h>
#include <time.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <poll.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdarg.h>
#include <smolrtsp.h>
#include <smolrtsp/types/rtcp.h>
#include <interface99.h>
#include <datatype99.h>

#include "ak_rtsp.h"
#include "ak_ioctls.h"
#include "audio.h"
#include "g711.h"
#include "rtsp.h"

/* FullFdWriter: retries short write() calls on TCP-interleaved sockets (Confirmed fix 2026-11-18) */
typedef int FullFdWriter;
static ssize_t FullFdWriter_write(VSelf, CharSlice99 data) {
    VSELF(FullFdWriter);
    size_t done = 0;
    while (done < data.len) {
        ssize_t n = write(*self, data.ptr + done, data.len - done);
        if (n > 0) { done += (size_t)n; continue; }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd pw = { .fd = *self, .events = POLLOUT };
            if (poll(&pw, 1, 2000) > 0) continue;
        }
        return n < 0 ? n : (ssize_t)done;
    }
    return (ssize_t)done;
}
static void FullFdWriter_lock(VSelf) { VSELF(FullFdWriter); (void)self; }
static void FullFdWriter_unlock(VSelf) { VSELF(FullFdWriter); (void)self; }
static size_t FullFdWriter_filled(VSelf) { VSELF(FullFdWriter); (void)self; return 0; }
static int FullFdWriter_vwritef(VSelf, const char *restrict fmt, va_list ap) {
    VSELF(FullFdWriter);
    return vdprintf(*self, fmt, ap);
}
static int FullFdWriter_writef(VSelf, const char *restrict fmt, ...) {
    VSELF(FullFdWriter);
    va_list ap;
    va_start(ap, fmt);
    const int ret = FullFdWriter_vwritef(self, fmt, ap);
    va_end(ap);
    return ret;
}
impl(SmolRTSP_Writer, FullFdWriter);

/* -------------------------------------------------------------------------
 * Multi-client VENC frame pump & fan-out buffer (Main ch0 + Sub ch1)
 * Keeps DMA hold times minimal and allows concurrent /main + /sub viewers!
 * ------------------------------------------------------------------------- */
#define FANOUT_SLOTS     4
#define MAX_MAIN_FRAME   655360  /* 640 KB max I-frame for 2304x1296 */
#define MAX_SUB_FRAME    163840  /* 160 KB max I-frame for 640x360 */
#define MAX_CLIENTS      4

typedef struct {
    pthread_mutex_t lock;
    uint32_t        write_seq;
    uint8_t        *slot_data[FANOUT_SLOTS];
    size_t          slot_len[FANOUT_SLOTS];
    uint32_t        slot_rtp_ts[FANOUT_SLOTS];
    int             slot_is_idr[FANOUT_SLOTS];
    /* Cached IDR header (SPS+PPS) so newly connected clients don't lack parameter sets */
    uint8_t         sps_pps[256];
    size_t          sps_pps_len;
} ChannelFanout;

static ChannelFanout g_fanout[2];
static volatile int  g_pump_running = 0;
static pthread_t     g_pump_tid;
static volatile int  g_active_clients = 0;

static void cache_sps_pps(ChannelFanout *cf, const uint8_t *data, size_t len)
{
    size_t out_len = 0;
    size_t i = 0;
    while (i + 3 < len) {
        size_t sc = 0;
        if (data[i] == 0 && data[i+1] == 0 && data[i+2] == 0 && data[i+3] == 1) sc = 4;
        else if (data[i] == 0 && data[i+1] == 0 && data[i+2] == 1) sc = 3;
        if (!sc) { i++; continue; }
        size_t ns = i + sc, ne = len;
        for (size_t j = ns; j + 2 < len; j++) {
            if (data[j] == 0 && data[j+1] == 0 && data[j+2] == 1) {
                ne = (j > 0 && data[j-1] == 0) ? j - 1 : j;
                break;
            }
        }
        if (ne > ns) {
            uint8_t nt = data[ns] & 0x1f;
            if ((nt == 7 || nt == 8) && out_len + 4 + (ne - ns) <= sizeof(cf->sps_pps)) {
                cf->sps_pps[out_len++] = 0; cf->sps_pps[out_len++] = 0;
                cf->sps_pps[out_len++] = 0; cf->sps_pps[out_len++] = 1;
                memcpy(cf->sps_pps + out_len, data + ns, ne - ns);
                out_len += (ne - ns);
            }
        }
        i = ne;
    }
    if (out_len > 0) cf->sps_pps_len = out_len;
}

static int poll_one_venc(int chn, int fd, void *ring_virt, uint32_t ring_phys,
                         uint32_t ring_size, size_t slot_cap)
{
    if (fd < 0 || ring_virt == MAP_FAILED) return 0;

    struct venc_stream_req req;
    memset(&req, 0, sizeof(req));
    req.chn_id = (uint32_t)chn;
    req.len    = venc_max_frame_size(chn == 0 ? ENC_WIDTH : SUB_ENC_WIDTH,
                                     chn == 0 ? ENC_HEIGHT : SUB_ENC_HEIGHT);

    if (ioctl(fd, VENC_IOCTL_GET_STREAM, &req) < 0)
        return 0;

    uint32_t off = req.frame_offset - ring_phys;
    uint32_t flen = (uint32_t)req.len;
    ChannelFanout *cf = &g_fanout[chn];

    if (off < ring_size && flen > 0 && flen <= slot_cap) {
        pthread_mutex_lock(&cf->lock);
        uint32_t idx = cf->write_seq % FANOUT_SLOTS;
        uint8_t *dst = cf->slot_data[idx];
        if (off + flen > ring_size) {
            uint32_t first = ring_size - off;
            memcpy(dst, (const char *)ring_virt + off, first);
            memcpy(dst + first, ring_virt, flen - first);
        } else {
            memcpy(dst, (const char *)ring_virt + off, flen);
        }
        uint64_t ms_ts = (uint64_t)req.ts_hi << 32 | (uint64_t)(uint32_t)req.ts_lo;
        cf->slot_len[idx]    = flen;
        cf->slot_rtp_ts[idx] = (uint32_t)(ms_ts * 90);
        cf->slot_is_idr[idx] = (req.frame_type_raw == FRAME_TYPE_I) ? 1 : 0;
        if (cf->slot_is_idr[idx])
            cache_sps_pps(cf, dst, flen);
        cf->write_seq++;
        pthread_mutex_unlock(&cf->lock);
    }

    ioctl(fd, VENC_IOCTL_RELEASE_STREAM, &req);
    return 1;
}

static void *venc_pump_loop(void *arg)
{
    (void)arg;
    while (g_pump_running) {
        int got0 = poll_one_venc(0, g_chn0_fd, g_venc_virt, g_venc_phys, ENC_VENC_SIZE, MAX_MAIN_FRAME);
        int got1 = g_sub_active ? poll_one_venc(1, g_chn1_fd, g_venc_sub_virt, g_venc_sub_phys, SUB_VENC_SIZE, MAX_SUB_FRAME) : 0;
        if (!got0 && !got1)
            usleep(4000);
    }
    return NULL;
}

int rtsp_pump_start(void)
{
    for (int c = 0; c < 2; c++) {
        pthread_mutex_init(&g_fanout[c].lock, NULL);
        g_fanout[c].write_seq = 0;
        g_fanout[c].sps_pps_len = 0;
        size_t cap = (c == 0) ? MAX_MAIN_FRAME : MAX_SUB_FRAME;
        for (int s = 0; s < FANOUT_SLOTS; s++) {
            g_fanout[c].slot_data[s] = malloc(cap);
            if (!g_fanout[c].slot_data[s]) return -1;
        }
    }
    g_pump_running = 1;
    if (pthread_create(&g_pump_tid, NULL, venc_pump_loop, NULL) != 0) {
        g_pump_running = 0;
        return -1;
    }
    return 0;
}

void rtsp_pump_stop(void)
{
    g_pump_running = 0;
    pthread_join(g_pump_tid, NULL);
    for (int c = 0; c < 2; c++) {
        for (int s = 0; s < FANOUT_SLOTS; s++) {
            free(g_fanout[c].slot_data[s]);
            g_fanout[c].slot_data[s] = NULL;
        }
    }
}

/* -------------------------------------------------------------------------
 * Client RTSP session
 * ------------------------------------------------------------------------- */
typedef struct {
    int socket_fd;
    struct sockaddr_storage addr;
    socklen_t addr_len;

    uint64_t session_id;
    bool is_playing;
    int  video_chn; /* 0 = main (2304x1296), 1 = sub (640x360) */

    bool is_tcp;
    int rtp_udp_fd;
    int rtcp_udp_fd;

    SmolRTSP_RtpTransport *rtp_transport;
    SmolRTSP_NalTransport *nal_transport;

    audio_codec_t session_audio_codec;
    SmolRTSP_RtpTransport *audio_rtp_transport;
    int audio_rtp_udp_fd;
    int audio_rtcp_udp_fd;
    uint32_t audio_seq;
    uint32_t audio_rtp_ts;
    bool     audio_ts_init;

    uint32_t video_seq;
    bool     sent_idr;
    time_t   next_rtcp_sr_sec;
} Client;

declImpl(SmolRTSP_Controller, Client);

static void Client_drop(VSelf) {
    VSELF(Client);
    if (self->nal_transport)
        VTABLE(SmolRTSP_NalTransport, SmolRTSP_Droppable).drop(self->nal_transport);
    else if (self->rtp_transport)
        VTABLE(SmolRTSP_RtpTransport, SmolRTSP_Droppable).drop(self->rtp_transport);
    if (self->rtp_udp_fd >= 0) close(self->rtp_udp_fd);
    if (self->rtcp_udp_fd >= 0) close(self->rtcp_udp_fd);

    if (self->audio_rtp_transport)
        VTABLE(SmolRTSP_RtpTransport, SmolRTSP_Droppable).drop(self->audio_rtp_transport);
    if (self->audio_rtp_udp_fd >= 0) close(self->audio_rtp_udp_fd);
    if (self->audio_rtcp_udp_fd >= 0) close(self->audio_rtcp_udp_fd);
}
impl(SmolRTSP_Droppable, Client);

static int select_chn_from_uri(const char *uri)
{
    if ((strstr(uri, "/sub") || strstr(uri, "/stream1") || strstr(uri, "/ch1")) && g_sub_active)
        return 1;
    return 0;
}

static uint8_t audio_pt_for_codec(audio_codec_t c)
{
    if (c == AUDIO_CODEC_PCMU) return 0;
    if (c == AUDIO_CODEC_PCMA) return 8;
    return 97;
}

static int setup_rtp_transport(Client *self, SmolRTSP_Context *ctx, const SmolRTSP_Request *req,
                               uint8_t payload_ty, uint32_t clock_rate,
                               SmolRTSP_RtpTransport **out_transport,
                               int *out_rtp_fd, int *out_rtcp_fd)
{
    CharSlice99 transport_val;
    if (!SmolRTSP_HeaderMap_find(&req->header_map, SMOLRTSP_HEADER_TRANSPORT, &transport_val)) {
        smolrtsp_respond(ctx, SMOLRTSP_STATUS_BAD_REQUEST, "Transport not present");
        return -1;
    }

    SmolRTSP_TransportConfig config;
    if (smolrtsp_parse_transport(&config, transport_val) == -1) {
        smolrtsp_respond(ctx, SMOLRTSP_STATUS_BAD_REQUEST, "Malformed Transport");
        return -1;
    }

    if (config.lower == SmolRTSP_LowerTransport_TCP) {
        ifLet(config.interleaved, SmolRTSP_ChannelPair_Some, interleaved) {
            self->is_tcp = true;
            SmolRTSP_Transport t = smolrtsp_transport_tcp(
                SmolRTSP_Context_get_writer(ctx), interleaved->rtp_channel, 0);
            *out_transport = SmolRTSP_RtpTransport_new(t, payload_ty, clock_rate);
            smolrtsp_header(ctx, SMOLRTSP_HEADER_TRANSPORT,
                "RTP/AVP/TCP;unicast;interleaved=%d-%d",
                (int)interleaved->rtp_channel, (int)interleaved->rtcp_channel);
            return 0;
        }
        smolrtsp_respond(ctx, SMOLRTSP_STATUS_BAD_REQUEST, "interleaved not found");
        return -1;
    } else {
        ifLet(config.client_port, SmolRTSP_PortPair_Some, client_port) {
            self->is_tcp = false;
            void *ip = smolrtsp_sockaddr_ip((struct sockaddr *)&self->addr);
            *out_rtp_fd = smolrtsp_dgram_socket(self->addr.ss_family, ip, client_port->rtp_port);
            if (*out_rtp_fd < 0) {
                smolrtsp_respond_internal_error(ctx);
                return -1;
            }
            *out_rtcp_fd = smolrtsp_dgram_socket(self->addr.ss_family, ip, client_port->rtcp_port);

            struct sockaddr_storage local_addr;
            socklen_t local_len = sizeof(local_addr);
            uint16_t local_rtp_port = 0, local_rtcp_port = 0;
            if (getsockname(*out_rtp_fd, (struct sockaddr *)&local_addr, &local_len) == 0)
                local_rtp_port = ntohs(((struct sockaddr_in *)&local_addr)->sin_port);
            if (*out_rtcp_fd >= 0 &&
                getsockname(*out_rtcp_fd, (struct sockaddr *)&local_addr, &local_len) == 0)
                local_rtcp_port = ntohs(((struct sockaddr_in *)&local_addr)->sin_port);

            SmolRTSP_Transport t = smolrtsp_transport_udp(*out_rtp_fd);
            *out_transport = SmolRTSP_RtpTransport_new(t, payload_ty, clock_rate);
            smolrtsp_header(ctx, SMOLRTSP_HEADER_TRANSPORT,
                "RTP/AVP/UDP;unicast;client_port=%u-%u;server_port=%u-%u",
                client_port->rtp_port, client_port->rtcp_port,
                local_rtp_port, local_rtcp_port);
            return 0;
        }
        smolrtsp_respond(ctx, SMOLRTSP_STATUS_BAD_REQUEST, "client_port not found");
        return -1;
    }
}

static void Client_options(VSelf, SmolRTSP_Context *ctx, const SmolRTSP_Request *req) {
    VSELF(Client); (void)self; (void)req;
    smolrtsp_header(ctx, SMOLRTSP_HEADER_PUBLIC, "DESCRIBE, SETUP, PLAY, TEARDOWN");
    smolrtsp_respond_ok(ctx);
}

static void Client_describe(VSelf, SmolRTSP_Context *ctx, const SmolRTSP_Request *req) {
    VSELF(Client);
    const char *uri = CharSlice99_alloca_c_str(req->start_line.uri);
    self->video_chn = select_chn_from_uri(uri);
    self->session_audio_codec = audio_get_codec();

    const char *prof_lvl = (self->video_chn == 0) ? "4D0032" : "4D001F";
    char audio_sdp[256] = "";
    if (self->session_audio_codec == AUDIO_CODEC_PCMU) {
        snprintf(audio_sdp, sizeof(audio_sdp),
            "m=audio 0 RTP/AVP 0\r\nc=IN IP4 0.0.0.0\r\na=rtpmap:0 PCMU/%d\r\na=control:streamid=1\r\n",
            AUDIO_SAMPLE_RATE);
    } else if (self->session_audio_codec == AUDIO_CODEC_PCMA) {
        snprintf(audio_sdp, sizeof(audio_sdp),
            "m=audio 0 RTP/AVP 8\r\nc=IN IP4 0.0.0.0\r\na=rtpmap:8 PCMA/%d\r\na=control:streamid=1\r\n",
            AUDIO_SAMPLE_RATE);
    } else if (self->session_audio_codec == AUDIO_CODEC_L16) {
        snprintf(audio_sdp, sizeof(audio_sdp),
            "m=audio 0 RTP/AVP 97\r\nc=IN IP4 0.0.0.0\r\na=rtpmap:97 L16/%d/%d\r\na=control:streamid=1\r\n",
            AUDIO_SAMPLE_RATE, AUDIO_CHANNELS);
    }

    char sdp_buf[768];
    snprintf(sdp_buf, sizeof(sdp_buf),
        "v=0\r\n"
        "o=- %llu %llu IN IP4 0.0.0.0\r\n"
        "s=ak_rtsp_ws03_ch%d\r\n"
        "t=0 0\r\n"
        "m=video 0 RTP/AVP 96\r\n"
        "c=IN IP4 0.0.0.0\r\n"
        "a=rtpmap:96 H264/90000\r\n"
        "a=fmtp:96 packetization-mode=1;profile-level-id=%s\r\n"
        "a=control:streamid=0\r\n"
        "%s",
        (unsigned long long)time(NULL), (unsigned long long)time(NULL),
        self->video_chn, prof_lvl, audio_sdp);

    smolrtsp_header(ctx, SMOLRTSP_HEADER_CONTENT_TYPE, "application/sdp");
    smolrtsp_body(ctx, CharSlice99_from_str(sdp_buf));
    smolrtsp_respond_ok(ctx);
}

static void Client_setup(VSelf, SmolRTSP_Context *ctx, const SmolRTSP_Request *req) {
    VSELF(Client);
    const char *uri = CharSlice99_alloca_c_str(req->start_line.uri);
    bool is_audio = strstr(uri, "streamid=1") != NULL;

    if (is_audio) {
        uint8_t pt = audio_pt_for_codec(self->session_audio_codec);
        if (setup_rtp_transport(self, ctx, req, pt, AUDIO_SAMPLE_RATE,
                                &self->audio_rtp_transport,
                                &self->audio_rtp_udp_fd, &self->audio_rtcp_udp_fd) < 0)
            return;
    } else {
        if (!strstr(uri, "streamid=0"))
            self->video_chn = select_chn_from_uri(uri);
        if (setup_rtp_transport(self, ctx, req, 96, 90000,
                                &self->rtp_transport, &self->rtp_udp_fd, &self->rtcp_udp_fd) < 0)
            return;
        self->nal_transport = SmolRTSP_NalTransport_new(self->rtp_transport);
    }

    if (self->session_id == 0) self->session_id = (uint64_t)rand() + 1;
    smolrtsp_header(ctx, SMOLRTSP_HEADER_SESSION, "%llu", (unsigned long long)self->session_id);
    smolrtsp_respond_ok(ctx);
}

static void Client_play(VSelf, SmolRTSP_Context *ctx, const SmolRTSP_Request *req) {
    VSELF(Client); (void)req;
    self->is_playing = true;
    self->sent_idr   = false;
    self->video_seq  = 0;
    self->audio_seq  = 0;
    smolrtsp_header(ctx, SMOLRTSP_HEADER_RANGE, "npt=now-");
    smolrtsp_respond_ok(ctx);
}

static void Client_teardown(VSelf, SmolRTSP_Context *ctx, const SmolRTSP_Request *req) {
    VSELF(Client); (void)req;
    self->is_playing = false;
    smolrtsp_respond_ok(ctx);
}

static void Client_unknown(VSelf, SmolRTSP_Context *ctx, const SmolRTSP_Request *req) {
    VSELF(Client); (void)self; (void)req;
    smolrtsp_respond(ctx, SMOLRTSP_STATUS_METHOD_NOT_ALLOWED, "Method Not Allowed");
}

static SmolRTSP_ControlFlow Client_before(VSelf, SmolRTSP_Context *ctx, const SmolRTSP_Request *req) {
    VSELF(Client); (void)self; (void)ctx; (void)req;
    return SmolRTSP_ControlFlow_Continue;
}

static void Client_after(VSelf, ssize_t ret, SmolRTSP_Context *ctx, const SmolRTSP_Request *req) {
    VSELF(Client); (void)self; (void)ctx; (void)req; (void)ret;
}

impl(SmolRTSP_Controller, Client);

static int send_frame_nalus(Client *client, uint8_t *data, size_t len, uint32_t timestamp)
{
    size_t i = 0;
    while (i + 3 < len) {
        size_t sc = 0;
        if (data[i] == 0 && data[i+1] == 0 && data[i+2] == 0 && data[i+3] == 1) sc = 4;
        else if (data[i] == 0 && data[i+1] == 0 && data[i+2] == 1) sc = 3;

        if (sc > 0) {
            size_t ns = i + sc, ne = len;
            for (size_t j = ns; j + 2 < len; j++) {
                if (data[j] == 0 && data[j+1] == 0 && data[j+2] == 1) {
                    ne = (j > 0 && data[j-1] == 0) ? j - 1 : j;
                    break;
                }
            }
            size_t nalu_len = ne - ns;
            if (nalu_len > 0) {
                uint8_t nalu_type = data[ns] & 0x1F;
                SmolRTSP_H264NalHeader h264_hdr = SmolRTSP_H264NalHeader_parse(data[ns]);
                SmolRTSP_NalUnit nalu = {
                    .header  = SmolRTSP_NalHeader_H264(h264_hdr),
                    .payload = U8Slice99_new(data + ns + 1, nalu_len - 1),
                };
                bool is_vcl = (nalu_type >= 1 && nalu_type <= 5);
                errno = 0;
                if (SmolRTSP_NalTransport_send_packet(
                        client->nal_transport,
                        SmolRTSP_RtpTimestamp_Raw(timestamp),
                        is_vcl, nalu) == -1)
                    return -1;
            }
            i = ne;
        } else {
            i++;
        }
    }
    return 0;
}

static int send_next_video_frame(Client *client, uint8_t *scratch, size_t scratch_cap)
{
    if (!client->nal_transport) return 0;
    ChannelFanout *cf = &g_fanout[client->video_chn];

    size_t   flen = 0, hdr_len = 0;
    uint32_t rtp_ts = 0;
    int      is_idr = 0;
    uint8_t  hdr[256];

    pthread_mutex_lock(&cf->lock);
    uint32_t w = cf->write_seq;
    if (client->video_seq == 0 && w > 0) {
        /* Seek back within available slots to find the most recent IDR for instant start! */
        uint32_t earliest = (w > FANOUT_SLOTS) ? (w - FANOUT_SLOTS) : 0;
        client->video_seq = w - 1;
        for (uint32_t s = w; s > earliest; s--) {
            if (cf->slot_is_idr[(s - 1) % FANOUT_SLOTS]) {
                client->video_seq = s - 1;
                break;
            }
        }
    }
    if (client->video_seq < w) {
        if (w - client->video_seq > FANOUT_SLOTS)
            client->video_seq = w - 1;
        uint32_t idx = client->video_seq % FANOUT_SLOTS;
        if (cf->slot_len[idx] <= scratch_cap) {
            flen   = cf->slot_len[idx];
            rtp_ts = cf->slot_rtp_ts[idx];
            is_idr = cf->slot_is_idr[idx];
            memcpy(scratch, cf->slot_data[idx], flen);
            if (!client->sent_idr && !is_idr && cf->sps_pps_len > 0) {
                hdr_len = cf->sps_pps_len;
                memcpy(hdr, cf->sps_pps, hdr_len);
            }
        }
        client->video_seq++;
    }
    pthread_mutex_unlock(&cf->lock);

    if (flen == 0) return 0;
    if (is_idr) client->sent_idr = true;
    if (!client->sent_idr && hdr_len > 0) {
        if (send_frame_nalus(client, hdr, hdr_len, rtp_ts) < 0) return -1;
        client->sent_idr = true;
    }
    if (send_frame_nalus(client, scratch, flen, rtp_ts) < 0) return -1;
    return 1;
}

static int send_next_audio_frame(Client *client)
{
    if (!client->audio_rtp_transport || client->session_audio_codec == AUDIO_CODEC_OFF)
        return 0;

    int16_t pcm[AUDIO_PERIOD_SAMPLES];
    size_t n_samples = 0;
    int got = audio_read_seq(&client->audio_seq, pcm, AUDIO_PERIOD_SAMPLES, &n_samples);
    if (got <= 0) return 0;

    if (!client->audio_ts_init) {
        client->audio_rtp_ts = (uint32_t)rand();
        client->audio_ts_init = true;
    }

    uint8_t wire[AUDIO_PERIOD_SAMPLES * 2];
    size_t wire_len = 0;
    if (client->session_audio_codec == AUDIO_CODEC_PCMU) {
        g711_encode(0, pcm, wire, n_samples);
        wire_len = n_samples;
    } else if (client->session_audio_codec == AUDIO_CODEC_PCMA) {
        g711_encode(1, pcm, wire, n_samples);
        wire_len = n_samples;
    } else {
        uint16_t *net = (uint16_t *)wire;
        for (size_t i = 0; i < n_samples; i++)
            net[i] = htons((uint16_t)pcm[i]);
        wire_len = n_samples * 2;
    }

    U8Slice99 payload = U8Slice99_new(wire, wire_len);
    if (SmolRTSP_RtpTransport_send_packet(
            client->audio_rtp_transport, SmolRTSP_RtpTimestamp_Raw(client->audio_rtp_ts),
            true, U8Slice99_empty(), payload) == -1)
        return -1;

    client->audio_rtp_ts += (uint32_t)n_samples;
    return 1;
}

#define RTCP_SR_INTERVAL_SEC 5
static void send_one_rtcp_sr(SmolRTSP_RtpTransport *transport, int rtcp_fd) {
    if (!transport || rtcp_fd < 0) return;
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    uint32_t ntp_sec  = (uint32_t)ts.tv_sec + 2208988800u;
    uint32_t ntp_frac = (uint32_t)(((uint64_t)ts.tv_nsec << 32) / 1000000000ull);

    SmolRTSP_RtcpSr sr = {
        .padding     = false,
        .rc          = 0,
        .ssrc        = SmolRTSP_RtpTransport_ssrc(transport),
        .ntp_sec     = htonl(ntp_sec),
        .ntp_frac    = htonl(ntp_frac),
        .rtp_ts      = htonl(SmolRTSP_RtpTransport_last_rtp_ts(transport)),
        .pkt_count   = htonl(SmolRTSP_RtpTransport_pkt_count(transport)),
        .octet_count = htonl(SmolRTSP_RtpTransport_octet_count(transport)),
    };
    uint8_t buf[SMOLRTSP_RTCP_SR_SIZE_BASE];
    (void)write(rtcp_fd, SmolRTSP_RtcpSr_serialize(sr, buf), sizeof(buf));
}

static void send_rtcp_reports(Client *client) {
    time_t now = time(NULL);
    if (now < client->next_rtcp_sr_sec) return;
    client->next_rtcp_sr_sec = now + RTCP_SR_INTERVAL_SEC;
    send_one_rtcp_sr(client->rtp_transport, client->rtcp_udp_fd);
    send_one_rtcp_sr(client->audio_rtp_transport, client->audio_rtcp_udp_fd);
}

void handle_client(int client_fd, struct sockaddr_storage *client_addr, socklen_t addr_len)
{
    int flags = fcntl(client_fd, F_GETFL, 0);
    fcntl(client_fd, F_SETFL, flags | O_NONBLOCK);

    Client client;
    memset(&client, 0, sizeof(client));
    client.socket_fd         = client_fd;
    memcpy(&client.addr, client_addr, addr_len);
    client.addr_len          = addr_len;
    client.rtp_udp_fd        = -1;
    client.rtcp_udp_fd       = -1;
    client.audio_rtp_udp_fd  = -1;
    client.audio_rtcp_udp_fd = -1;

    uint8_t *scratch = malloc(MAX_MAIN_FRAME);
    if (!scratch) { close(client_fd); return; }

    SmolRTSP_Controller controller = DYN(Client, SmolRTSP_Controller, &client);
    SmolRTSP_Writer writer = DYN(FullFdWriter, SmolRTSP_Writer, &client_fd);

    char buf[4096];
    size_t buf_len = 0;

    while (client_fd >= 0) {
        struct pollfd pfd = { .fd = client_fd, .events = POLLIN };
        int poll_ret = poll(&pfd, 1, client.is_playing ? 0 : 5000);
        if (poll_ret < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (poll_ret > 0) {
            ssize_t n = recv(client_fd, buf + buf_len, sizeof(buf) - buf_len - 1, 0);
            if (n < 0) {
                if (errno != EAGAIN && errno != EWOULDBLOCK) break;
            } else if (n == 0) {
                break;
            } else {
                buf_len += (size_t)n;
                buf[buf_len] = '\0';

                /* Strip interleaved RTCP packets ($ <ch> <len_hi> <len_lo> ...) before RTSP parser */
                while (buf_len > 0 && (uint8_t)buf[0] == 0x24) {
                    if (buf_len < 4) break;
                    size_t pkt_len = 4 + (((size_t)(uint8_t)buf[2] << 8) | (uint8_t)buf[3]);
                    if (buf_len < pkt_len) break;
                    memmove(buf, buf + pkt_len, buf_len - pkt_len);
                    buf_len -= pkt_len;
                }

                if (buf_len > 0 && (uint8_t)buf[0] != 0x24) {
                    SmolRTSP_Request req = SmolRTSP_Request_uninit();
                    CharSlice99 input = CharSlice99_new(buf, buf_len);
                    SmolRTSP_ParseResult res = SmolRTSP_Request_parse(&req, input);
                    bool should_consume = false;
                    size_t bytes_to_consume = 0;

                    match(res) {
                        of(SmolRTSP_ParseResult_Success, status) {
                            match(*status) {
                                of(SmolRTSP_ParseStatus_Complete, offset) {
                                    should_consume = true;
                                    bytes_to_consume = *offset;
                                }
                                otherwise {}
                            }
                        }
                        of(SmolRTSP_ParseResult_Failure, err) {
                            (void)err;
                            buf_len = 0;
                        }
                    }

                    if (should_consume) {
                        bool was_teardown = CharSlice99_primitive_eq(
                            req.start_line.method, CharSlice99_from_str("TEARDOWN"));
                        smolrtsp_dispatch(writer, controller, &req);
                        if (bytes_to_consume < buf_len) {
                            memmove(buf, buf + bytes_to_consume, buf_len - bytes_to_consume);
                            buf_len -= bytes_to_consume;
                        } else {
                            buf_len = 0;
                        }
                        if (was_teardown) break;
                    }
                }
            }
        }

        if (client.is_playing) {
            int vr = send_next_video_frame(&client, scratch, MAX_MAIN_FRAME);
            int ar = send_next_audio_frame(&client);
            if (vr < 0 || ar < 0) break;
            send_rtcp_reports(&client);
            if (vr == 0 && ar == 0) usleep(3000);
        }
    }

    free(scratch);
    VCALL(DYN(Client, SmolRTSP_Droppable, &client), drop);
    close(client_fd);
}

struct client_arg {
    int fd;
    struct sockaddr_storage addr;
    socklen_t len;
};

static void *client_thread_entry(void *p)
{
    struct client_arg *ca = (struct client_arg *)p;
    handle_client(ca->fd, &ca->addr, ca->len);
    free(ca);
    __sync_fetch_and_sub(&g_active_clients, 1);
    return NULL;
}

void spawn_client_thread(int client_fd, struct sockaddr_storage *client_addr, socklen_t addr_len)
{
    if (__sync_fetch_and_add(&g_active_clients, 1) >= MAX_CLIENTS) {
        __sync_fetch_and_sub(&g_active_clients, 1);
        close(client_fd);
        return;
    }
    struct client_arg *ca = malloc(sizeof(*ca));
    if (!ca) {
        __sync_fetch_and_sub(&g_active_clients, 1);
        close(client_fd);
        return;
    }
    ca->fd  = client_fd;
    ca->addr = *client_addr;
    ca->len = addr_len;

    pthread_t tid;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_attr_setstacksize(&attr, 262144);
    if (pthread_create(&tid, &attr, client_thread_entry, ca) != 0) {
        free(ca);
        __sync_fetch_and_sub(&g_active_clients, 1);
        close(client_fd);
    }
    pthread_attr_destroy(&attr);
}
