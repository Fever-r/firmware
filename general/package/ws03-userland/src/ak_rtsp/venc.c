#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <stddef.h>

#include "ak_rtsp.h"
#include "ak_ioctls.h"
#include "venc.h"

static void reset_one_channel(const char *dev, uint32_t chn_id)
{
    int fd = open(dev, O_RDWR | O_NONBLOCK);
    if (fd < 0) return;
    int ret = ioctl(fd, VENC_IOCTL_DEACTIVATE, &chn_id);
    printf("[ak_rtsp] venc_reset_stale(%s ch%u): ret=%d errno=%d\n", dev, chn_id, ret, errno);
    close(fd);
}

void venc_reset_stale_channel(void)
{
    reset_one_channel(DEV_VENC_CHN0, 0);
    reset_one_channel(DEV_VENC_CHN1, 1);
}

static uint32_t venc_query_ring_pool_size_wh(uint16_t w, uint16_t h, uint32_t fallback)
{
    uint32_t buf[21];
    memset(buf, 0, sizeof(buf));

    buf[0] = H264_PROFILE_IDC_MAIN;
    buf[1] = 1;
    ((uint16_t *)buf)[4] = w;
    ((uint16_t *)buf)[5] = h;
    ((uint16_t *)buf)[6] = 60;
    ((uint16_t *)buf)[7] = 0;
    ((uint8_t  *)buf)[28] = 1;
    ((uint8_t  *)buf)[29] = 1;
    ((uint8_t  *)buf)[32] = 40;

    if (ioctl(g_venc_fd, VENC_IOCTL_QUERY_DMA, buf) < 0) {
        perror("VENC_IOCTL_QUERY_DMA");
        return fallback;
    }

    uint32_t count = buf[0];
    if (count == 0 || count > 20) return fallback;

    uint32_t pool_size = 0;
    for (uint32_t i = 0; i < count; i++) {
        uint32_t sz      = buf[1 + i];
        uint32_t aligned = (sz + 31u) & ~31u;
        pool_size += aligned;
    }
    printf("[ak_rtsp] QUERY_DMA(%ux%u): %u blocks, ring=%u bytes\n", w, h, count, pool_size);
    return pool_size;
}

int venc_create_pool(void)
{
    uint32_t ring_size = venc_query_ring_pool_size_wh(ENC_WIDTH, ENC_HEIGHT, ENC_RING_SIZE);
    struct venc_dma_pool_desc pool;

    memset(&pool, 0, sizeof(pool));
    pool.create      = 1;
    pool.is_external = 0;
    pool.pool_size   = ring_size;
    if (ioctl(g_chn0_fd, VENC_IOCTL_CREATE_POOL, &pool) < 0) {
        perror("VENC_IOCTL_CREATE_POOL ring ch0");
        return -1;
    }

    memset(&pool, 0, sizeof(pool));
    pool.create      = 1;
    pool.is_external = 1;
    pool.pool_size   = ENC_VENC_SIZE;
    if (ioctl(g_chn0_fd, VENC_IOCTL_CREATE_POOL, &pool) < 0) {
        perror("VENC_IOCTL_CREATE_POOL ext ch0");
        return -1;
    }

    g_venc_phys = pool.phys_base;
    g_venc_virt = mmap(NULL, ENC_VENC_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, g_chn0_fd, 0);
    if (g_venc_virt == MAP_FAILED) {
        perror("mmap venc ch0");
        return -1;
    }
    printf("[ak_rtsp] venc ch0 DMA virt=%p kv_base=0x%08x phys=0x%08x\n",
           g_venc_virt, g_venc_phys, pool.phys_base2);
    return 0;
}

/* CREATE_ENC with the package-module number (100-byte struct) first; on ENOTTY retry the vendor-module number
 * (the kernel copies only the first 96 bytes there, so the same buffer works). Prints which one was used. */
static int venc_create_enc_ioctl(int fd, struct venc_create_enc_req *req)
{
    if (ioctl(fd, VENC_IOCTL_CREATE_ENC_V2, req) == 0) {
        printf("[ak_rtsp] CREATE_ENC chn%d: used 0x%08x (100-byte struct, package modules)\n",
               req->chn_id, (unsigned)VENC_IOCTL_CREATE_ENC_V2);
        return 0;
    }
    if (errno != ENOTTY) return -1;
    if (ioctl(fd, VENC_IOCTL_CREATE_ENC, req) == 0) {
        printf("[ak_rtsp] CREATE_ENC chn%d: used 0x%08x (96-byte struct, vendor modules; 0x%08x gave ENOTTY)\n",
               req->chn_id, (unsigned)VENC_IOCTL_CREATE_ENC, (unsigned)VENC_IOCTL_CREATE_ENC_V2);
        return 0;
    }
    return -1;
}

int venc_create_encoder(void)
{
    struct venc_create_enc_req req;
    memset(&req, 0, sizeof(req));

    req.chn_id               = 0;
    req.enc.codec_type_code  = H264_PROFILE_IDC_MAIN;
    req.enc.chroma_mode      = 1;
    req.enc.width            = ENC_WIDTH;
    req.enc.height           = ENC_HEIGHT;
    req.enc.rc_mode          = VENC_RC_VBRP;
    req.enc.fps              = (uint16_t)(g_cfg_fps > 0 ? g_cfg_fps : ENC_FPS);
    req.enc.goplen           = (uint16_t)(g_cfg_gop > 0 ? g_cfg_gop : ENC_GOP);
    req.enc.max_fps          = 0;
    req.enc.enc_level        = 50;  /* WS03 fix: H.264 Level 5.0 for 2304x1296 (stock 4D0032) */
    req.enc.qp_or_kbps       = 28;
    req.enc.qp2              = 43;
    req.enc.max_kbps_vbrp    = (uint16_t)(g_cfg_kbps > 0 ? g_cfg_kbps : 1536);
    req.enc.initqp_vbrp      = 99;
    req.smart.smart_mode     = 0;
    req.smart.smart_goplen   = 100;
    req.smart.smart_quality  = 50;
    req.rc_flag              = 1;
    req.rc.cub_size          = 0;
    req.rc.minqp             = 28;
    req.rc.maxqp             = 43;
    req.rc.srd_threshold     = 128;
    req.rc.flag              = 1;
    req.rc.flag2             = 40;

    printf("[ak_rtsp] ch0 CREATE_ENC (%ux%u @%ufps gop=%u kbps=%u L5.0)...\n",
           req.enc.width, req.enc.height, req.enc.fps, req.enc.goplen, req.enc.max_kbps_vbrp);
    if (venc_create_enc_ioctl(g_chn0_fd, &req) < 0) {
        perror("VENC_IOCTL_CREATE_ENC ch0");
        return -1;
    }
    return 0;
}

int venc_bind_vi(void)
{
    struct venc_bind_vi_req bind;
    memset(&bind, 0, sizeof(bind));
    bind.venc_chn_id   = 0;
    bind.vi_chn_packed = 0;
    bind.param0        = ENC_WIDTH;
    bind.param1        = ENC_HEIGHT;
    bind.encode_mode   = 1;

    if (ioctl(g_chn0_fd, VENC_IOCTL_BIND_VI_CHN, &bind) < 0) {
        perror("VENC_IOCTL_BIND_VI_CHN ch0");
        return -1;
    }
    return 0;
}

int venc_activate(void)
{
    uint32_t chn_id = 0;
    if (ioctl(g_chn0_fd, VENC_IOCTL_ACTIVATE, &chn_id) < 0) {
        perror("VENC_IOCTL_ACTIVATE ch0");
        return -1;
    }
    printf("[ak_rtsp] ch0 ACTIVATE OK\n");
    return 0;
}

int venc_init_sub_channel(void)
{
    if (!g_cfg_enable_sub) {
        printf("[ak_rtsp] sub-stream disabled via config\n");
        return 0;
    }
    g_chn1_fd = open(DEV_VENC_CHN1, O_RDWR | O_NONBLOCK);
    if (g_chn1_fd < 0) {
        perror("open /dev/venc-chn1 (sub-stream unavailable)");
        return -1;
    }

    if (ioctl(g_chn1_fd, 0x406056c7, 1) < 0)
        perror("SET_CHN_STATE ch1 (non-fatal)");

    uint32_t ring_size = venc_query_ring_pool_size_wh(SUB_ENC_WIDTH, SUB_ENC_HEIGHT, SUB_RING_SIZE);
    struct venc_dma_pool_desc pool;
    memset(&pool, 0, sizeof(pool));
    pool.create      = 1;
    pool.is_external = 0;
    pool.pool_size   = ring_size;
    if (ioctl(g_chn1_fd, VENC_IOCTL_CREATE_POOL, &pool) < 0) {
        perror("CREATE_POOL ring ch1");
        goto fail;
    }

    memset(&pool, 0, sizeof(pool));
    pool.create      = 1;
    pool.is_external = 1;
    pool.pool_size   = SUB_VENC_SIZE;
    if (ioctl(g_chn1_fd, VENC_IOCTL_CREATE_POOL, &pool) < 0) {
        perror("CREATE_POOL ext ch1");
        goto fail;
    }

    g_venc_sub_phys = pool.phys_base;
    g_venc_sub_virt = mmap(NULL, SUB_VENC_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, g_chn1_fd, 0);
    if (g_venc_sub_virt == MAP_FAILED) {
        perror("mmap venc ch1");
        goto fail;
    }

    struct venc_create_enc_req req;
    memset(&req, 0, sizeof(req));
    req.chn_id               = 1;
    req.enc.codec_type_code  = H264_PROFILE_IDC_MAIN;
    req.enc.chroma_mode      = 1;
    req.enc.width            = SUB_ENC_WIDTH;
    req.enc.height           = SUB_ENC_HEIGHT;
    req.enc.rc_mode          = VENC_RC_VBRP;
    req.enc.fps              = (uint16_t)(g_cfg_fps > 0 ? g_cfg_fps : ENC_FPS);
    req.enc.goplen           = (uint16_t)(g_cfg_gop > 0 ? g_cfg_gop : ENC_GOP);
    req.enc.max_fps          = 0;
    req.enc.enc_level        = 31;  /* Level 3.1 for 640x360 */
    req.enc.qp_or_kbps       = 28;
    req.enc.qp2              = 43;
    req.enc.max_kbps_vbrp    = (uint16_t)(g_cfg_sub_kbps > 0 ? g_cfg_sub_kbps : 512);
    req.enc.initqp_vbrp      = 99;
    req.smart.smart_mode     = 0;
    req.smart.smart_goplen   = 100;
    req.smart.smart_quality  = 50;
    req.rc_flag              = 1;
    req.rc.minqp             = 28;
    req.rc.maxqp             = 43;
    req.rc.srd_threshold     = 128;
    req.rc.flag              = 1;
    req.rc.flag2             = 40;

    if (venc_create_enc_ioctl(g_chn1_fd, &req) < 0) {
        perror("CREATE_ENC ch1");
        goto fail_unmap;
    }

    struct venc_bind_vi_req bind;
    memset(&bind, 0, sizeof(bind));
    bind.venc_chn_id   = 1;
    bind.vi_chn_packed = 1; /* dev 0, vi_chn 1 = sub */
    bind.param0        = SUB_ENC_WIDTH;
    bind.param1        = SUB_ENC_HEIGHT;
    bind.encode_mode   = 1;
    if (ioctl(g_chn1_fd, VENC_IOCTL_BIND_VI_CHN, &bind) < 0) {
        perror("BIND_VI_CHN ch1");
        goto fail_unmap;
    }

    uint32_t chn_id = 1;
    if (ioctl(g_chn1_fd, VENC_IOCTL_ACTIVATE, &chn_id) < 0) {
        perror("ACTIVATE ch1");
        goto fail_unmap;
    }

    g_sub_active = 1;
    printf("[ak_rtsp] ch1 sub-stream ACTIVATE OK (%ux%u @%ufps kbps=%u)\n",
           SUB_ENC_WIDTH, SUB_ENC_HEIGHT, req.enc.fps, req.enc.max_kbps_vbrp);
    return 0;

fail_unmap:
    if (g_venc_sub_virt != MAP_FAILED) {
        munmap(g_venc_sub_virt, SUB_VENC_SIZE);
        g_venc_sub_virt = MAP_FAILED;
    }
fail:
    close(g_chn1_fd);
    g_chn1_fd = -1;
    g_sub_active = 0;
    return -1;
}
