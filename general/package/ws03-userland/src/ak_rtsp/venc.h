#pragma once

void venc_reset_stale_channel(void);
int  venc_create_pool(void);
int  venc_create_encoder(void);
int  venc_bind_vi(void);
int  venc_activate(void);

/* Sub-stream 640x360 H.264 on /dev/venc-chn1 (non-fatal if unsupported/OOM) */
int  venc_init_sub_channel(void);
