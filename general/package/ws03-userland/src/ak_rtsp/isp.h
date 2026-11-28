#pragma once
#include <stdint.h>

int  isp_load_sensor_conf(void);
int  isp_pipeline_init(void);
int  isp_pipeline_init_night(void);
int  isp_reapply_awb_ex(void);
int  isp_tunnel(uint32_t inner_cmd, void *payload);
int  isp_set_wb_manual(uint16_t r_gain, uint16_t g_gain, uint16_t b_gain);
int  isp_set_wb_auto(int is_night);
int  isp_set_flip_mirror(int flip, int mirror);

int  isp_set_saturation(int value);
int  isp_set_contrast(int value);
int  isp_set_brightness(int value);
int  isp_set_sharpness(int value);
void isp_reset_picture_baselines(void);
