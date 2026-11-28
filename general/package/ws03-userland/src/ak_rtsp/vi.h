#pragma once

int vi_set_channel_attr(void);
int vi_start_capture(void);
int vi_grab_sub_frame(const char *path);
int vi_capture_sub_jpeg(const char *path, int quality, int grayscale, size_t *out_bytes);
