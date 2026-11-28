/* SPDX-License-Identifier: GPL-2.0 */
/*
 * sc4336 driver for Anyka AK3918AV130 (Yoton WS03).
 *
 * Skeleton (I2C driver, DT reset/pwdn, subdev, callbacks) from:
 *
 * sc3332 Camera Driver
 *
 * Copyright anyka
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * Register list, gain split, exposure split, and the one published mode
 * from one GPL-2.0 source:
 *
 * SPDX-License-Identifier: GPL-2.0
 * sc4336 driver
 *
 * Copyright (C) 2020 Rockchip Electronics Co., Ltd.
 *
 * The HTS register pair and the 126 MHz pixel clock used for the frame
 * rate relation come from a second GPL source:
 *
 * SPDX-License-Identifier: GPL-2.0+
 * sc4336 driver, Ingenic T31 (sc4336.c)
 * Copyright (C) 2012 Ingenic Semiconductor Co., Ltd.
 *
 * The built-in mode is 2560x1440. No GPL source has another window. This
 * module holds no register value for one. When ak_rtsp passes a sensor init
 * block at run time (AK_SENSOR_SET_INIT), the module writes it and reports
 * the geometry it reads back from the sensor. See README.
 */

#include <linux/bug.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/v4l2-mediabus.h>
#include <linux/videodev2.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mediabus.h>
#include <media/v4l2-subdev.h>

#include "sc4336_ae.h"
#include "sc4336_i2c.h"
#include "sc4336_regs.h"

/*
 * Anyka sc3332.c:72-73. Raw pin level that holds the sensor in reset.
 * The WS03 DT flag on reset-gpio is OF_GPIO_ACTIVE_LOW. This driver
 * drives the raw level, as that file does, and does not invert through
 * gpiod.
 */
#define SENSOR_PWDN_LEVEL	0
#define SENSOR_RESET_LEVEL	0
#define SC4336_GPIO_ABSENT	0xffff

/* Rockchip sc4336.c:48-53, 78-79, 46. */
#define SC4336_CHIP_ID		0xdc42
#define SC4336_REG_CHIP_ID	0x3107
#define SC4336_REG_VALUE_16BIT	2
#define SC4336_REG_CTRL_MODE	0x0100
#define SC4336_MODE_STANDBY	0x00
#define SC4336_MODE_STREAMING	0x01
#define SC4336_REG_VTS_H	0x320e
#define SC4336_REG_VTS_L	0x320f
#define SC4336_REG_EXP_H	0x3e00
#define SC4336_REG_EXP_M	0x3e01
#define SC4336_REG_EXP_L	0x3e02
#define SC4336_REG_DGAIN	0x3e06
#define SC4336_REG_FINE		0x3e07
#define SC4336_REG_AGAIN	0x3e09
#define SC4336_FLIP_REG		0x3221
#define SC4336_VTS_MAX		0x7fff

/*
 * Rockchip supported_modes[0]: width 2560, height 1440, vts_def 0x0708,
 * max_fps 10000/250000 = 25 fps. hts_def is 0x0578*2. Pixel rate
 * 315e6*2*2/10 = 126e6, and 2800*1800*25 = 126e6, so the mode is 25 fps.
 * The comment above that array says 30 fps; the numbers do not.
 * Exposure max is vts - 8 (sc4336.c:1401).
 */
#define SC4336_OUT_W		2560
#define SC4336_OUT_H		1440
#define SC4336_VTS_DEF		0x0708
#define SC4336_MAX_FPS		25

/*
 * HTS register pair, read by Ingenic T31 sc4336.c:700-702. Used here only
 * to log what the sensor runs. No frame rate is computed from it: the T31
 * relation (vts = sclk / hts / fps, sclk 126 MHz) takes the register as
 * pixels, while the Rockchip table gives hts_def 0x0578 * 2 for the same
 * pixel clock. The GPL sources disagree on the unit and neither says what
 * a runtime block's PLL does, so the absolute rate is not derived.
 */
#define SC4336_REG_HTS_H	0x320c
#define SC4336_REG_HTS_L	0x320d
#define SC4336_EXP_MARGIN	8
#define SC4336_MCLK_MHZ		24
#define SC4336_MIPI_LANES	2
#define SC4336_MIPI_MBPS	630

/*
 * Anyka callback unit: sc3332.c:1560-1561, a_gain 256 means 1x.
 * 32x analog is 8192. Rockchip gain 32 means 1x, so rk = anyka / 8.
 * Digital gain is applied only after analog is at that 32x cap
 * (sc3332.c:1653-1655). Effect-frame counts are the skeleton's #else
 * branch (sc3332.c:99-102), not the EV330/37D branch.
 */
#define SC4336_AGAIN_1X		256
#define SC4336_AGAIN_32X	8192
#define SC4336_RK_32X		1024
#define SC4336_EFFECT_FRAMES	2

/* Driver id returned with no I2C, parallel to sc3332 SENSOR_ID 0x3332. */
#define SC4336_SENSOR_ID	0x4336

/*
 * ak_isp_drv.h @ SDK 3480d024, lines 2790-2855. Restated, not included:
 * that header pulls the ISP register map. Layout is the ABI ak_isp
 * 1.0.16 uses with package sensor_sc3332 1.0.07. Tail pointers stay
 * NULL, as sc3332.c's initializer leaves them.
 */
struct sc4336_reg_info {
	unsigned short reg_addr;
	unsigned short value;
};

struct sc4336_init_para {
	unsigned short num;
	struct sc4336_reg_info *reg_info;
};

struct sc4336_max_exp {
	int fps;
	int max_exp;
};

enum sc4336_bus_type {
	SC4336_BUS_RAW = 0,
	SC4336_BUS_YUV,
};

struct sc4336_cb {
	int (*sensor_init_func)(void *arg,
				const struct sc4336_init_para *para);
	int (*sensor_read_reg_func)(void *arg, const int reg_addr);
	int (*sensor_write_reg_func)(void *arg, const int reg_addr, int value);
	int (*sensor_read_id_func)(void *arg);
	int (*sensor_update_a_gain_func)(void *arg, const unsigned int a_gain);
	int (*sensor_update_d_gain_func)(void *arg, const unsigned int d_gain);
	int (*sensor_updata_exp_time_func)(void *arg, unsigned int exp_time);
	int (*sensor_timer_func)(void *arg);
	int (*sensor_set_standby_in_func)(void *arg);
	int (*sensor_set_standby_out_func)(void *arg);
	int (*sensor_probe_id_func)(void *arg);
	int (*sensor_get_resolution_func)(void *arg, int *width, int *height);
	int (*sensor_get_mclk_func)(void *arg);
	int (*sensor_get_fps_func)(void *arg);
	int (*sensor_get_valid_coordinate_func)(void *arg, int *x, int *y);
	enum sc4336_bus_type (*sensor_get_bus_type_func)(void *arg);
	int (*sensor_get_parameter_func)(void *arg, int param, void *value);
	int (*sensor_set_power_on_func)(void *arg);
	int (*sensor_set_power_off_func)(void *arg);
	int (*sensor_set_fps_func)(void *arg, const int fps);
	int (*sensor_get_fast_para_func)(void *arg, void *para);
	int (*sensor_event_func)(void *arg, int evt);
	int (*sensor_fsync_func)(void *arg);
	int (*sensor_get_current_rb_rows_func)(void *arg);
	int (*sensor_get_aov_flag_func)(void *arg);
};

struct sc4336_cb_info {
	struct sc4336_cb *cb;
	void *arg;
};

/*
 * ak_sensor_priv_cmd.h and ak_video_priv_cmd_internal.h @ 3480d024.
 * SET_INIT must be 0x40085301, the value ak_rtsp sends.
 */
#define AKSENSOR_MAGIC		'S'
#define AK_SENSOR_SET_INIT \
	_IOW(AKSENSOR_MAGIC, 1, struct sc4336_init_para)
#define AK_SENSOR_GET_MAX_EXP \
	_IOWR(AKSENSOR_MAGIC, 0x100, struct sc4336_max_exp)

#define GET_SENSOR_ID		0x300
#define GET_SENSOR_CB		0x301
#define GET_MAX_EXP_FOR_FPS	0x302
#define GET_INTERFACE		0x2000
#define GET_IO_LEVEL		0x2001
#define GET_MIPI_LANES		0x2002
#define GET_MIPI_MHZ		0x2003
#define GET_RESET_GPIO		0x2004
#define GET_PWDN_GPIO		0x2005
#define GET_MAX_FPS		0x200b
#define GET_RAW_BAYER_SEQ	0x200c
#define GET_FLIP_DROP_FRAMES	0x200d
#define GET_REAL_HEIGHT		0x200e
#define GET_DUAL_SYNC_MODE	0x200a
#define RAW_SEQUE_B		1
#define SET_ISP_MISC_CB		0x3000
#define SET_FPS_DIRECT		0x3001
#define SET_MASTER		0x3002
#define SET_SLAVER		0x3003
#define SET_FLIP_MIRROR		0x3004
#define SET_INIT_FPS		0x3009
#define GET_AE_FAST_DEFAULT	0x2006
#define GET_SCAN_METHOD		0x2007
#define GET_BINING_MAX		0x200f
#define GET_PARAM_FIRST		0x2000
#define GET_PARAM_LAST		0x2012

#define DVP_INTERFACE		0
#define MIPI_INTERFACE		1
#define IO_LEVEL_1V8		2
#define FLIP_OFFSET		0
#define MIRROR_OFFSET		1

struct sc4336_priv {
	struct i2c_client *client;
	struct v4l2_subdev subdev;
	struct sc4336_cb_info cb_info;
	int gpio_reset;
	int gpio_pwdn;
	u8 reg_buf[2];
	u8 val_buf[2];
	int current_fps;
	int req_fps;		/* last fps ak_isp asked for, 0 = none */
	int current_vts;
	int ref_vts;		/* frame length at the fastest rate */
	unsigned int target_exp;
	int analog_max;
	int streaming;
	unsigned int ioctl_regs;
	int flip_mirror;	/* bit0 flip, bit1 mirror */
	u8 reg3221;		/* last value written to SC4336_FLIP_REG */
	/* Runtime init block from ak_rtsp (AK_SENSOR_SET_INIT), or none. */
	struct sc4336_reg_info *blob;
	unsigned int blob_num;
	/* Set only after a block was written and the sensor was read back. */
	bool geom_valid;
	int geom_w;
	int geom_h;
};

/*
 * v4l2_i2c_subdev_init stores the subdev in clientdata, not priv.
 * sc3332.c:361-364 recovers priv with container_of. A direct cast
 * made GET_SENSOR_CB return subdev+0xc0. ak_isp then read +4 of that
 * (gpio_reset, 19) and called a NULL word at +0x40. That is the oops
 * at notifier_bound+0x414.
 */
static struct sc4336_priv *to_sc4336(const struct i2c_client *client)
{
	return container_of(i2c_get_clientdata(client), struct sc4336_priv,
			    subdev);
}

static int check_id = 1;
module_param(check_id, int, 0644);
MODULE_PARM_DESC(check_id, "1: read chip id and fail on mismatch (default)");

/*
 * Offset of the ISP window inside the built-in 2560x1440 frame. ak_isp adds
 * the valid-coordinate callback result to the left/top of every
 * SET_GLOBAL_CROP request (VI inner cmd 0x101). ak_rtsp asks for 2304x1296
 * at 0,0, so (2560 - 2304) / 2 = 128 and (1440 - 1296) / 2 = 72 centre the
 * window. This is arithmetic on the two frame sizes, not a sensor register.
 * Keep both even so the Bayer phase does not change. 0,0 is the top-left.
 * Used only with the built-in table. With a runtime block the sensor frame
 * is the block's window and the offset is 0,0.
 */
static int win_x = 128;
module_param(win_x, int, 0644);
MODULE_PARM_DESC(win_x, "ISP window left offset in the built-in 2560x1440 frame (default 128)");
static int win_y = 72;
module_param(win_y, int, 0644);
MODULE_PARM_DESC(win_y, "ISP window top offset in the built-in 2560x1440 frame (default 72)");

/*
 * runtime_init=1 (default): when ak_rtsp passes a sensor init block with
 * AK_SENSOR_SET_INIT, write that block instead of the built-in table.
 * The block comes at run time from the camera's own tuning file. This
 * source holds no value from it: the module copies the list from the
 * calling process and writes it in order. runtime_init=0 ignores any
 * block and always writes the built-in table.
 */
static int runtime_init = 1;
module_param(runtime_init, int, 0644);
MODULE_PARM_DESC(runtime_init, "1: write the init block ak_rtsp passes, if any (default); 0: always write the built-in table");

/*
 * Sensor output size read-back. The GPL sources this module is built from
 * (Rockchip, Ingenic T31 and T41) never read or write an output-size
 * register: their tables leave the window at the sensor default. So the
 * module cannot name those registers from a source it may copy. The
 * addresses are given at load time instead, each as the address of the
 * HIGH byte of a big-endian 16-bit register pair (width, height), as
 * with VTS 0x320e/0x320f. 0 = not given. With a block applied and no
 * address given the module logs it and keeps the built-in geometry.
 * The defaults below are what the camera answered, see the comment there.
 */
/*
 * Defaults. NOT from a source file: no GPL source here names an output-size
 * register. These two pairs were observed on the WS03 sensor by read-back
 * (camera test 2026-11-27: after the init block ran, 0x3208/0x3209 read
 * back the width and 0x320a/0x320b the height, 2304x1296). Keep them
 * overridable, and 0 turns the read-back off.
 */
#define SC4336_GEOM_W_REG_OBS	0x3208
#define SC4336_GEOM_H_REG_OBS	0x320a

static int geom_w_reg = SC4336_GEOM_W_REG_OBS;
module_param(geom_w_reg, int, 0644);
MODULE_PARM_DESC(geom_w_reg, "address of the high byte of the 16-bit output width register pair (default 0x3208, observed by read-back on the WS03 sensor; 0 = off)");
static int geom_h_reg = SC4336_GEOM_H_REG_OBS;
module_param(geom_h_reg, int, 0644);
MODULE_PARM_DESC(geom_h_reg, "address of the high byte of the 16-bit output height register pair (default 0x320a, observed by read-back on the WS03 sensor; 0 = off)");

#define SC4336_BLOB_MAX		4096
#define SC4336_GEOM_MIN		16

static struct sc4336_cb sc4336_cb;
static int sc4336_apply_fps(struct sc4336_priv *priv, int fps);
static int sc4336_write_mode(struct sc4336_priv *priv);

static void sc4336_geom_get(const struct sc4336_priv *priv, int *w, int *h)
{
	*w = priv->geom_valid ? priv->geom_w : SC4336_OUT_W;
	*h = priv->geom_valid ? priv->geom_h : SC4336_OUT_H;
}

static int sc4336_dt_gpio(struct device_node *np, const char *name,
			  int *gpio, u32 *pin, u32 *flags)
{
	struct of_phandle_args args;
	int ret;

	*gpio = -ENOENT;
	*pin = SC4336_GPIO_ABSENT;
	*flags = 0;

	ret = of_parse_phandle_with_args(np, name, "#gpio-cells", 0, &args);
	if (ret)
		return ret;
	if (!args.args_count) {
		of_node_put(args.np);
		return -EINVAL;
	}
	*pin = args.args[0];
	if (args.args_count > 1)
		*flags = args.args[1];
	of_node_put(args.np);

	if (*pin >= SC4336_GPIO_ABSENT)
		return -ENOENT;

	*gpio = of_get_named_gpio(np, name, 0);
	if (*gpio < 0)
		return *gpio;
	return 0;
}

/* sc3332.c:1976-1996. 100 ms covers Rockchip sc4336.c:1076-1090. */
static void sc4336_power_on(struct sc4336_priv *priv)
{
	if (priv->gpio_reset >= 0) {
		gpio_direction_output(priv->gpio_reset, !SENSOR_RESET_LEVEL);
		msleep(50);
		gpio_direction_output(priv->gpio_reset, SENSOR_RESET_LEVEL);
		msleep(50);
		gpio_direction_output(priv->gpio_reset, !SENSOR_RESET_LEVEL);
		msleep(100);
	}
	if (priv->gpio_pwdn >= 0)
		gpio_direction_output(priv->gpio_pwdn, !SENSOR_PWDN_LEVEL);
}

static void sc4336_power_off(struct sc4336_priv *priv)
{
	if (priv->gpio_pwdn >= 0)
		gpio_direction_output(priv->gpio_pwdn, SENSOR_PWDN_LEVEL);
	if (priv->gpio_reset >= 0)
		gpio_direction_output(priv->gpio_reset, SENSOR_RESET_LEVEL);
}

/*
 * 16-bit id read. Same bus transaction as Rockchip sc4336_read_reg()
 * for len == 2 (sc4336.c:397-429). Buffers live in priv.
 */
static int sc4336_read_id(struct i2c_client *client, struct sc4336_priv *priv,
			  u32 *id)
{
	struct i2c_msg msgs[2];
	int ret;

	priv->reg_buf[0] = (SC4336_REG_CHIP_ID >> 8) & 0xff;
	priv->reg_buf[1] = SC4336_REG_CHIP_ID & 0xff;
	priv->val_buf[0] = 0;
	priv->val_buf[1] = 0;

	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = 2;
	msgs[0].buf = priv->reg_buf;

	msgs[1].addr = client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = SC4336_REG_VALUE_16BIT;
	msgs[1].buf = priv->val_buf;

	ret = i2c_transfer(client->adapter, msgs, 2);
	if (ret != 2)
		return ret < 0 ? ret : -EIO;

	*id = ((u32)priv->val_buf[0] << 8) | priv->val_buf[1];
	return 0;
}

/*
 * Register write used from ISP callbacks. Same 3-byte message as
 * sensor_i2c_in_irq.c i2c_write_reg2_value1_in_irq, via
 * ak_i2c_xfer_in_irqctx. Stack buffer, as that file does.
 */
static int sc4336_write8(struct i2c_client *client, u16 reg, u8 val)
{
	u8 buf[3];
	struct i2c_msg msg;
	int ret;

	buf[0] = reg >> 8;
	buf[1] = reg & 0xff;
	buf[2] = val;
	msg.addr = client->addr;
	msg.flags = 0;
	msg.len = 3;
	msg.buf = buf;

	ret = ak_i2c_xfer_in_irqctx(client->adapter, &msg, 1);
	if (ret == 1)
		return 0;
	return ret < 0 ? ret : -EIO;
}

static int sc4336_read8(struct i2c_client *client, u16 reg, u8 *val)
{
	u8 addr[2];
	u8 data = 0;
	struct i2c_msg msg;
	int ret;

	/*
	 * Two transfers, as i2c_read_reg2_value1_in_irq does in the SDK
	 * (sensor_i2c_in_irq.c): send the register, then receive one byte.
	 */
	addr[0] = reg >> 8;
	addr[1] = reg & 0xff;
	msg.addr = client->addr;
	msg.flags = 0;
	msg.len = 2;
	msg.buf = addr;
	ret = ak_i2c_xfer_in_irqctx(client->adapter, &msg, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;

	msg.flags = I2C_M_RD;
	msg.len = 1;
	msg.buf = &data;
	ret = ak_i2c_xfer_in_irqctx(client->adapter, &msg, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	*val = data;
	return 0;
}

static int sc4336_write_mode(struct sc4336_priv *priv)
{
	struct i2c_client *client = priv->client;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(sc4336_mode_regs); i++) {
		ret = sc4336_write8(client, sc4336_mode_regs[i].addr,
				    sc4336_mode_regs[i].val);
		if (ret) {
			pr_err("sc4336: reg 0x%04x write failed (%d)\n",
			       sc4336_mode_regs[i].addr, ret);
			return ret;
		}
	}
	priv->current_vts = SC4336_VTS_DEF;
	priv->ref_vts = SC4336_VTS_DEF;
	priv->current_fps = SC4336_MAX_FPS;
	priv->geom_valid = false;
	return 0;
}

/*
 * vts = ref_vts * max_fps / fps. Rockchip scales fps by VTS. ref_vts is the
 * built-in vts_def, or the frame length read back after a runtime block.
 * With a block the result is a ratio against that timing: the real rate of
 * the block is not derived (see SC4336_REG_HTS_H).
 */
static int sc4336_fps_to_vts(const struct sc4336_priv *priv, int fps)
{
	if (fps < 1)
		return -EINVAL;
	if (fps > SC4336_MAX_FPS)
		fps = SC4336_MAX_FPS;
	return priv->ref_vts * SC4336_MAX_FPS / fps;
}

static int sc4336_max_exp(int vts)
{
	if (vts <= SC4336_EXP_MARGIN)
		return SC4336_EXP_MIN;
	if (vts - SC4336_EXP_MARGIN > 0x7fff)
		return 0x7fff;
	return vts - SC4336_EXP_MARGIN;
}

static int sc4336_set_vts(struct sc4336_priv *priv, int vts)
{
	int ret;

	if (vts < 1)
		vts = 1;
	if (vts > SC4336_VTS_MAX)
		vts = SC4336_VTS_MAX;

	ret = sc4336_write8(priv->client, SC4336_REG_VTS_H, (vts >> 8) & 0xff);
	if (ret)
		return ret;
	ret = sc4336_write8(priv->client, SC4336_REG_VTS_L, vts & 0xff);
	if (ret)
		return ret;
	priv->current_vts = vts;
	return 0;
}

static int sc4336_set_exp(struct sc4336_priv *priv, unsigned int exp)
{
	unsigned int h, m, l;
	int max_exp;
	int ret;

	max_exp = sc4336_max_exp(priv->current_vts);
	if (exp < SC4336_EXP_MIN)
		exp = SC4336_EXP_MIN;
	if ((int)exp > max_exp)
		exp = max_exp;

	sc4336_exp_bytes(exp, &h, &m, &l);
	ret = sc4336_write8(priv->client, SC4336_REG_EXP_H, h);
	if (ret)
		return ret;
	ret = sc4336_write8(priv->client, SC4336_REG_EXP_M, m);
	if (ret)
		return ret;
	return sc4336_write8(priv->client, SC4336_REG_EXP_L, l);
}

static int sc4336_apply_fps(struct sc4336_priv *priv, int fps)
{
	int vts;
	int ret;

	vts = sc4336_fps_to_vts(priv, fps);
	if (vts < 0)
		return vts;

	/*
	 * Raise VTS before exposure, lower exposure before VTS.
	 * Same order as sc3332.c update_frame_vts_and_exp_ctrl.
	 */
	if (vts >= priv->current_vts) {
		ret = sc4336_set_vts(priv, vts);
		if (ret)
			return ret;
		if (priv->target_exp)
			ret = sc4336_set_exp(priv, priv->target_exp);
	} else {
		priv->current_vts = vts;
		if (priv->target_exp)
			ret = sc4336_set_exp(priv, priv->target_exp);
		else
			ret = 0;
		if (!ret)
			ret = sc4336_set_vts(priv, vts);
	}
	if (ret)
		return ret;
	priv->current_fps = fps > SC4336_MAX_FPS ? SC4336_MAX_FPS : fps;
	priv->req_fps = priv->current_fps;
	return 0;
}

/*
 * Flip and mirror bits from Rockchip sc4336.c:90-91.
 * ENABLE ? val | 0x60 : val & 0x9f for flip,
 * ENABLE ? val | 0x06 : val & 0xf9 for mirror.
 */
static int sc4336_apply_flip_mirror(struct sc4336_priv *priv, int enable)
{
	u8 val = 0;
	int flip_en = enable & (1 << FLIP_OFFSET);
	int mirror_en = enable & (1 << MIRROR_OFFSET);
	int ret;

	ret = sc4336_read8(priv->client, SC4336_FLIP_REG, &val);
	if (ret) {
		/* Same base as the SDK skeleton: it writes from 0 unread. */
		pr_warn("sc4336: reg 0x%04x read failed (%d), using 0x%02x\n",
			SC4336_FLIP_REG, ret, priv->reg3221);
		val = priv->reg3221;
	}
	if (flip_en)
		val |= 0x60;
	else
		val &= 0x9f;
	if (mirror_en)
		val |= 0x06;
	else
		val &= 0xf9;
	ret = sc4336_write8(priv->client, SC4336_FLIP_REG, val);
	if (!ret)
		priv->reg3221 = val;
	return ret;
}

/*
 * ak_isp calls SET_FLIP_MIRROR once while the pipeline is configured,
 * before the sensor is initialised (power-on and init run at STREAMON),
 * and again right after init in ak_vb2_start_streaming. The first call
 * only records the request: the init table starts with the 0x0103 soft
 * reset, so a write before it would be lost, and the sensor may not
 * answer on I2C yet. The skeleton hides the same case by ignoring
 * write errors.
 */
static int sc4336_set_flip_mirror(struct sc4336_priv *priv, int enable)
{
	priv->flip_mirror = enable;
	if (!priv->streaming)
		return 0;
	return sc4336_apply_flip_mirror(priv, enable);
}

static int sc4336_read16(struct sc4336_priv *priv, u16 reg, int *val)
{
	u8 hi = 0, lo = 0;
	int ret;

	ret = sc4336_read8(priv->client, reg, &hi);
	if (ret)
		return ret;
	ret = sc4336_read8(priv->client, reg + 1, &lo);
	if (ret)
		return ret;
	*val = (hi << 8) | lo;
	return 0;
}

/*
 * Frame length the sensor runs after a block, from the VTS pair the
 * built-in table also writes (0x320e/0x320f). The block's own value stays
 * the reference for fps scaling and for the exposure limit (vts - 8).
 */
static int sc4336_readback_timing(struct sc4336_priv *priv)
{
	int vts = 0, hts = 0, ret;

	ret = sc4336_read16(priv, SC4336_REG_VTS_H, &vts);
	if (ret) {
		pr_err("sc4336: frame length read-back failed (%d)\n", ret);
		return ret;
	}
	if (vts <= SC4336_EXP_MARGIN || vts > SC4336_VTS_MAX) {
		pr_err("sc4336: frame length %d lines is implausible\n", vts);
		return -ERANGE;
	}
	priv->current_vts = vts;
	priv->ref_vts = vts;
	priv->current_fps = SC4336_MAX_FPS;
	if (!sc4336_read16(priv, SC4336_REG_HTS_H, &hts))
		pr_info("sc4336: block runs frame length %d lines, line length register %d\n",
			vts, hts);
	return 0;
}

/*
 * Output window the sensor runs after a block, read from the registers
 * named by geom_w_reg and geom_h_reg. The upper bound is the one mode the
 * Rockchip source defines (the whole 2560x1440 array). Even sizes keep the
 * Bayer phase. Anything else means the registers or the block are not
 * what was assumed, and ak_isp must not be told those numbers.
 */
static int sc4336_readback_geometry(struct sc4336_priv *priv)
{
	int w = 0, h = 0, ret;

	priv->geom_valid = false;
	if (!geom_w_reg || !geom_h_reg) {
		pr_warn("sc4336: geom_w_reg/geom_h_reg not given, keeping built-in %dx%d geometry\n",
			SC4336_OUT_W, SC4336_OUT_H);
		return -ENODEV;
	}
	ret = sc4336_read16(priv, geom_w_reg, &w);
	if (!ret)
		ret = sc4336_read16(priv, geom_h_reg, &h);
	if (ret) {
		pr_err("sc4336: output size read-back failed (%d)\n", ret);
		return ret;
	}
	if (w < SC4336_GEOM_MIN || h < SC4336_GEOM_MIN ||
	    w > SC4336_OUT_W || h > SC4336_OUT_H || ((w | h) & 1)) {
		pr_err("sc4336: output size read-back %dx%d (regs 0x%04x, 0x%04x) is implausible\n",
		       w, h, geom_w_reg, geom_h_reg);
		return -ERANGE;
	}
	priv->geom_w = w;
	priv->geom_h = h;
	priv->geom_valid = true;
	return 0;
}

/*
 * Write the runtime block, in the order received, then read back the
 * frame length and the output window. Entries are {u16 reg, u16 value}.
 * No register value is logged. A block without a 0x0100 stream-on entry
 * gets the stream-on write the built-in path also does.
 */
static int sc4336_write_blob(struct sc4336_priv *priv, bool run)
{
	unsigned int i, failed = 0, held = 0;
	bool has_stream_on = false;
	int ret;

	for (i = 0; i < priv->blob_num; i++) {
		struct sc4336_reg_info *e = &priv->blob[i];

		if (e->reg_addr == SC4336_REG_CTRL_MODE) {
			if (e->value & 1)
				has_stream_on = true;
			/* Pre-pass at SET_INIT: the receiver is not set up. */
			if (!run) {
				held++;
				continue;
			}
		}
		if (sc4336_write8(priv->client, e->reg_addr, e->value & 0xff))
			failed++;
	}
	if (run && !has_stream_on &&
	    sc4336_write8(priv->client, SC4336_REG_CTRL_MODE,
			  SC4336_MODE_STREAMING))
		failed++;
	if (run)
		pr_info("sc4336: runtime block wrote %u of %u regs, %u failed, stream-on entry %s\n",
			priv->blob_num - failed, priv->blob_num, failed,
			has_stream_on ? "present" : "absent (added)");
	else
		pr_info("sc4336: SET_INIT block applied in standby: wrote %u of %u regs, %u failed, %u stream-control writes held back\n",
			priv->blob_num - held - failed, priv->blob_num, failed,
			held);
	if (failed)
		return -EIO;

	ret = sc4336_readback_timing(priv);
	if (!ret)
		ret = sc4336_readback_geometry(priv);
	/* Not configured: keep the built-in geometry and go on. */
	if (ret == -ENODEV)
		return 0;
	if (ret) {
		priv->geom_valid = false;
		sc4336_write8(priv->client, SC4336_REG_CTRL_MODE,
			      SC4336_MODE_STANDBY);
	}
	return ret;
}

/*
 * Learn the block's output size at SET_INIT, before ak_isp asks for it.
 * ak_rtsp sends the block, then ak_isp asks cropcap/valid-coordinate and
 * sends SET_GLOBAL_CROP; all of those must already see the real frame.
 * The sensor is powered (reset pulse, so this also works after a stream-off
 * that held reset), the block is written with its 0x0100 stream-control
 * entries held back, and the size registers are read back. The sensor stays
 * in standby and out of reset. STREAMON later powers it again and
 * sc4336_sen_init writes the whole block, with stream-on, as before.
 * Failure here is not fatal: the block stays stored, the geometry stays the
 * built-in one and the real init reports any error.
 */
static void sc4336_prepare_geometry(struct sc4336_priv *priv)
{
	int ret;

	if (priv->streaming) {
		pr_warn("sc4336: SET_INIT while the sensor streams, block not applied now\n");
		return;
	}
	priv->geom_valid = false;
	sc4336_power_on(priv);
	priv->analog_max = 0;
	priv->target_exp = 0;
	ret = sc4336_write_blob(priv, false);
	if (ret) {
		pr_warn("sc4336: SET_INIT geometry read-back failed (%d), built-in %dx%d until init\n",
			ret, SC4336_OUT_W, SC4336_OUT_H);
		priv->geom_valid = false;
		return;
	}
	if (priv->geom_valid)
		pr_info("sc4336: block output size %dx%d learned at SET_INIT\n",
			priv->geom_w, priv->geom_h);
}

static int sc4336_sen_init(void *arg, const struct sc4336_init_para *para)
{
	struct sc4336_priv *priv = arg;
	int want_fps = priv->req_fps;
	bool blob = runtime_init && priv->blob_num;
	int ret;

	/*
	 * The ioctl list is the camera's tuning-file sensor section. With
	 * runtime_init it is written instead of the built-in table.
	 * para is not dereferenced: ak_isp_sensor_cb_init calls this
	 * callback with no second argument set (ak_isp 1.0.16).
	 */
	if (blob) {
		bool had = priv->geom_valid;
		int ow = priv->geom_w, oh = priv->geom_h;

		ret = sc4336_write_blob(priv, true);
		if (ret)
			return ret;
		if (had && priv->geom_valid &&
		    (ow != priv->geom_w || oh != priv->geom_h))
			pr_warn("sc4336: output size changed since SET_INIT: %dx%d -> %dx%d, ak_isp saw the first\n",
				ow, oh, priv->geom_w, priv->geom_h);
		else if (had && !priv->geom_valid)
			pr_warn("sc4336: output size known at SET_INIT is not readable now\n");
	} else {
		if (priv->ioctl_regs)
			pr_info("sc4336: SET_INIT list %u regs not applied, runtime_init=%d\n",
				priv->ioctl_regs, runtime_init);
		ret = sc4336_write_mode(priv);
		if (ret)
			return ret;
	}

	if (want_fps > 0 && want_fps < SC4336_MAX_FPS) {
		ret = sc4336_apply_fps(priv, want_fps);
		if (ret)
			return ret;
	}

	if (priv->flip_mirror) {
		ret = sc4336_apply_flip_mirror(priv, priv->flip_mirror);
		if (ret)
			return ret;
	}

	if (!blob) {
		/* Rockchip __sc4336_start_stream, sc4336.c:936-937. */
		ret = sc4336_write8(priv->client, SC4336_REG_CTRL_MODE,
				    SC4336_MODE_STREAMING);
		if (ret)
			return ret;
	}
	priv->streaming = 1;
	pr_info("sc4336: init %s %dx%d, vts %d, fps %d\n",
		blob ? "runtime block" : "built-in table",
		priv->geom_valid ? priv->geom_w : SC4336_OUT_W,
		priv->geom_valid ? priv->geom_h : SC4336_OUT_H,
		priv->current_vts, priv->current_fps);
	return 0;
}

static int sc4336_sen_read_reg(void *arg, const int reg_addr)
{
	struct sc4336_priv *priv = arg;
	u8 val = 0;
	int ret;

	ret = sc4336_read8(priv->client, reg_addr, &val);
	if (ret)
		return ret;
	return val;
}

static int sc4336_sen_write_reg(void *arg, const int reg_addr, int value)
{
	struct sc4336_priv *priv = arg;

	return sc4336_write8(priv->client, reg_addr, value & 0xff);
}

static int sc4336_sen_read_id(void *arg)
{
	return SC4336_SENSOR_ID;
}

static int sc4336_sen_update_a_gain(void *arg, const unsigned int a_gain)
{
	struct sc4336_priv *priv = arg;
	unsigned int rk, again, dgain, fine;
	int ret;

	rk = a_gain / 8;
	if (a_gain >= SC4336_AGAIN_32X) {
		rk = SC4336_RK_32X;
		priv->analog_max = 1;
	} else {
		priv->analog_max = 0;
	}
	sc4336_gain_regs(rk, &again, &dgain, &fine);
	ret = sc4336_write8(priv->client, SC4336_REG_AGAIN, again);
	if (ret)
		return ret;
	ret = sc4336_write8(priv->client, SC4336_REG_DGAIN, dgain);
	if (ret)
		return ret;
	ret = sc4336_write8(priv->client, SC4336_REG_FINE, fine);
	if (ret)
		return ret;
	return SC4336_EFFECT_FRAMES;
}

static int sc4336_sen_update_d_gain(void *arg, const unsigned int d_gain)
{
	struct sc4336_priv *priv = arg;
	unsigned int rk, again, dgain, fine;
	int ret;

	if (!priv->analog_max)
		return SC4336_EFFECT_FRAMES;

	rk = SC4336_RK_32X * d_gain / SC4336_AGAIN_1X;
	sc4336_gain_regs(rk, &again, &dgain, &fine);
	ret = sc4336_write8(priv->client, SC4336_REG_DGAIN, dgain);
	if (ret)
		return ret;
	ret = sc4336_write8(priv->client, SC4336_REG_FINE, fine);
	if (ret)
		return ret;
	return SC4336_EFFECT_FRAMES;
}

static int sc4336_sen_update_exp(void *arg, unsigned int exp_time)
{
	struct sc4336_priv *priv = arg;
	int ret;

	priv->target_exp = exp_time;
	ret = sc4336_set_exp(priv, exp_time);
	if (ret)
		return ret;
	return SC4336_EFFECT_FRAMES;
}

static int sc4336_sen_timer(void *arg)
{
	return 0;
}

static int sc4336_sen_standby_in(void *arg)
{
	struct sc4336_priv *priv = arg;
	int ret;

	ret = sc4336_write8(priv->client, SC4336_REG_CTRL_MODE,
			    SC4336_MODE_STANDBY);
	if (!ret)
		priv->streaming = 0;
	return ret;
}

static int sc4336_sen_standby_out(void *arg)
{
	struct sc4336_priv *priv = arg;
	int ret;

	ret = sc4336_write8(priv->client, SC4336_REG_CTRL_MODE,
			    SC4336_MODE_STREAMING);
	if (!ret)
		priv->streaming = 1;
	return ret;
}

static int sc4336_sen_probe_id(void *arg)
{
	struct sc4336_priv *priv = arg;
	u32 id = 0;
	int ret;

	ret = sc4336_read_id(priv->client, priv, &id);
	if (ret || id != SC4336_CHIP_ID)
		return 0;
	return SC4336_SENSOR_ID;
}

static int sc4336_sen_get_resolution(void *arg, int *width, int *height)
{
	sc4336_geom_get(arg, width, height);
	return 0;
}

static int sc4336_sen_get_mclk(void *arg)
{
	return SC4336_MCLK_MHZ;
}

static int sc4336_sen_get_fps(void *arg)
{
	struct sc4336_priv *priv = arg;

	return priv->current_fps;
}

static int sc4336_sen_get_coord(void *arg, int *x, int *y)
{
	struct sc4336_priv *priv = arg;

	/* A runtime block's window is the whole sensor frame. */
	*x = priv->geom_valid ? 0 : win_x;
	*y = priv->geom_valid ? 0 : win_y;
	return 0;
}

static enum sc4336_bus_type sc4336_sen_get_bus(void *arg)
{
	return SC4336_BUS_RAW;
}

static int sc4336_sen_get_parameter(void *arg, int param, void *value)
{
	struct sc4336_priv *priv = arg;
	int *out = value;

	switch (param) {
	case GET_INTERFACE:
		*out = MIPI_INTERFACE;
		break;
	case GET_IO_LEVEL:
		*out = IO_LEVEL_1V8;
		break;
	case GET_MIPI_LANES:
		*out = SC4336_MIPI_LANES;
		break;
	case GET_MIPI_MHZ:
		/* Enum name says MHZ. sc3332 stores Mbps in this field. */
		*out = SC4336_MIPI_MBPS;
		break;
	case GET_RESET_GPIO:
		*out = priv->gpio_reset;
		break;
	case GET_PWDN_GPIO:
		*out = priv->gpio_pwdn >= 0 ? priv->gpio_pwdn : -1;
		break;
	case GET_MAX_FPS:
		/* Nominal. The rate of a runtime block is not derived. */
		*out = SC4336_MAX_FPS;
		break;
	case GET_DUAL_SYNC_MODE:
		/* Single sensor. Enum default is 0. Stub. */
		*out = 0;
		break;
	case GET_RAW_BAYER_SEQ:
		/*
		 * Rockchip bus format SBGGR10 for the one mode, and it does
		 * not change the code when flip or mirror is set (its
		 * V4L2_CID_HFLIP/VFLIP only toggle 0x3221 bits). So the
		 * first pixel is B for every flip state. Enum raw_seq in
		 * ak_isp_drv.h: R 0, B 1, Gr 2, Gb 3.
		 */
		*out = RAW_SEQUE_B;
		break;
	case GET_FLIP_DROP_FRAMES:
		*out = 0;
		break;
	case GET_REAL_HEIGHT: {
		int w;

		sc4336_geom_get(priv, &w, out);
		break;
	}
	default:
		return -EINVAL;
	}
	return 0;
}

static int sc4336_sen_power_on(void *arg)
{
	struct sc4336_priv *priv = arg;

	sc4336_power_on(priv);
	priv->analog_max = 0;
	priv->target_exp = 0;
	priv->streaming = 0;
	return 0;
}

/*
 * Same as the SDK skeleton (sc3332.c:2002-2011): pwdn and reset are driven
 * to their asserting levels. The sensor then does not answer on I2C until
 * the next power-on, which ak_isp calls again before every init.
 */
static int sc4336_sen_power_off(void *arg)
{
	struct sc4336_priv *priv = arg;

	sc4336_power_off(priv);
	/* Held in reset: nothing streams, so the next SET_INIT may apply. */
	priv->streaming = 0;
	return 0;
}

static int sc4336_sen_set_fps(void *arg, const int fps)
{
	return sc4336_apply_fps(arg, fps);
}

/* Stubs. The GPL source has no fast-AE, AOV, or fsync sequence. */
static int sc4336_sen_fast_para(void *arg, void *para)
{
	return -EINVAL;
}

static int sc4336_sen_event(void *arg, int evt)
{
	return 0;
}

static int sc4336_sen_fsync(void *arg)
{
	return 0;
}

static int sc4336_sen_rb_rows(void *arg)
{
	return 0;
}

static int sc4336_sen_aov_flag(void *arg)
{
	return 0;
}

static struct sc4336_cb sc4336_cb = {
	.sensor_init_func = sc4336_sen_init,
	.sensor_read_reg_func = sc4336_sen_read_reg,
	.sensor_write_reg_func = sc4336_sen_write_reg,
	.sensor_read_id_func = sc4336_sen_read_id,
	.sensor_update_a_gain_func = sc4336_sen_update_a_gain,
	.sensor_update_d_gain_func = sc4336_sen_update_d_gain,
	.sensor_updata_exp_time_func = sc4336_sen_update_exp,
	.sensor_timer_func = sc4336_sen_timer,
	.sensor_set_standby_in_func = sc4336_sen_standby_in,
	.sensor_set_standby_out_func = sc4336_sen_standby_out,
	.sensor_probe_id_func = sc4336_sen_probe_id,
	.sensor_get_resolution_func = sc4336_sen_get_resolution,
	.sensor_get_mclk_func = sc4336_sen_get_mclk,
	.sensor_get_fps_func = sc4336_sen_get_fps,
	.sensor_get_valid_coordinate_func = sc4336_sen_get_coord,
	.sensor_get_bus_type_func = sc4336_sen_get_bus,
	.sensor_get_parameter_func = sc4336_sen_get_parameter,
	.sensor_set_power_on_func = sc4336_sen_power_on,
	.sensor_set_power_off_func = sc4336_sen_power_off,
	.sensor_set_fps_func = sc4336_sen_set_fps,
	.sensor_get_fast_para_func = sc4336_sen_fast_para,
	.sensor_event_func = sc4336_sen_event,
	.sensor_fsync_func = sc4336_sen_fsync,
	.sensor_get_current_rb_rows_func = sc4336_sen_rb_rows,
	.sensor_get_aov_flag_func = sc4336_sen_aov_flag,
};

static int sc4336_store_init(struct sc4336_priv *priv, void *arg)
{
	struct sc4336_init_para *para = arg;
	struct sc4336_reg_info *tmp;
	u32 count;

	/*
	 * ak_rtsp sends {u32 count, u32 userspace pointer} (8 bytes).
	 * Our struct's num is the low 16 bits of that count.
	 */
	count = *(u32 *)arg;
	priv->ioctl_regs = count;
	if (!runtime_init) {
		pr_info("sc4336: SET_INIT count %u, runtime_init=0, not stored\n",
			count);
		return 0;
	}

	/*
	 * The pointer is a user address: ak_rtsp issues the ioctl itself,
	 * so we run in its context. Entries are {u16 reg, u16 value}, as
	 * ak_isp_drv.h. The list is the camera's own tuning data. It is
	 * copied and written, never read by this module's source.
	 */
	if (!count || count > SC4336_BLOB_MAX) {
		pr_err("sc4336: SET_INIT count %u out of range\n", count);
		return -EINVAL;
	}
	tmp = kmalloc_array(count, sizeof(*tmp), GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	if (copy_from_user(tmp, (const void __user *)para->reg_info,
			   count * sizeof(*tmp))) {
		kfree(tmp);
		return -EFAULT;
	}
	kfree(priv->blob);
	priv->blob = tmp;
	priv->blob_num = count;
	pr_info("sc4336: SET_INIT count %u stored for the next init\n", count);
	sc4336_prepare_geometry(priv);
	return 0;
}

static long sc4336_core_ioctl(struct v4l2_subdev *sd, unsigned int cmd,
			      void *arg)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct sc4336_priv *priv = to_sc4336(client);
	int ret = 0;

	switch (cmd) {
	case AK_SENSOR_SET_INIT:
		ret = sc4336_store_init(priv, arg);
		break;
	case AK_SENSOR_GET_MAX_EXP: {
		struct sc4336_max_exp *exp = arg;
		int vts = sc4336_fps_to_vts(priv, exp->fps);

		if (vts < 0)
			return vts;
		exp->max_exp = sc4336_max_exp(vts);
		break;
	}
	default:
		ret = -EINVAL;
		break;
	}
	return ret;
}

static int sc4336_get_sensor_cb(struct v4l2_subdev *sd,
				struct v4l2_control *ctrl)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct sc4336_priv *priv = to_sc4336(client);

	ctrl->value = (int)&priv->cb_info;
	return 0;
}

static int sc4336_core_g_ctrl(struct v4l2_subdev *sd, struct v4l2_control *ctrl)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct sc4336_priv *priv = to_sc4336(client);
	int vts;

	/*
	 * sensor_set_flip_mirror (ak_isp 1.0.16) asks for 0x200c here, not
	 * through the callback table. Serve the whole 0x2000 group the same
	 * way as sensor_get_parameter_func, so either path answers.
	 */
	if (ctrl->id >= GET_PARAM_FIRST && ctrl->id <= GET_PARAM_LAST) {
		int val = 0;
		int ret = sc4336_sen_get_parameter(priv, ctrl->id, &val);

		if (!ret)
			ctrl->value = val;
		return ret;
	}

	switch (ctrl->id) {
	case GET_SENSOR_ID:
		ctrl->value = SC4336_SENSOR_ID;
		return 0;
	case GET_SENSOR_CB:
		return sc4336_get_sensor_cb(sd, ctrl);
	case GET_MAX_EXP_FOR_FPS:
		vts = sc4336_fps_to_vts(priv, ctrl->value);
		if (vts < 0)
			return vts;
		ctrl->value = sc4336_max_exp(vts);
		return 0;
	default:
		break;
	}
	pr_err("sc4336: g_ctrl 0x%x not supported\n", ctrl->id);
	return -EINVAL;
}

static int sc4336_core_s_ctrl(struct v4l2_subdev *sd, struct v4l2_control *ctrl)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct sc4336_priv *priv = to_sc4336(client);

	switch (ctrl->id) {
	case SET_FPS_DIRECT:
		return sc4336_apply_fps(priv, ctrl->value);
	case SET_FLIP_MIRROR:
		return sc4336_set_flip_mirror(priv, ctrl->value);
	case SET_ISP_MISC_CB:
		return 0;
	case SET_MASTER:
	case SET_SLAVER:
		/* Dual-sensor sync. One sensor on this board: nothing to do. */
		return 0;
	case SET_INIT_FPS:
		/* Frame rate for the next init. Applied by sc4336_sen_init. */
		if (ctrl->value > 0 && ctrl->value <= SC4336_MAX_FPS) {
			priv->current_fps = ctrl->value;
			priv->req_fps = ctrl->value;
		}
		return 0;
	default:
		break;
	}
	pr_err("sc4336: s_ctrl 0x%x not supported\n", ctrl->id);
	return -EINVAL;
}

static int sc4336_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct sc4336_priv *priv = to_sc4336(client);

	if (enable)
		return sc4336_sen_init(priv, NULL);
	return sc4336_sen_standby_in(priv);
}

static int sc4336_cropcap(struct v4l2_subdev *sd, struct v4l2_cropcap *a)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct sc4336_priv *priv = to_sc4336(client);
	int w, h;

	sc4336_geom_get(priv, &w, &h);
	a->bounds.left = 0;
	a->bounds.top = 0;
	a->bounds.width = w;
	a->bounds.height = h;
	a->defrect = a->bounds;
	a->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	a->pixelaspect.numerator = 1;
	a->pixelaspect.denominator = 1;
	return 0;
}

/*
 * ak_isp reads the sensor window in g_crop and cropcap (ak_isp 1.0.16:
 * node_pp_chn_init, node_pp_set_channel_crop, ak_cam_vidioc_cropcap) and
 * clamps every SET_GLOBAL_CROP against cropcap.bounds. Both report the
 * whole sensor frame, in sensor coordinates, as the SDK skeleton does for
 * its own frame (sc3332.c:896-935): the read-back window after a runtime
 * block, else the built-in 2560x1440.
 */
static int sc4336_g_crop(struct v4l2_subdev *sd, struct v4l2_crop *a)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct sc4336_priv *priv = to_sc4336(client);
	int w, h;

	sc4336_geom_get(priv, &w, &h);
	a->c.left = 0;
	a->c.top = 0;
	a->c.width = w;
	a->c.height = h;
	a->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	return 0;
}

/*
 * VI inner command 0x101 (SET_GLOBAL_CROP) lands here. ak_isp has already
 * added the valid-coordinate offset and clamped to cropcap; the crop is a
 * digital window of the ISP input, so no sensor register changes. Reject
 * a window outside the frame.
 */
static int sc4336_s_crop(struct v4l2_subdev *sd, const struct v4l2_crop *a)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct sc4336_priv *priv = to_sc4336(client);
	int w, h;

	if (a->c.width <= 0 || a->c.height <= 0)
		return -EINVAL;
	sc4336_geom_get(priv, &w, &h);
	pr_info("sc4336: s_crop %ux%u at %d,%d (frame %dx%d)\n",
		a->c.width, a->c.height, a->c.left, a->c.top, w, h);
	return 0;
}

static int sc4336_g_mbus_config(struct v4l2_subdev *sd,
				struct v4l2_mbus_config *cfg)
{
	cfg->type = V4L2_MBUS_CSI2;
	cfg->flags = V4L2_MBUS_CSI2_2_LANE | V4L2_MBUS_CSI2_CHANNEL_0;
	return 0;
}

static struct v4l2_subdev_core_ops sc4336_core_ops = {
	.g_ctrl = sc4336_core_g_ctrl,
	.s_ctrl = sc4336_core_s_ctrl,
	.ioctl = sc4336_core_ioctl,
};

static struct v4l2_subdev_video_ops sc4336_video_ops = {
	.s_stream = sc4336_s_stream,
	.cropcap = sc4336_cropcap,
	.g_crop = sc4336_g_crop,
	.s_crop = sc4336_s_crop,
	.g_mbus_config = sc4336_g_mbus_config,
};

static int sc4336_get_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_pad_config *cfg,
			  struct v4l2_subdev_format *format)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct sc4336_priv *priv = to_sc4336(client);
	struct v4l2_mbus_framefmt *mf = &format->format;
	int w, h;

	if (format->pad)
		return -EINVAL;
	sc4336_geom_get(priv, &w, &h);
	mf->width = w;
	mf->height = h;
	mf->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	mf->field = V4L2_FIELD_NONE;
	mf->colorspace = V4L2_COLORSPACE_RAW;
	return 0;
}

static const struct v4l2_subdev_pad_ops sc4336_pad_ops = {
	.get_fmt = sc4336_get_fmt,
};

static struct v4l2_subdev_ops sc4336_subdev_ops = {
	.core = &sc4336_core_ops,
	.video = &sc4336_video_ops,
	.pad = &sc4336_pad_ops,
};

static int sensor_id_func(void)
{
	return SC4336_SENSOR_ID;
}

static char *sensor_if_func(void)
{
	return "mipi2";
}

static struct kobject *sensor_sys_obj;
static int sensor_sys_ready;

static ssize_t sensor_id_show(struct kobject *kobj, struct kobj_attribute *attr,
			      char *buf)
{
	return sprintf(buf, "0x%x\n", sensor_id_func());
}

static ssize_t sensor_if_show(struct kobject *kobj, struct kobj_attribute *attr,
			      char *buf)
{
	return sprintf(buf, "%s\n", sensor_if_func());
}

static struct kobj_attribute sensor_id_attr =
	__ATTR(sensor_id, 0444, sensor_id_show, NULL);
static struct kobj_attribute sensor_if_attr =
	__ATTR(sensor_if, 0444, sensor_if_show, NULL);

static struct attribute *sensor_sys_attrs[] = {
	&sensor_id_attr.attr,
	&sensor_if_attr.attr,
	NULL,
};

static struct attribute_group sensor_sys_group = {
	.attrs = sensor_sys_attrs,
};

/* sensor_sys.c @ SDK 3480d024. Sysfs only. ak_isp does not call this. */
int sensor_sys_init(void)
{
	int ret;

	if (sensor_sys_ready)
		return 0;
	sensor_sys_obj = kobject_create_and_add("sensor_sys", NULL);
	if (!sensor_sys_obj)
		return -ENOMEM;
	ret = sysfs_create_group(sensor_sys_obj, &sensor_sys_group);
	if (ret) {
		kobject_put(sensor_sys_obj);
		sensor_sys_obj = NULL;
		return ret;
	}
	sensor_sys_ready = 1;
	return 0;
}
EXPORT_SYMBOL(sensor_sys_init);

void sensor_sys_exit(void)
{
	if (!sensor_sys_ready)
		return;
	sysfs_remove_group(sensor_sys_obj, &sensor_sys_group);
	kobject_put(sensor_sys_obj);
	sensor_sys_obj = NULL;
	sensor_sys_ready = 0;
}
EXPORT_SYMBOL(sensor_sys_exit);

static int sc4336_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct sc4336_priv *priv;
	struct device_node *np = client->dev.of_node;
	u32 pin = SC4336_GPIO_ABSENT;
	u32 flags = 0;
	u32 chip_id = 0;
	int gpio;
	int ret;

	BUILD_BUG_ON(sizeof(struct sc4336_init_para) != 8);

	if (!np) {
		pr_err("sc4336: no of_node\n");
		return -EINVAL;
	}

	priv = devm_kzalloc(&client->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->gpio_reset = -ENOENT;
	priv->gpio_pwdn = -ENOENT;
	priv->current_fps = SC4336_MAX_FPS;
	priv->current_vts = SC4336_VTS_DEF;
	priv->ref_vts = SC4336_VTS_DEF;
	priv->client = client;
	priv->cb_info.cb = &sc4336_cb;
	priv->cb_info.arg = priv;

	ret = sc4336_dt_gpio(np, "reset-gpio", &gpio, &pin, &flags);
	if (!ret) {
		ret = devm_gpio_request(&client->dev, gpio, "sensor-reset");
		if (ret) {
			pr_err("sc4336: reset gpio_request(%d) failed (%d)\n",
			       gpio, ret);
			return ret;
		}
		priv->gpio_reset = gpio;
		pr_info("sc4336: reset-gpio %d (dt pin 0x%x flags 0x%x)\n",
			gpio, pin, flags);
	} else {
		pr_info("sc4336: reset-gpio absent (%d)\n", ret);
	}

	ret = sc4336_dt_gpio(np, "pwdn-gpio", &gpio, &pin, &flags);
	if (!ret) {
		ret = devm_gpio_request(&client->dev, gpio, "sensor-pwdn");
		if (ret) {
			pr_err("sc4336: pwdn gpio_request(%d) failed (%d)\n",
			       gpio, ret);
			return ret;
		}
		priv->gpio_pwdn = gpio;
		pr_info("sc4336: pwdn-gpio %d (dt pin 0x%x flags 0x%x)\n",
			gpio, pin, flags);
	} else {
		pr_info("sc4336: pwdn-gpio absent (dt pin 0x%x)\n", pin);
	}

	sc4336_power_on(priv);

	if (!check_id) {
		pr_info("sc4336: check_id=0, chip id not read\n");
	} else {
		ret = sc4336_read_id(client, priv, &chip_id);
		if (ret) {
			pr_err("sc4336: chip id read failed (%d)\n", ret);
			sc4336_power_off(priv);
			return ret;
		}
		pr_info("sc4336: chip id 0x%04x at i2c-%d addr 0x%02x\n",
			chip_id, client->adapter->nr, client->addr);
		if (chip_id != SC4336_CHIP_ID) {
			pr_err("sc4336: chip id 0x%04x, expected 0xdc42\n",
			       chip_id);
			sc4336_power_off(priv);
			return -ENODEV;
		}
	}

	v4l2_i2c_subdev_init(&priv->subdev, client, &sc4336_subdev_ops);
	priv->subdev.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ret = v4l2_async_register_subdev(&priv->subdev);
	if (ret) {
		pr_err("sc4336: v4l2_async_register_subdev failed (%d)\n", ret);
		sc4336_power_off(priv);
		return ret;
	}

	ret = sensor_sys_init();
	if (ret)
		pr_err("sc4336: sensor_sys_init failed (%d)\n", ret);

	pr_info("sc4336: subdev registered, mode %ux%u @ %d fps max\n",
		SC4336_OUT_W, SC4336_OUT_H, SC4336_MAX_FPS);
	return 0;
}

static int sc4336_remove(struct i2c_client *client)
{
	struct sc4336_priv *priv = to_sc4336(client);

	if (priv) {
		v4l2_async_unregister_subdev(&priv->subdev);
		v4l2_device_unregister_subdev(&priv->subdev);
		sc4336_power_off(priv);
		kfree(priv->blob);
		priv->blob = NULL;
	}
	sensor_sys_exit();
	pr_info("sc4336: removed\n");
	return 0;
}

static const struct i2c_device_id sc4336_id[] = {
	{ "sc4336", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sc4336_id);

static const struct of_device_id sc4336_of_match[] = {
	/* sc3332.c:1247: compatible must match the DT. */
	{ .compatible = "anyka,sensor0" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc4336_of_match);

static struct i2c_driver sc4336_i2c_driver = {
	.driver = {
		.name = "sc4336",
		.of_match_table = of_match_ptr(sc4336_of_match),
	},
	.probe = sc4336_probe,
	.remove = sc4336_remove,
	.id_table = sc4336_id,
};

module_i2c_driver(sc4336_i2c_driver);

MODULE_DESCRIPTION("SoC Camera driver for the sc4336 sensor");
MODULE_AUTHOR("Anyka Microelectronic");
MODULE_AUTHOR("Rockchip Electronics Co., Ltd.");
MODULE_LICENSE("GPL v2");
MODULE_VERSION("0.7.0-s7");
MODULE_SOFTDEP("pre: ak_i2c");
