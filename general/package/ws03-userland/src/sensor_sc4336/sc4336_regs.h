/* SPDX-License-Identifier: GPL-2.0 */
/*
 * SC4336 2560x1440 linear 10-bit init list.
 *
 * Copyright (C) 2020 Rockchip Electronics Co., Ltd.
 *
 * Copied, in order, from sc4336_linear_10_2560x1440_regs[] in
 * drivers/media/i2c/sc4336.c (rockchip-linux/kernel,
 * develop-5.10). The REG_NULL terminator is not a write and is
 * not included. 0x36e9 and 0x37f9 are written twice in that
 * file (PLL hold, then the final value). Both writes are kept.
 */
#ifndef SC4336_REGS_H
#define SC4336_REGS_H

struct sc4336_reg {
	u16 addr;
	u8 val;
};

static const struct sc4336_reg sc4336_mode_regs[] = {
	{0x0103, 0x01}, /* rockchip sc4336.c:180 */
	{0x36e9, 0x80}, /* rockchip sc4336.c:181 */
	{0x37f9, 0x80}, /* rockchip sc4336.c:182 */
	{0x301f, 0x03}, /* rockchip sc4336.c:183 */
	{0x30b8, 0x44}, /* rockchip sc4336.c:184 */
	{0x3253, 0x10}, /* rockchip sc4336.c:185 */
	{0x3301, 0x0a}, /* rockchip sc4336.c:186 */
	{0x3302, 0xff}, /* rockchip sc4336.c:187 */
	{0x3305, 0x00}, /* rockchip sc4336.c:188 */
	{0x3306, 0x90}, /* rockchip sc4336.c:189 */
	{0x3308, 0x08}, /* rockchip sc4336.c:190 */
	{0x330a, 0x01}, /* rockchip sc4336.c:191 */
	{0x330b, 0xb0}, /* rockchip sc4336.c:192 */
	{0x330d, 0xf0}, /* rockchip sc4336.c:193 */
	{0x3333, 0x10}, /* rockchip sc4336.c:194 */
	{0x335e, 0x06}, /* rockchip sc4336.c:195 */
	{0x335f, 0x0a}, /* rockchip sc4336.c:196 */
	{0x3364, 0x5e}, /* rockchip sc4336.c:197 */
	{0x337d, 0x0e}, /* rockchip sc4336.c:198 */
	{0x338f, 0x20}, /* rockchip sc4336.c:199 */
	{0x3390, 0x08}, /* rockchip sc4336.c:200 */
	{0x3391, 0x09}, /* rockchip sc4336.c:201 */
	{0x3392, 0x0f}, /* rockchip sc4336.c:202 */
	{0x3393, 0x18}, /* rockchip sc4336.c:203 */
	{0x3394, 0x60}, /* rockchip sc4336.c:204 */
	{0x3395, 0xff}, /* rockchip sc4336.c:205 */
	{0x3396, 0x08}, /* rockchip sc4336.c:206 */
	{0x3397, 0x09}, /* rockchip sc4336.c:207 */
	{0x3398, 0x0f}, /* rockchip sc4336.c:208 */
	{0x3399, 0x0a}, /* rockchip sc4336.c:209 */
	{0x339a, 0x18}, /* rockchip sc4336.c:210 */
	{0x339b, 0x60}, /* rockchip sc4336.c:211 */
	{0x339c, 0xff}, /* rockchip sc4336.c:212 */
	{0x33a2, 0x04}, /* rockchip sc4336.c:213 */
	{0x33ad, 0x0c}, /* rockchip sc4336.c:214 */
	{0x33b2, 0x40}, /* rockchip sc4336.c:215 */
	{0x33b3, 0x30}, /* rockchip sc4336.c:216 */
	{0x33f8, 0x00}, /* rockchip sc4336.c:217 */
	{0x33f9, 0xa0}, /* rockchip sc4336.c:218 */
	{0x33fa, 0x00}, /* rockchip sc4336.c:219 */
	{0x33fb, 0xe0}, /* rockchip sc4336.c:220 */
	{0x33fc, 0x09}, /* rockchip sc4336.c:221 */
	{0x33fd, 0x1f}, /* rockchip sc4336.c:222 */
	{0x349f, 0x03}, /* rockchip sc4336.c:223 */
	{0x34a6, 0x09}, /* rockchip sc4336.c:224 */
	{0x34a7, 0x1f}, /* rockchip sc4336.c:225 */
	{0x34a8, 0x28}, /* rockchip sc4336.c:226 */
	{0x34a9, 0x28}, /* rockchip sc4336.c:227 */
	{0x34aa, 0x01}, /* rockchip sc4336.c:228 */
	{0x34ab, 0xd0}, /* rockchip sc4336.c:229 */
	{0x34ac, 0x02}, /* rockchip sc4336.c:230 */
	{0x34ad, 0x10}, /* rockchip sc4336.c:231 */
	{0x34f8, 0x1f}, /* rockchip sc4336.c:232 */
	{0x34f9, 0x20}, /* rockchip sc4336.c:233 */
	{0x3630, 0xc0}, /* rockchip sc4336.c:234 */
	{0x3631, 0x84}, /* rockchip sc4336.c:235 */
	{0x3633, 0x44}, /* rockchip sc4336.c:236 */
	{0x3637, 0x4c}, /* rockchip sc4336.c:237 */
	{0x3641, 0x38}, /* rockchip sc4336.c:238 */
	{0x3670, 0x56}, /* rockchip sc4336.c:239 */
	{0x3674, 0xc0}, /* rockchip sc4336.c:240 */
	{0x3675, 0xa0}, /* rockchip sc4336.c:241 */
	{0x3676, 0xa0}, /* rockchip sc4336.c:242 */
	{0x3677, 0x84}, /* rockchip sc4336.c:243 */
	{0x3678, 0x88}, /* rockchip sc4336.c:244 */
	{0x3679, 0x8d}, /* rockchip sc4336.c:245 */
	{0x367c, 0x09}, /* rockchip sc4336.c:246 */
	{0x367d, 0x0b}, /* rockchip sc4336.c:247 */
	{0x367e, 0x08}, /* rockchip sc4336.c:248 */
	{0x367f, 0x0f}, /* rockchip sc4336.c:249 */
	{0x3696, 0x44}, /* rockchip sc4336.c:250 */
	{0x3697, 0x54}, /* rockchip sc4336.c:251 */
	{0x3698, 0x54}, /* rockchip sc4336.c:252 */
	{0x36a0, 0x0f}, /* rockchip sc4336.c:253 */
	{0x36a1, 0x1f}, /* rockchip sc4336.c:254 */
	{0x36b0, 0x81}, /* rockchip sc4336.c:255 */
	{0x36b1, 0x83}, /* rockchip sc4336.c:256 */
	{0x36b2, 0x85}, /* rockchip sc4336.c:257 */
	{0x36b3, 0x8b}, /* rockchip sc4336.c:258 */
	{0x36b4, 0x09}, /* rockchip sc4336.c:259 */
	{0x36b5, 0x0b}, /* rockchip sc4336.c:260 */
	{0x36b6, 0x0f}, /* rockchip sc4336.c:261 */
	{0x36ea, 0x07}, /* rockchip sc4336.c:262 */
	{0x36eb, 0x04}, /* rockchip sc4336.c:263 */
	{0x36ec, 0x0c}, /* rockchip sc4336.c:264 */
	{0x36ed, 0xaa}, /* rockchip sc4336.c:265 */
	{0x370f, 0x01}, /* rockchip sc4336.c:266 */
	{0x3722, 0x09}, /* rockchip sc4336.c:267 */
	{0x3724, 0x21}, /* rockchip sc4336.c:268 */
	{0x3771, 0x09}, /* rockchip sc4336.c:269 */
	{0x3772, 0x05}, /* rockchip sc4336.c:270 */
	{0x3773, 0x05}, /* rockchip sc4336.c:271 */
	{0x377a, 0x0f}, /* rockchip sc4336.c:272 */
	{0x377b, 0x1f}, /* rockchip sc4336.c:273 */
	{0x37fa, 0x07}, /* rockchip sc4336.c:274 */
	{0x37fb, 0x31}, /* rockchip sc4336.c:275 */
	{0x37fc, 0x11}, /* rockchip sc4336.c:276 */
	{0x37fd, 0x16}, /* rockchip sc4336.c:277 */
	{0x3905, 0x8c}, /* rockchip sc4336.c:278 */
	{0x391d, 0x04}, /* rockchip sc4336.c:279 */
	{0x3926, 0x21}, /* rockchip sc4336.c:280 */
	{0x3933, 0x80}, /* rockchip sc4336.c:281 */
	{0x3934, 0x03}, /* rockchip sc4336.c:282 */
	{0x3935, 0x00}, /* rockchip sc4336.c:283 */
	{0x3936, 0x08}, /* rockchip sc4336.c:284 */
	{0x3937, 0x74}, /* rockchip sc4336.c:285 */
	{0x3938, 0x6f}, /* rockchip sc4336.c:286 */
	{0x3939, 0x00}, /* rockchip sc4336.c:287 */
	{0x393a, 0x00}, /* rockchip sc4336.c:288 */
	{0x39dc, 0x02}, /* rockchip sc4336.c:289 */
	{0x3e00, 0x00}, /* rockchip sc4336.c:290 */
	{0x3e01, 0x5d}, /* rockchip sc4336.c:291 */
	{0x3e02, 0x40}, /* rockchip sc4336.c:292 */
	{0x440e, 0x02}, /* rockchip sc4336.c:293 */
	{0x4509, 0x28}, /* rockchip sc4336.c:294 */
	{0x450d, 0x32}, /* rockchip sc4336.c:295 */
	{0x5000, 0x06}, /* rockchip sc4336.c:296 */
	{0x5799, 0x46}, /* rockchip sc4336.c:297 */
	{0x579a, 0x77}, /* rockchip sc4336.c:298 */
	{0x57d9, 0x46}, /* rockchip sc4336.c:299 */
	{0x57da, 0x77}, /* rockchip sc4336.c:300 */
	{0x5ae0, 0xfe}, /* rockchip sc4336.c:301 */
	{0x5ae1, 0x40}, /* rockchip sc4336.c:302 */
	{0x5ae2, 0x38}, /* rockchip sc4336.c:303 */
	{0x5ae3, 0x30}, /* rockchip sc4336.c:304 */
	{0x5ae4, 0x28}, /* rockchip sc4336.c:305 */
	{0x5ae5, 0x38}, /* rockchip sc4336.c:306 */
	{0x5ae6, 0x30}, /* rockchip sc4336.c:307 */
	{0x5ae7, 0x28}, /* rockchip sc4336.c:308 */
	{0x5ae8, 0x3f}, /* rockchip sc4336.c:309 */
	{0x5ae9, 0x34}, /* rockchip sc4336.c:310 */
	{0x5aea, 0x2c}, /* rockchip sc4336.c:311 */
	{0x5aeb, 0x3f}, /* rockchip sc4336.c:312 */
	{0x5aec, 0x34}, /* rockchip sc4336.c:313 */
	{0x5aed, 0x2c}, /* rockchip sc4336.c:314 */
	{0x36e9, 0x53}, /* rockchip sc4336.c:315 */
	{0x37f9, 0x23}, /* rockchip sc4336.c:316 */
	{0x320e, 0x07}, /* rockchip sc4336.c:317 */
	{0x320f, 0x08}, /* rockchip sc4336.c:318 */
};

#endif
