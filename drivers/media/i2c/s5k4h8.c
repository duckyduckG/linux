// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K4H8 8MP raw camera sensor driver
 *
 * Register programming sequences are adapted from the Rockchip vendor
 * driver (Fuzhou Rockchip Electronics Co., Ltd., 2017). Mode select at
 * 0x0100 is written as an 8-bit value (0x01 stream / 0x00 standby).
 *
 * Uses the V4L2 subdev active-state API (init_state, enable_streams).
 * set_fmt and get_selection take a v4l2_subdev_client_info pointer;
 * in-kernel callers pass NULL.
 *
 * Copyright (C) 2017 Fuzhou Rockchip Electronics Co., Ltd.
 * Copyright (C) 2026 Aneesh Pradhan <aneeshpradhan@acm.org>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define S5K4H8_CHIP_ID			0x4088
#define S5K4H8_REG_CHIP_ID		CCI_REG16(0x0000)

/* Mode select register: 8-bit write (not 16-bit 0x0100). */
#define S5K4H8_REG_CTRL_MODE		CCI_REG8(0x0100)
#define S5K4H8_MODE_STANDBY		0x00
#define S5K4H8_MODE_STREAMING		0x01

#define S5K4H8_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K4H8_REG_AGAIN		CCI_REG16(0x0204)
#define S5K4H8_REG_VTS			CCI_REG16(0x0340)

#define S5K4H8_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define S5K4H8_DATA_LANES		4
#define S5K4H8_LINK_FREQ		(280ULL * HZ_PER_MHZ)
/* pixel_rate = link_freq * 2 * lanes / bpp */
#define S5K4H8_PIXEL_RATE		\
	(S5K4H8_LINK_FREQ * 2 * S5K4H8_DATA_LANES / 10)

#define S5K4H8_EXPOSURE_MIN		4
#define S5K4H8_EXPOSURE_MARGIN		4
#define S5K4H8_VTS_MAX			0x1fff
#define S5K4H8_GAIN_MIN			32
#define S5K4H8_GAIN_MAX			1024
#define S5K4H8_GAIN_DEFAULT		32

/* Full array / native size (3264x2448 mode). */
#define S5K4H8_NATIVE_WIDTH		3264
#define S5K4H8_NATIVE_HEIGHT		2448

#define to_s5k4h8(_sd)			container_of(_sd, struct s5k4h8, sd)

static const s64 s5k4h8_link_freq_menu[] = {
	S5K4H8_LINK_FREQ,
};

static const char * const s5k4h8_supply_names[] = {
	"avdd",
	"dovdd",
	"dvdd",
};

#define S5K4H8_NUM_SUPPLIES ARRAY_SIZE(s5k4h8_supply_names)

/* Global / TNP firmware load (page FCFC via 0x6f12). */
static const struct cci_reg_sequence s5k4h8_global_regs[] = {
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1fd0 },
	{ CCI_REG16(0x6f12), 0x0448 },
	{ CCI_REG16(0x6f12), 0x0349 },
	{ CCI_REG16(0x6f12), 0x0160 },
	{ CCI_REG16(0x6f12), 0xc26a },
	{ CCI_REG16(0x6f12), 0x511a },
	{ CCI_REG16(0x6f12), 0x8180 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x60b8 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x20e8 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x13a0 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x38b5 },
	{ CCI_REG16(0x6f12), 0x0021 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x8df8 },
	{ CCI_REG16(0x6f12), 0x0010 },
	{ CCI_REG16(0x6f12), 0x00f5 },
	{ CCI_REG16(0x6f12), 0xb470 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x6946 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x59f8 },
	{ CCI_REG16(0x6f12), 0x9df8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xff28 },
	{ CCI_REG16(0x6f12), 0x05d0 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x08b1 },
	{ CCI_REG16(0x6f12), 0x04f2 },
	{ CCI_REG16(0x6f12), 0x6914 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x38bd },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0xf8e7 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x92b0 },
	{ CCI_REG16(0x6f12), 0x0c46 },
	{ CCI_REG16(0x6f12), 0x4822 },
	{ CCI_REG16(0x6f12), 0x6946 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x46f8 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x6946 },
	{ CCI_REG16(0x6f12), 0x04eb },
	{ CCI_REG16(0x6f12), 0x4003 },
	{ CCI_REG16(0x6f12), 0x0a5c },
	{ CCI_REG16(0x6f12), 0x02f0 },
	{ CCI_REG16(0x6f12), 0x0f02 },
	{ CCI_REG16(0x6f12), 0x04f8 },
	{ CCI_REG16(0x6f12), 0x1020 },
	{ CCI_REG16(0x6f12), 0x0a5c },
	{ CCI_REG16(0x6f12), 0x401c },
	{ CCI_REG16(0x6f12), 0x1209 },
	{ CCI_REG16(0x6f12), 0x5a70 },
	{ CCI_REG16(0x6f12), 0x4828 },
	{ CCI_REG16(0x6f12), 0xf2d3 },
	{ CCI_REG16(0x6f12), 0x12b0 },
	{ CCI_REG16(0x6f12), 0x10bd },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x164e },
	{ CCI_REG16(0x6f12), 0x0f46 },
	{ CCI_REG16(0x6f12), 0x06f1 },
	{ CCI_REG16(0x6f12), 0x1105 },
	{ CCI_REG16(0x6f12), 0xa236 },
	{ CCI_REG16(0x6f12), 0xb0b1 },
	{ CCI_REG16(0x6f12), 0x1449 },
	{ CCI_REG16(0x6f12), 0x1248 },
	{ CCI_REG16(0x6f12), 0x0968 },
	{ CCI_REG16(0x6f12), 0x0078 },
	{ CCI_REG16(0x6f12), 0xb1f8 },
	{ CCI_REG16(0x6f12), 0x6a10 },
	{ CCI_REG16(0x6f12), 0xc007 },
	{ CCI_REG16(0x6f12), 0x0ed0 },
	{ CCI_REG16(0x6f12), 0x0846 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0xbeff },
	{ CCI_REG16(0x6f12), 0x84b2 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0xd0ff },
	{ CCI_REG16(0x6f12), 0x4ff4 },
	{ CCI_REG16(0x6f12), 0x9072 },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x04f1 },
	{ CCI_REG16(0x6f12), 0x4800 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x16f8 },
	{ CCI_REG16(0x6f12), 0x002f },
	{ CCI_REG16(0x6f12), 0x05d0 },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x13b8 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf081 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x5501 },
	{ CCI_REG16(0x6f12), 0x0348 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x10b8 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x0c40 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x0560 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x152d },
	{ CCI_REG16(0x6f12), 0x48f6 },
	{ CCI_REG16(0x6f12), 0x296c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x41f2 },
	{ CCI_REG16(0x6f12), 0x950c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x49f2 },
	{ CCI_REG16(0x6f12), 0x514c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x4088 },
	{ CCI_REG16(0x6f12), 0x0166 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x5360), 0x0004 },
	{ CCI_REG16(0x3078), 0x0059 },
	{ CCI_REG16(0x307c), 0x0025 },
	{ CCI_REG16(0x36d0), 0x00dd },
	{ CCI_REG16(0x36d2), 0x0100 },
	{ CCI_REG16(0x306a), 0x00ef },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x602a), 0x6214 },
	{ CCI_REG16(0x6f12), 0x7971 },
	{ CCI_REG16(0x602a), 0x6218 },
	{ CCI_REG16(0x6f12), 0x7150 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0ec6 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf490), 0x0030 },
	{ CCI_REG16(0xf47a), 0x0012 },
	{ CCI_REG16(0xf428), 0x0200 },
	{ CCI_REG16(0xf48e), 0x0010 },
	{ CCI_REG16(0xf45c), 0x0004 },
	{ CCI_REG16(0x0b04), 0x0101 },
	{ CCI_REG16(0x0b00), 0x0080 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0c40 },
	{ CCI_REG16(0x6f12), 0x0140 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0202), 0x0465 },
	{ CCI_REG16(0x31aa), 0x0004 },
	{ CCI_REG16(0x1006), 0x0006 },
	{ CCI_REG16(0x31fa), 0x0000 },
	{ CCI_REG16(0x020e), 0x0100 },
};

/* 3264x2448 @ ~25fps, 4-lane, link ~280 MHz */
static const struct cci_reg_sequence s5k4h8_3264x2448_regs[] = {
	{ CCI_REG16(0x0200), 0x0618 },
	{ CCI_REG16(0x0344), 0x0008 },
	{ CCI_REG16(0x0348), 0x0cc7 },
	{ CCI_REG16(0x0346), 0x0008 },
	{ CCI_REG16(0x034a), 0x0997 },
	{ CCI_REG16(0x034c), 0x0cc0 },
	{ CCI_REG16(0x034e), 0x0990 },
	{ CCI_REG16(0x0342), 0x0ea0 },
	{ CCI_REG16(0x0340), 0x09bc },
	{ CCI_REG16(0x0900), 0x0111 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0400), 0x0002 },
	{ CCI_REG16(0x0404), 0x0010 },
	{ CCI_REG16(0x0114), 0x0330 },
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0300), 0x0005 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x008c },
	{ CCI_REG16(0x030c), 0x0006 },
	{ CCI_REG16(0x030e), 0x008c },
	{ CCI_REG16(0x3008), 0x0000 },
};

/* 1632x1224 2x2 binning @ ~30fps */
static const struct cci_reg_sequence s5k4h8_1632x1224_regs[] = {
	{ CCI_REG16(0x0200), 0x0800 },
	{ CCI_REG16(0x0344), 0x0008 },
	{ CCI_REG16(0x0348), 0x0cc7 },
	{ CCI_REG16(0x0346), 0x0008 },
	{ CCI_REG16(0x034a), 0x0997 },
	{ CCI_REG16(0x034c), 0x0660 },
	{ CCI_REG16(0x034e), 0x04c8 },
	{ CCI_REG16(0x0342), 0x0ea0 },
	{ CCI_REG16(0x0340), 0x04e0 },
	{ CCI_REG16(0x0900), 0x0212 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x0400), 0x0002 },
	{ CCI_REG16(0x0404), 0x0020 },
	{ CCI_REG16(0x0114), 0x0330 },
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0300), 0x0005 },
	{ CCI_REG16(0x0302), 0x0002 },
	{ CCI_REG16(0x0304), 0x0004 },
	{ CCI_REG16(0x0306), 0x0075 },
	{ CCI_REG16(0x030c), 0x0006 },
	{ CCI_REG16(0x030e), 0x008c },
	{ CCI_REG16(0x3008), 0x0000 },
};

struct s5k4h8_mode {
	u32 width;
	u32 height;
	u32 hts_def;
	u32 vts_def;
	u32 exp_def;
	const struct cci_reg_sequence *reg_list;
	unsigned int num_regs;
};

static const struct s5k4h8_mode s5k4h8_modes[] = {
	{
		.width = 1632,
		.height = 1224,
		.exp_def = 0x04b0,
		.hts_def = 0x0ea0,
		.vts_def = 0x04e0,
		.reg_list = s5k4h8_1632x1224_regs,
		.num_regs = ARRAY_SIZE(s5k4h8_1632x1224_regs),
	},
	{
		.width = 3264,
		.height = 2448,
		.exp_def = 0x09b0,
		.hts_def = 0x0ea0,
		.vts_def = 0x09bc,
		.reg_list = s5k4h8_3264x2448_regs,
		.num_regs = ARRAY_SIZE(s5k4h8_3264x2448_regs),
	},
};

struct s5k4h8 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[S5K4H8_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *again;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	const struct s5k4h8_mode *cur_mode;
	struct mutex mutex; /* Protects streaming and active format */
	bool global_inited;
};

static int s5k4h8_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k4h8 *s5k4h8 = to_s5k4h8(sd);
	int ret;

	/* Power sequence: supplies → MCLK → XSHUTDOWN deassert + settle. */
	ret = regulator_bulk_enable(S5K4H8_NUM_SUPPLIES, s5k4h8->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(s5k4h8->mclk);
	if (ret)
		goto disable_regs;

	/* Release XSHUTDOWN (active-low). */
	gpiod_set_value_cansleep(s5k4h8->reset_gpio, 0);
	fsleep(10 * USEC_PER_MSEC);

	s5k4h8->global_inited = false;
	return 0;

disable_regs:
	regulator_bulk_disable(S5K4H8_NUM_SUPPLIES, s5k4h8->supplies);
	return ret;
}

static int s5k4h8_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k4h8 *s5k4h8 = to_s5k4h8(sd);

	gpiod_set_value_cansleep(s5k4h8->reset_gpio, 1);
	clk_disable_unprepare(s5k4h8->mclk);
	regulator_bulk_disable(S5K4H8_NUM_SUPPLIES, s5k4h8->supplies);
	s5k4h8->global_inited = false;
	return 0;
}

static int s5k4h8_identify(struct s5k4h8 *s5k4h8)
{
	u64 val = 0;
	int ret, attempt;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = cci_read(s5k4h8->regmap, S5K4H8_REG_CHIP_ID, &val, NULL);
		if (!ret && val == S5K4H8_CHIP_ID) {
			dev_info(s5k4h8->dev, "Detected S5K4H8 sensor (id 0x%04x)\n",
				 S5K4H8_CHIP_ID);
			return 0;
		}
		fsleep(10 * USEC_PER_MSEC);
	}

	if (ret)
		return ret;

	dev_err(s5k4h8->dev, "chip id 0x%04llx (want 0x%04x)\n",
		val, S5K4H8_CHIP_ID);
	return -ENODEV;
}

static int s5k4h8_write_globals(struct s5k4h8 *s5k4h8)
{
	int ret = 0;

	if (s5k4h8->global_inited)
		return 0;

	cci_multi_reg_write(s5k4h8->regmap, s5k4h8_global_regs,
			    ARRAY_SIZE(s5k4h8_global_regs), &ret);
	if (!ret)
		s5k4h8->global_inited = true;
	return ret;
}

static int s5k4h8_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k4h8 *s5k4h8 = container_of(ctrl->handler, struct s5k4h8,
					     ctrl_handler);
	s64 max;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		max = s5k4h8->cur_mode->height + ctrl->val -
		      S5K4H8_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k4h8->exposure,
					 S5K4H8_EXPOSURE_MIN, max, 1,
					 min_t(s64, s5k4h8->exposure->val,
					       max));
	}

	if (pm_runtime_get_if_in_use(s5k4h8->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(s5k4h8->regmap, S5K4H8_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(s5k4h8->regmap, S5K4H8_REG_AGAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(s5k4h8->regmap, S5K4H8_REG_VTS,
			  s5k4h8->cur_mode->height + ctrl->val, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(s5k4h8->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k4h8_ctrl_ops = {
	.s_ctrl = s5k4h8_set_ctrl,
};

static int s5k4h8_init_controls(struct s5k4h8 *s5k4h8)
{
	struct v4l2_fwnode_device_properties props;
	const struct s5k4h8_mode *mode = s5k4h8->cur_mode;
	struct v4l2_ctrl_handler *hdl = &s5k4h8->ctrl_handler;
	s64 exposure_max, vblank_def, hblank;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 8);
	if (ret)
		return ret;
	hdl->lock = &s5k4h8->mutex;

	s5k4h8->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL,
						   V4L2_CID_LINK_FREQ,
						   0, 0,
						   s5k4h8_link_freq_menu);
	if (s5k4h8->link_freq)
		s5k4h8->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5k4h8->pixel_rate = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
					       0, S5K4H8_PIXEL_RATE, 1,
					       S5K4H8_PIXEL_RATE);

	hblank = mode->hts_def - mode->width;
	s5k4h8->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (s5k4h8->hblank)
		s5k4h8->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank_def = mode->vts_def - mode->height;
	s5k4h8->vblank = v4l2_ctrl_new_std(hdl, &s5k4h8_ctrl_ops,
					   V4L2_CID_VBLANK, vblank_def,
					   S5K4H8_VTS_MAX - mode->height, 1,
					   vblank_def);

	exposure_max = mode->vts_def - S5K4H8_EXPOSURE_MARGIN;
	s5k4h8->exposure = v4l2_ctrl_new_std(hdl, &s5k4h8_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K4H8_EXPOSURE_MIN, exposure_max,
					     1, mode->exp_def);

	s5k4h8->again = v4l2_ctrl_new_std(hdl, &s5k4h8_ctrl_ops,
					  V4L2_CID_ANALOGUE_GAIN,
					  S5K4H8_GAIN_MIN, S5K4H8_GAIN_MAX, 1,
					  S5K4H8_GAIN_DEFAULT);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(s5k4h8->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &s5k4h8_ctrl_ops, &props);
	if (ret)
		goto err_free;

	s5k4h8->sd.ctrl_handler = hdl;
	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static void s5k4h8_update_pad_format(const struct s5k4h8_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k4h8_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k4h8 *s5k4h8 = to_s5k4h8(sd);
	const struct s5k4h8_mode *mode;
	struct v4l2_mbus_framefmt *format;
	struct v4l2_rect *crop;
	s64 hblank, vblank_def, exposure_max;

	mode = v4l2_find_nearest_size(s5k4h8_modes, ARRAY_SIZE(s5k4h8_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	s5k4h8_update_pad_format(mode, &fmt->format);
	format = v4l2_subdev_state_get_format(state, 0);
	*format = fmt->format;

	/*
	 * Both modes read the full pixel array; 1632x1224 is 2x2 binning of
	 * the native 3264x2448 array (not a windowed crop).
	 */
	crop = v4l2_subdev_state_get_crop(state, 0);
	crop->left = 0;
	crop->top = 0;
	crop->width = S5K4H8_NATIVE_WIDTH;
	crop->height = S5K4H8_NATIVE_HEIGHT;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		s5k4h8->cur_mode = mode;

		hblank = mode->hts_def - mode->width;
		__v4l2_ctrl_modify_range(s5k4h8->hblank, hblank, hblank, 1,
					 hblank);

		vblank_def = mode->vts_def - mode->height;
		__v4l2_ctrl_modify_range(s5k4h8->vblank, vblank_def,
					 S5K4H8_VTS_MAX - mode->height, 1,
					 vblank_def);

		exposure_max = mode->vts_def - S5K4H8_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k4h8->exposure,
					 S5K4H8_EXPOSURE_MIN, exposure_max, 1,
					 min_t(s64, mode->exp_def,
					       exposure_max));
	}

	return 0;
}

static int s5k4h8_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	return 0;
}

static int s5k4h8_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(s5k4h8_modes) ||
	    fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = s5k4h8_modes[fse->index].width;
	fse->max_width = s5k4h8_modes[fse->index].width;
	fse->min_height = s5k4h8_modes[fse->index].height;
	fse->max_height = s5k4h8_modes[fse->index].height;
	return 0;
}

static int s5k4h8_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;

	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = S5K4H8_NATIVE_WIDTH;
		sel->r.height = S5K4H8_NATIVE_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int s5k4h8_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k4h8 *s5k4h8 = to_s5k4h8(sd);
	struct v4l2_mbus_framefmt *fmt;
	const struct s5k4h8_mode *mode;
	int ret;

	fmt = v4l2_subdev_state_get_format(state, 0);
	mode = v4l2_find_nearest_size(s5k4h8_modes, ARRAY_SIZE(s5k4h8_modes),
				      width, height, fmt->width, fmt->height);

	ret = pm_runtime_resume_and_get(s5k4h8->dev);
	if (ret < 0)
		return ret;

	ret = s5k4h8_write_globals(s5k4h8);
	if (ret)
		goto err_pm;

	cci_multi_reg_write(s5k4h8->regmap, mode->reg_list, mode->num_regs,
			    &ret);
	if (ret)
		goto err_pm;

	ret = __v4l2_ctrl_handler_setup(s5k4h8->sd.ctrl_handler);
	if (ret)
		goto err_pm;

	cci_write(s5k4h8->regmap, S5K4H8_REG_CTRL_MODE,
		  S5K4H8_MODE_STREAMING, &ret);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_put(s5k4h8->dev);
	return ret;
}

static int s5k4h8_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k4h8 *s5k4h8 = to_s5k4h8(sd);
	int ret;

	ret = cci_write(s5k4h8->regmap, S5K4H8_REG_CTRL_MODE,
			S5K4H8_MODE_STANDBY, NULL);
	if (ret)
		dev_err(s5k4h8->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(s5k4h8->dev);
	return ret;
}

static int s5k4h8_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k4h8 *s5k4h8 = to_s5k4h8(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = s5k4h8->cur_mode->width,
			.height = s5k4h8->cur_mode->height,
		},
	};

	return s5k4h8_set_pad_format(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5k4h8_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k4h8_pad_ops = {
	.enum_mbus_code = s5k4h8_enum_mbus_code,
	.enum_frame_size = s5k4h8_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k4h8_set_pad_format,
	.get_selection = s5k4h8_get_selection,
	.enable_streams = s5k4h8_enable_streams,
	.disable_streams = s5k4h8_disable_streams,
};

static const struct v4l2_subdev_ops s5k4h8_subdev_ops = {
	.video = &s5k4h8_video_ops,
	.pad = &s5k4h8_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k4h8_internal_ops = {
	.init_state = s5k4h8_init_state,
};

static const struct media_entity_operations s5k4h8_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k4h8_check_hwcfg(struct s5k4h8 *s5k4h8)
{
	struct fwnode_handle *endpoint;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(s5k4h8->dev),
						  NULL);
	if (!endpoint)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &bus_cfg);
	fwnode_handle_put(endpoint);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K4H8_DATA_LANES) {
		dev_err(s5k4h8->dev, "expected %u data lanes, got %u\n",
			S5K4H8_DATA_LANES,
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k4h8->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k4h8_link_freq_menu,
				       ARRAY_SIZE(s5k4h8_link_freq_menu),
				       &freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int s5k4h8_probe(struct i2c_client *client)
{
	struct s5k4h8 *s5k4h8;
	unsigned long mclk_rate;
	unsigned int i;
	int ret;

	s5k4h8 = devm_kzalloc(&client->dev, sizeof(*s5k4h8), GFP_KERNEL);
	if (!s5k4h8)
		return -ENOMEM;

	s5k4h8->dev = &client->dev;
	s5k4h8->cur_mode = &s5k4h8_modes[1]; /* prefer full-res 3264x2448 */
	v4l2_i2c_subdev_init(&s5k4h8->sd, client, &s5k4h8_subdev_ops);
	s5k4h8->sd.internal_ops = &s5k4h8_internal_ops;

	s5k4h8->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k4h8->regmap))
		return dev_err_probe(s5k4h8->dev, PTR_ERR(s5k4h8->regmap),
				     "failed to init CCI regmap\n");

	s5k4h8->mclk = devm_v4l2_sensor_clk_get(s5k4h8->dev, NULL);
	if (IS_ERR(s5k4h8->mclk))
		return dev_err_probe(s5k4h8->dev, PTR_ERR(s5k4h8->mclk),
				     "failed to get mclk\n");

	mclk_rate = clk_get_rate(s5k4h8->mclk);
	if (mclk_rate != S5K4H8_MCLK_FREQ)
		return dev_err_probe(s5k4h8->dev, -EINVAL,
				     "mclk rate must be %lu Hz, got %lu\n",
				     S5K4H8_MCLK_FREQ, mclk_rate);

	ret = s5k4h8_check_hwcfg(s5k4h8);
	if (ret)
		return dev_err_probe(s5k4h8->dev, ret,
				     "invalid hardware config\n");

	s5k4h8->reset_gpio = devm_gpiod_get(s5k4h8->dev, "reset",
					    GPIOD_OUT_HIGH);
	if (IS_ERR(s5k4h8->reset_gpio))
		return dev_err_probe(s5k4h8->dev, PTR_ERR(s5k4h8->reset_gpio),
				     "failed to get reset-gpios\n");

	for (i = 0; i < S5K4H8_NUM_SUPPLIES; i++)
		s5k4h8->supplies[i].supply = s5k4h8_supply_names[i];

	ret = devm_regulator_bulk_get(s5k4h8->dev, S5K4H8_NUM_SUPPLIES,
				      s5k4h8->supplies);
	if (ret)
		return dev_err_probe(s5k4h8->dev, ret,
				     "failed to get regulators\n");

	dev_set_drvdata(s5k4h8->dev, &s5k4h8->sd);

	ret = s5k4h8_power_on(s5k4h8->dev);
	if (ret)
		return ret;

	ret = s5k4h8_identify(s5k4h8);
	if (ret)
		goto err_power;

	mutex_init(&s5k4h8->mutex);

	ret = s5k4h8_init_controls(s5k4h8);
	if (ret)
		goto err_destroy_mutex;

	s5k4h8->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k4h8->sd.entity.ops = &s5k4h8_entity_ops;
	s5k4h8->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k4h8->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k4h8->sd.entity, 1, &s5k4h8->pad);
	if (ret)
		goto err_ctrls;

	s5k4h8->sd.state_lock = s5k4h8->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&s5k4h8->sd);
	if (ret)
		goto err_entity;

	ret = v4l2_async_register_subdev_sensor(&s5k4h8->sd);
	if (ret)
		goto err_subdev;

	pm_runtime_set_active(s5k4h8->dev);
	pm_runtime_enable(s5k4h8->dev);
	pm_runtime_set_autosuspend_delay(s5k4h8->dev, 1000);
	pm_runtime_use_autosuspend(s5k4h8->dev);
	pm_runtime_idle(s5k4h8->dev);

	return 0;

err_subdev:
	v4l2_subdev_cleanup(&s5k4h8->sd);
err_entity:
	media_entity_cleanup(&s5k4h8->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&s5k4h8->ctrl_handler);
err_destroy_mutex:
	mutex_destroy(&s5k4h8->mutex);
err_power:
	s5k4h8_power_off(s5k4h8->dev);
	return ret;
}

static void s5k4h8_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k4h8 *s5k4h8 = to_s5k4h8(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s5k4h8->ctrl_handler);
	mutex_destroy(&s5k4h8->mutex);
	pm_runtime_disable(s5k4h8->dev);
	if (!pm_runtime_status_suspended(s5k4h8->dev))
		s5k4h8_power_off(s5k4h8->dev);
	pm_runtime_set_suspended(s5k4h8->dev);
}

static const struct dev_pm_ops s5k4h8_pm_ops = {
	SET_RUNTIME_PM_OPS(s5k4h8_power_off, s5k4h8_power_on, NULL)
};

static const struct of_device_id s5k4h8_of_match[] = {
	{ .compatible = "samsung,s5k4h8" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k4h8_of_match);

static struct i2c_driver s5k4h8_i2c_driver = {
	.driver = {
		.name = "s5k4h8",
		.pm = &s5k4h8_pm_ops,
		.of_match_table = s5k4h8_of_match,
	},
	.probe = s5k4h8_probe,
	.remove = s5k4h8_remove,
};
module_i2c_driver(s5k4h8_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K4H8 camera sensor driver");
MODULE_AUTHOR("Aneesh Pradhan <aneeshpradhan@acm.org>");
MODULE_LICENSE("GPL");
