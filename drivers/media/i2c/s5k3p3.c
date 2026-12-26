// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * Samsung S5K3P3 16MP raw camera sensor driver (MIPI CSI-2, 4-lane, 24 MHz MCLK).
 *
 * Supports:
 *  - 2316x1740 SGRBG10 (2x2 binned, 360 MHz MIPI link)
 *  - 4632x3480 SGRBG10 (full 16MP, 744 MHz MIPI link)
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

#define S5K3P3_CHIP_ID			0x3103
#define S5K3P3_REG_CHIP_ID		CCI_REG16(0x0000)

#define S5K3P3_REG_CTRL_MODE		CCI_REG16(0x0100)
#define S5K3P3_MODE_STANDBY		0x0000
#define S5K3P3_MODE_STREAMING		0x0100

#define S5K3P3_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K3P3_REG_AGAIN		CCI_REG16(0x0204)
#define S5K3P3_REG_VTS			CCI_REG16(0x0340)

#define S5K3P3_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define S5K3P3_DATA_LANES		4

#define S5K3P3_LINK_FREQ_BIN		(360ULL * HZ_PER_MHZ)
#define S5K3P3_LINK_FREQ_FULL		(744ULL * HZ_PER_MHZ)

#define S5K3P3_PIXEL_RATE_BIN		\
	(S5K3P3_LINK_FREQ_BIN * 2 * S5K3P3_DATA_LANES / 10)
#define S5K3P3_PIXEL_RATE_FULL		\
	(S5K3P3_LINK_FREQ_FULL * 2 * S5K3P3_DATA_LANES / 10)

#define S5K3P3_EXPOSURE_MIN		4
#define S5K3P3_EXPOSURE_MARGIN		8
#define S5K3P3_VTS_MAX			0xffff
#define S5K3P3_GAIN_MIN			32
#define S5K3P3_GAIN_MAX			512
#define S5K3P3_GAIN_DEFAULT		32

#define S5K3P3_NATIVE_WIDTH		4632
#define S5K3P3_NATIVE_HEIGHT		3480

#define to_s5k3p3(_sd)			container_of(_sd, struct s5k3p3, sd)

static const s64 s5k3p3_link_freq_menu[] = {
	S5K3P3_LINK_FREQ_BIN,
	S5K3P3_LINK_FREQ_FULL,
};

static const char * const s5k3p3_supply_names[] = {
	"avdd",
	"dovdd",
	"dvdd",
};

#define S5K3P3_NUM_SUPPLIES ARRAY_SIZE(s5k3p3_supply_names)

static const struct cci_reg_sequence s5k3p3_sw_reset_regs[] = {
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x6010), 0x0001 },
};

static const struct cci_reg_sequence s5k3p3_global_regs[] = {
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x6214), 0x7971 },
	{ CCI_REG16(0x6218), 0x0100 },
	{ CCI_REG16(0xf408), 0x0048 },
	{ CCI_REG16(0xf40c), 0x0000 },
	{ CCI_REG16(0xf4aa), 0x0060 },
	{ CCI_REG16(0xf442), 0x0800 },
	{ CCI_REG16(0xf43e), 0x2020 },
	{ CCI_REG16(0xf440), 0x0000 },
	{ CCI_REG16(0xf4ac), 0x004b },
	{ CCI_REG16(0xf492), 0x0016 },
	{ CCI_REG16(0xf480), 0x0040 },
	{ CCI_REG16(0xf4a4), 0x0010 },
	{ CCI_REG16(0x3e58), 0x004b },
	{ CCI_REG16(0x3a38), 0x006c },
	{ CCI_REG16(0x3552), 0x00d0 },
	{ CCI_REG16(0x3cd6), 0x0100 },
	{ CCI_REG16(0x3cd8), 0x017f },
	{ CCI_REG16(0x3cda), 0x1000 },
	{ CCI_REG16(0x3cdc), 0x104f },
	{ CCI_REG16(0x3cde), 0x0180 },
	{ CCI_REG16(0x3ce0), 0x01ff },
	{ CCI_REG16(0x3ce2), 0x104f },
	{ CCI_REG16(0x3ce4), 0x104f },
	{ CCI_REG16(0x3ce6), 0x0200 },
	{ CCI_REG16(0x3ce8), 0x03ff },
	{ CCI_REG16(0x3cea), 0x104f },
	{ CCI_REG16(0x3cec), 0x1058 },
	{ CCI_REG16(0x3cee), 0x0400 },
	{ CCI_REG16(0x3cf0), 0x07ff },
	{ CCI_REG16(0x3cf2), 0x1057 },
	{ CCI_REG16(0x3cf4), 0x1073 },
	{ CCI_REG16(0x3cf6), 0x0800 },
	{ CCI_REG16(0x3cf8), 0x1000 },
	{ CCI_REG16(0x3cfa), 0x1073 },
	{ CCI_REG16(0x3cfc), 0x10a2 },
	{ CCI_REG16(0x3d16), 0x0100 },
	{ CCI_REG16(0x3d18), 0x017f },
	{ CCI_REG16(0x3d1a), 0x1000 },
	{ CCI_REG16(0x3d1c), 0x104f },
	{ CCI_REG16(0x3d1e), 0x0180 },
	{ CCI_REG16(0x3d20), 0x01ff },
	{ CCI_REG16(0x3d22), 0x104f },
	{ CCI_REG16(0x3d24), 0x104f },
	{ CCI_REG16(0x3d26), 0x0200 },
	{ CCI_REG16(0x3d28), 0x03ff },
	{ CCI_REG16(0x3d2a), 0x104f },
	{ CCI_REG16(0x3d2c), 0x1058 },
	{ CCI_REG16(0x3d2e), 0x0400 },
	{ CCI_REG16(0x3d30), 0x07ff },
	{ CCI_REG16(0x3d32), 0x1057 },
	{ CCI_REG16(0x3d34), 0x1073 },
	{ CCI_REG16(0x3d36), 0x0800 },
	{ CCI_REG16(0x3d38), 0x1000 },
	{ CCI_REG16(0x3d3a), 0x1073 },
	{ CCI_REG16(0x3d3c), 0x10a2 },
	{ CCI_REG16(0x3002), 0x0001 },
	{ CCI_REG16(0x021b), 0x0100 },
	{ CCI_REG16(0x0202), 0x0100 },
	{ CCI_REG16(0x0200), 0x0200 },
	{ CCI_REG16(0x021e), 0x0100 },
	{ CCI_REG16(0x021c), 0x0200 },
	{ CCI_REG16(0x3072), 0x03c0 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0b08), 0x0000 },
	{ CCI_REG16(0x3058), 0x0001 },
	{ CCI_REG16(0x316c), 0x0084 },
	{ CCI_REG16(0x316e), 0x1283 },
	{ CCI_REG16(0x3170), 0x0060 },
	{ CCI_REG16(0x3172), 0x0ddf },
	{ CCI_REG16(0x3d66), 0x0010 },
	{ CCI_REG16(0x3d68), 0x1004 },
	{ CCI_REG16(0x3d6a), 0x0404 },
	{ CCI_REG16(0x3d6c), 0x0704 },
	{ CCI_REG16(0x3d6e), 0x0b08 },
	{ CCI_REG16(0x3d70), 0x0708 },
	{ CCI_REG16(0x3d72), 0x0b08 },
	{ CCI_REG16(0x3d74), 0x0b08 },
	{ CCI_REG16(0x3d76), 0x0f00 },
	{ CCI_REG16(0x9920), 0x0104 },
	{ CCI_REG16(0x9928), 0x03cb },
	{ CCI_REG16(0x3d78), 0x396c },
	{ CCI_REG16(0x3d7a), 0x93c6 },
};

static const struct cci_reg_sequence s5k3p3_2316x1740_regs[] = {
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x2e26 },
	{ CCI_REG16(0x6f12), 0x0103 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x3d7c), 0x0010 },
	{ CCI_REG16(0x3d88), 0x0064 },
	{ CCI_REG16(0x3d8a), 0x0068 },
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0008 },
	{ CCI_REG16(0x0348), 0x1227 },
	{ CCI_REG16(0x034a), 0x0d9f },
	{ CCI_REG16(0x034c), 0x090c },
	{ CCI_REG16(0x034e), 0x06cc },
	{ CCI_REG16(0x0408), 0x0004 },
	{ CCI_REG16(0x0900), 0x0122 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0003 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x0400), 0x0001 },
	{ CCI_REG16(0x0404), 0x0010 },
	{ CCI_REG16(0x0114), 0x0300 },
	{ CCI_REG16(0x0110), 0x0002 },
	{ CCI_REG16(0x0136), 0x1600 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x0099 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0004 },
	{ CCI_REG16(0x030c), 0x0003 },
	{ CCI_REG16(0x030e), 0x002d },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x0342), 0x14a2 },
	{ CCI_REG16(0x0340), 0x0dc8 },
	{ CCI_REG16(0x0b0e), 0x0100 },
	{ CCI_REG16(0x0216), 0x0000 },
	{ CCI_REG16(0x6214), 0x7970 },
};

static const struct cci_reg_sequence s5k3p3_4632x3480_regs[] = {
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x2e26 },
	{ CCI_REG16(0x6f12), 0x0103 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x3d7c), 0x1110 },
	{ CCI_REG16(0x3d88), 0x0064 },
	{ CCI_REG16(0x3d8a), 0x0068 },
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0008 },
	{ CCI_REG16(0x0348), 0x1227 },
	{ CCI_REG16(0x034a), 0x0d9f },
	{ CCI_REG16(0x034c), 0x1218 },
	{ CCI_REG16(0x034e), 0x0d98 },
	{ CCI_REG16(0x0408), 0x0008 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0400), 0x0000 },
	{ CCI_REG16(0x0404), 0x0010 },
	{ CCI_REG16(0x0114), 0x0300 },
	{ CCI_REG16(0x0110), 0x0002 },
	{ CCI_REG16(0x0136), 0x1600 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x0096 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0004 },
	{ CCI_REG16(0x030c), 0x0003 },
	{ CCI_REG16(0x030e), 0x005d },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x0342), 0x141c },
	{ CCI_REG16(0x0340), 0x0e2a },
	{ CCI_REG16(0x0b0e), 0x0000 },
	{ CCI_REG16(0x0216), 0x0101 },
	{ CCI_REG16(0x6214), 0x7970 },
};

struct s5k3p3_mode {
	u32 width;
	u32 height;
	u32 hts_def;
	u32 vts_def;
	u32 exp_def;
	u32 link_freq_idx;
	s64 pixel_rate;
	const struct cci_reg_sequence *reg_list;
	unsigned int num_regs;
};

static const struct s5k3p3_mode s5k3p3_modes[] = {
	{
		.width = 2316,
		.height = 1740,
		.hts_def = 0x14a2,
		.vts_def = 0x0dc8,
		.exp_def = 0x06e0,
		.link_freq_idx = 0,
		.pixel_rate = S5K3P3_PIXEL_RATE_BIN,
		.reg_list = s5k3p3_2316x1740_regs,
		.num_regs = ARRAY_SIZE(s5k3p3_2316x1740_regs),
	},
	{
		.width = 4632,
		.height = 3480,
		.hts_def = 0x141c,
		.vts_def = 0x0e2a,
		.exp_def = 0x06e0,
		.link_freq_idx = 1,
		.pixel_rate = S5K3P3_PIXEL_RATE_FULL,
		.reg_list = s5k3p3_4632x3480_regs,
		.num_regs = ARRAY_SIZE(s5k3p3_4632x3480_regs),
	},
};

struct s5k3p3 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[S5K3P3_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *again;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	const struct s5k3p3_mode *cur_mode;
	struct mutex mutex; /* Protects streaming and active format */
	bool global_inited;
};

static int s5k3p3_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3p3 *s5k3p3 = to_s5k3p3(sd);
	int ret;

	ret = regulator_bulk_enable(S5K3P3_NUM_SUPPLIES, s5k3p3->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(s5k3p3->mclk);
	if (ret)
		goto disable_regs;

	gpiod_set_value_cansleep(s5k3p3->reset_gpio, 0);
	fsleep(10 * USEC_PER_MSEC);

	s5k3p3->global_inited = false;
	return 0;

disable_regs:
	regulator_bulk_disable(S5K3P3_NUM_SUPPLIES, s5k3p3->supplies);
	return ret;
}

static int s5k3p3_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3p3 *s5k3p3 = to_s5k3p3(sd);

	gpiod_set_value_cansleep(s5k3p3->reset_gpio, 1);
	clk_disable_unprepare(s5k3p3->mclk);
	regulator_bulk_disable(S5K3P3_NUM_SUPPLIES, s5k3p3->supplies);
	s5k3p3->global_inited = false;
	return 0;
}

static int s5k3p3_identify(struct s5k3p3 *s5k3p3)
{
	u64 val = 0;
	int ret, attempt;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = cci_read(s5k3p3->regmap, S5K3P3_REG_CHIP_ID, &val, NULL);
		if (!ret && val == S5K3P3_CHIP_ID) {
			dev_info(s5k3p3->dev, "Detected S5K3P3 sensor (id 0x%04x)\n",
				 S5K3P3_CHIP_ID);
			return 0;
		}
		fsleep(10 * USEC_PER_MSEC);
	}

	if (ret)
		return ret;

	dev_err(s5k3p3->dev, "chip id 0x%04llx (want 0x%04x)\n",
		val, S5K3P3_CHIP_ID);
	return -ENODEV;
}

static int s5k3p3_write_globals(struct s5k3p3 *s5k3p3)
{
	int ret = 0;

	if (s5k3p3->global_inited)
		return 0;

	cci_multi_reg_write(s5k3p3->regmap, s5k3p3_sw_reset_regs,
			    ARRAY_SIZE(s5k3p3_sw_reset_regs), &ret);
	if (ret)
		return ret;

	fsleep(3 * USEC_PER_MSEC);

	cci_multi_reg_write(s5k3p3->regmap, s5k3p3_global_regs,
			    ARRAY_SIZE(s5k3p3_global_regs), &ret);
	if (!ret)
		s5k3p3->global_inited = true;
	return ret;
}

static int s5k3p3_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3p3 *s5k3p3 = container_of(ctrl->handler, struct s5k3p3,
					     ctrl_handler);
	s64 max;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		max = s5k3p3->cur_mode->height + ctrl->val -
		      S5K3P3_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k3p3->exposure,
					 S5K3P3_EXPOSURE_MIN, max, 1,
					 min_t(s64, s5k3p3->exposure->val,
					       max));
	}

	if (pm_runtime_get_if_in_use(s5k3p3->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(s5k3p3->regmap, S5K3P3_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(s5k3p3->regmap, S5K3P3_REG_AGAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(s5k3p3->regmap, S5K3P3_REG_VTS,
			  s5k3p3->cur_mode->height + ctrl->val, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(s5k3p3->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k3p3_ctrl_ops = {
	.s_ctrl = s5k3p3_set_ctrl,
};

static int s5k3p3_init_controls(struct s5k3p3 *s5k3p3)
{
	struct v4l2_fwnode_device_properties props;
	const struct s5k3p3_mode *mode = s5k3p3->cur_mode;
	struct v4l2_ctrl_handler *hdl = &s5k3p3->ctrl_handler;
	s64 exposure_max, vblank_def, hblank;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 8);
	if (ret)
		return ret;
	hdl->lock = &s5k3p3->mutex;

	s5k3p3->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(s5k3p3_link_freq_menu) - 1,
						   mode->link_freq_idx,
						   s5k3p3_link_freq_menu);
	if (s5k3p3->link_freq)
		s5k3p3->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5k3p3->pixel_rate = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
					       S5K3P3_PIXEL_RATE_BIN,
					       S5K3P3_PIXEL_RATE_FULL, 1,
					       mode->pixel_rate);

	hblank = mode->hts_def - mode->width;
	s5k3p3->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (s5k3p3->hblank)
		s5k3p3->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank_def = mode->vts_def - mode->height;
	s5k3p3->vblank = v4l2_ctrl_new_std(hdl, &s5k3p3_ctrl_ops,
					   V4L2_CID_VBLANK, vblank_def,
					   S5K3P3_VTS_MAX - mode->height, 1,
					   vblank_def);

	exposure_max = mode->vts_def - S5K3P3_EXPOSURE_MARGIN;
	s5k3p3->exposure = v4l2_ctrl_new_std(hdl, &s5k3p3_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K3P3_EXPOSURE_MIN, exposure_max,
					     1, mode->exp_def);

	s5k3p3->again = v4l2_ctrl_new_std(hdl, &s5k3p3_ctrl_ops,
					  V4L2_CID_ANALOGUE_GAIN,
					  S5K3P3_GAIN_MIN, S5K3P3_GAIN_MAX, 1,
					  S5K3P3_GAIN_DEFAULT);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(s5k3p3->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &s5k3p3_ctrl_ops, &props);
	if (ret)
		goto err_free;

	s5k3p3->sd.ctrl_handler = hdl;
	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static void s5k3p3_update_pad_format(const struct s5k3p3_mode *mode,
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

static int s5k3p3_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k3p3 *s5k3p3 = to_s5k3p3(sd);
	const struct s5k3p3_mode *mode;
	struct v4l2_mbus_framefmt *format;
	struct v4l2_rect *crop;
	s64 hblank, vblank_def, exposure_max;

	mode = v4l2_find_nearest_size(s5k3p3_modes, ARRAY_SIZE(s5k3p3_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	s5k3p3_update_pad_format(mode, &fmt->format);
	format = v4l2_subdev_state_get_format(state, 0);
	*format = fmt->format;

	crop = v4l2_subdev_state_get_crop(state, 0);
	crop->left = 0;
	crop->top = 0;
	crop->width = S5K3P3_NATIVE_WIDTH;
	crop->height = S5K3P3_NATIVE_HEIGHT;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		s5k3p3->cur_mode = mode;

		__v4l2_ctrl_s_ctrl(s5k3p3->link_freq, mode->link_freq_idx);
		__v4l2_ctrl_s_ctrl_int64(s5k3p3->pixel_rate, mode->pixel_rate);

		hblank = mode->hts_def - mode->width;
		__v4l2_ctrl_modify_range(s5k3p3->hblank, hblank, hblank, 1,
					 hblank);

		vblank_def = mode->vts_def - mode->height;
		__v4l2_ctrl_modify_range(s5k3p3->vblank, vblank_def,
					 S5K3P3_VTS_MAX - mode->height, 1,
					 vblank_def);

		exposure_max = mode->vts_def - S5K3P3_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k3p3->exposure,
					 S5K3P3_EXPOSURE_MIN, exposure_max, 1,
					 min_t(s64, mode->exp_def,
					       exposure_max));
	}

	return 0;
}

static int s5k3p3_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	return 0;
}

static int s5k3p3_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(s5k3p3_modes) ||
	    fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = s5k3p3_modes[fse->index].width;
	fse->max_width = s5k3p3_modes[fse->index].width;
	fse->min_height = s5k3p3_modes[fse->index].height;
	fse->max_height = s5k3p3_modes[fse->index].height;
	return 0;
}

static int s5k3p3_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = S5K3P3_NATIVE_WIDTH;
		sel->r.height = S5K3P3_NATIVE_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int s5k3p3_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k3p3 *s5k3p3 = to_s5k3p3(sd);
	struct v4l2_mbus_framefmt *fmt;
	const struct s5k3p3_mode *mode;
	int ret;

	fmt = v4l2_subdev_state_get_format(state, 0);
	mode = v4l2_find_nearest_size(s5k3p3_modes, ARRAY_SIZE(s5k3p3_modes),
				      width, height, fmt->width, fmt->height);

	ret = pm_runtime_resume_and_get(s5k3p3->dev);
	if (ret < 0)
		return ret;

	ret = s5k3p3_write_globals(s5k3p3);
	if (ret)
		goto err_pm;

	cci_multi_reg_write(s5k3p3->regmap, mode->reg_list, mode->num_regs,
			    &ret);
	if (ret)
		goto err_pm;

	ret = __v4l2_ctrl_handler_setup(s5k3p3->sd.ctrl_handler);
	if (ret)
		goto err_pm;

	cci_write(s5k3p3->regmap, S5K3P3_REG_CTRL_MODE,
		  S5K3P3_MODE_STREAMING, &ret);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_put(s5k3p3->dev);
	return ret;
}

static int s5k3p3_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k3p3 *s5k3p3 = to_s5k3p3(sd);
	int ret;

	ret = cci_write(s5k3p3->regmap, S5K3P3_REG_CTRL_MODE,
			S5K3P3_MODE_STANDBY, NULL);
	if (ret)
		dev_err(s5k3p3->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(s5k3p3->dev);
	return ret;
}

static int s5k3p3_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k3p3 *s5k3p3 = to_s5k3p3(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = s5k3p3->cur_mode->width,
			.height = s5k3p3->cur_mode->height,
		},
	};

	return s5k3p3_set_pad_format(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5k3p3_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k3p3_pad_ops = {
	.enum_mbus_code = s5k3p3_enum_mbus_code,
	.enum_frame_size = s5k3p3_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k3p3_set_pad_format,
	.get_selection = s5k3p3_get_selection,
	.enable_streams = s5k3p3_enable_streams,
	.disable_streams = s5k3p3_disable_streams,
};

static const struct v4l2_subdev_ops s5k3p3_subdev_ops = {
	.video = &s5k3p3_video_ops,
	.pad = &s5k3p3_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k3p3_internal_ops = {
	.init_state = s5k3p3_init_state,
};

static const struct media_entity_operations s5k3p3_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k3p3_check_hwcfg(struct s5k3p3 *s5k3p3)
{
	struct fwnode_handle *endpoint;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(s5k3p3->dev),
						  NULL);
	if (!endpoint)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &bus_cfg);
	fwnode_handle_put(endpoint);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K3P3_DATA_LANES) {
		dev_err(s5k3p3->dev, "expected %u data lanes, got %u\n",
			S5K3P3_DATA_LANES,
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k3p3->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k3p3_link_freq_menu,
				       ARRAY_SIZE(s5k3p3_link_freq_menu),
				       &freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int s5k3p3_probe(struct i2c_client *client)
{
	struct s5k3p3 *s5k3p3;
	unsigned long mclk_rate;
	unsigned int i;
	int ret;

	s5k3p3 = devm_kzalloc(&client->dev, sizeof(*s5k3p3), GFP_KERNEL);
	if (!s5k3p3)
		return -ENOMEM;

	s5k3p3->dev = &client->dev;
	s5k3p3->cur_mode = &s5k3p3_modes[1]; /* prefer full-res 4632x3480 */
	v4l2_i2c_subdev_init(&s5k3p3->sd, client, &s5k3p3_subdev_ops);
	s5k3p3->sd.internal_ops = &s5k3p3_internal_ops;

	s5k3p3->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k3p3->regmap))
		return dev_err_probe(s5k3p3->dev, PTR_ERR(s5k3p3->regmap),
				     "failed to init CCI regmap\n");

	s5k3p3->mclk = devm_v4l2_sensor_clk_get(s5k3p3->dev, NULL);
	if (IS_ERR(s5k3p3->mclk))
		return dev_err_probe(s5k3p3->dev, PTR_ERR(s5k3p3->mclk),
				     "failed to get mclk\n");

	mclk_rate = clk_get_rate(s5k3p3->mclk);
	if (mclk_rate != S5K3P3_MCLK_FREQ)
		return dev_err_probe(s5k3p3->dev, -EINVAL,
				     "mclk rate must be %lu Hz, got %lu\n",
				     S5K3P3_MCLK_FREQ, mclk_rate);

	ret = s5k3p3_check_hwcfg(s5k3p3);
	if (ret)
		return dev_err_probe(s5k3p3->dev, ret,
				     "invalid hardware config\n");

	s5k3p3->reset_gpio = devm_gpiod_get(s5k3p3->dev, "reset",
					    GPIOD_OUT_HIGH);
	if (IS_ERR(s5k3p3->reset_gpio))
		return dev_err_probe(s5k3p3->dev, PTR_ERR(s5k3p3->reset_gpio),
				     "failed to get reset-gpios\n");

	for (i = 0; i < S5K3P3_NUM_SUPPLIES; i++)
		s5k3p3->supplies[i].supply = s5k3p3_supply_names[i];

	ret = devm_regulator_bulk_get(s5k3p3->dev, S5K3P3_NUM_SUPPLIES,
				      s5k3p3->supplies);
	if (ret)
		return dev_err_probe(s5k3p3->dev, ret,
				     "failed to get regulators\n");

	dev_set_drvdata(s5k3p3->dev, &s5k3p3->sd);

	ret = s5k3p3_power_on(s5k3p3->dev);
	if (ret)
		return ret;

	ret = s5k3p3_identify(s5k3p3);
	if (ret)
		goto err_power;

	mutex_init(&s5k3p3->mutex);

	ret = s5k3p3_init_controls(s5k3p3);
	if (ret)
		goto err_destroy_mutex;

	s5k3p3->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k3p3->sd.entity.ops = &s5k3p3_entity_ops;
	s5k3p3->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k3p3->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k3p3->sd.entity, 1, &s5k3p3->pad);
	if (ret)
		goto err_ctrls;

	s5k3p3->sd.state_lock = s5k3p3->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&s5k3p3->sd);
	if (ret)
		goto err_entity;

	ret = v4l2_async_register_subdev_sensor(&s5k3p3->sd);
	if (ret)
		goto err_subdev;

	pm_runtime_set_active(s5k3p3->dev);
	pm_runtime_enable(s5k3p3->dev);
	pm_runtime_set_autosuspend_delay(s5k3p3->dev, 1000);
	pm_runtime_use_autosuspend(s5k3p3->dev);
	pm_runtime_idle(s5k3p3->dev);

	return 0;

err_subdev:
	v4l2_subdev_cleanup(&s5k3p3->sd);
err_entity:
	media_entity_cleanup(&s5k3p3->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&s5k3p3->ctrl_handler);
err_destroy_mutex:
	mutex_destroy(&s5k3p3->mutex);
err_power:
	s5k3p3_power_off(s5k3p3->dev);
	return ret;
}

static void s5k3p3_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k3p3 *s5k3p3 = to_s5k3p3(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s5k3p3->ctrl_handler);
	mutex_destroy(&s5k3p3->mutex);
	pm_runtime_disable(s5k3p3->dev);
	if (!pm_runtime_status_suspended(s5k3p3->dev))
		s5k3p3_power_off(s5k3p3->dev);
	pm_runtime_set_suspended(s5k3p3->dev);
}

static const struct dev_pm_ops s5k3p3_pm_ops = {
	SET_RUNTIME_PM_OPS(s5k3p3_power_off, s5k3p3_power_on, NULL)
};

static const struct of_device_id s5k3p3_of_match[] = {
	{ .compatible = "samsung,s5k3p3" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k3p3_of_match);

static struct i2c_driver s5k3p3_i2c_driver = {
	.driver = {
		.name = "s5k3p3",
		.pm = &s5k3p3_pm_ops,
		.of_match_table = s5k3p3_of_match,
	},
	.probe = s5k3p3_probe,
	.remove = s5k3p3_remove,
};
module_i2c_driver(s5k3p3_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K3P3 16MP raw camera sensor driver");
MODULE_AUTHOR("Aman <duckyduckg65@gmail.com>");
MODULE_LICENSE("GPL");
