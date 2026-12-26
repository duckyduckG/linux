// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * V4L2 M2M hardware JPEG encoder driver for Qualcomm SDM660/SDM630.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "qcom-jpeg-regs.h"

#define QCOM_JPEG_NAME			"qcom-jpeg"
#define QCOM_JPEG_MIN_WIDTH		64
#define QCOM_JPEG_MIN_HEIGHT		64
#define QCOM_JPEG_MAX_WIDTH		8192
#define QCOM_JPEG_MAX_HEIGHT		8192
#define QCOM_JPEG_DEF_WIDTH		1280
#define QCOM_JPEG_DEF_HEIGHT		960
#define QCOM_JPEG_CORE_CLK_HZ		480000000UL
#define QCOM_JPEG_ICC_BW_KBPS		1200000
#define QCOM_JPEG_TIMEOUT_MS		2000
#define QCOM_JPEG_AUTOSUSPEND_MS	500

/*
 * Standard JFIF + DQT(2) + SOF0 + DHT(4) + COM(17) + SOS = 640 bytes (0x280),
 * 64-byte aligned so hardware WE writes entropy-coded scan directly after SOS.
 */
#define QCOM_JPEG_HEADER_SIZE		640

static const char * const qcom_jpeg_clk_names[] = {
	"ahb",
	"top_ahb",
	"core",
	"jpeg_ahb",
	"jpeg_axi",
};

#define QCOM_JPEG_NUM_CLKS		ARRAY_SIZE(qcom_jpeg_clk_names)

/* Standard ITU-T T.81 Annex K quantization tables (natural order) */
static const u8 std_luma_qt[64] = {
	16, 11, 10, 16,  24,  40,  51,  61,
	12, 12, 14, 19,  26,  58,  60,  55,
	14, 13, 16, 24,  40,  57,  69,  56,
	14, 17, 22, 29,  51,  87,  80,  62,
	18, 22, 37, 56,  68, 109, 103,  77,
	24, 35, 55, 64,  81, 104, 113,  92,
	49, 64, 78, 87, 103, 121, 120, 101,
	72, 92, 95, 98, 112, 100, 103,  99,
};

static const u8 std_chroma_qt[64] = {
	17, 18, 24, 47, 99, 99, 99, 99,
	18, 21, 26, 66, 99, 99, 99, 99,
	24, 26, 56, 99, 99, 99, 99, 99,
	47, 66, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99,
};

static const u8 jpeg_zigzag[64] = {
	 0,  1,  8, 16,  9,  2,  3, 10,
	17, 24, 32, 25, 18, 11,  4,  5,
	12, 19, 26, 33, 40, 48, 41, 34,
	27, 20, 13,  6,  7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36,
	29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46,
	53, 60, 61, 54, 47, 55, 62, 63,
};

/* Standard ITU-T T.81 Annex K Huffman tables */
static const u8 std_dc_lum_bits[16] = {
	0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0
};
static const u8 std_dc_lum_vals[12] = {
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11
};

static const u8 std_dc_chr_bits[16] = {
	0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0
};
static const u8 std_dc_chr_vals[12] = {
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11
};

static const u8 std_ac_lum_bits[16] = {
	0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d
};
static const u8 std_ac_lum_vals[162] = {
	0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12,
	0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
	0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08,
	0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
	0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16,
	0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
	0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39,
	0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
	0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
	0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
	0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79,
	0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
	0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98,
	0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
	0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6,
	0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
	0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4,
	0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
	0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea,
	0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
	0xf9, 0xfa,
};

static const u8 std_ac_chr_bits[16] = {
	0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77
};
static const u8 std_ac_chr_vals[162] = {
	0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21,
	0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
	0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91,
	0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
	0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34,
	0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
	0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38,
	0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
	0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58,
	0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
	0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78,
	0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
	0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96,
	0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
	0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4,
	0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
	0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2,
	0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
	0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9,
	0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
	0xf9, 0xfa,
};

struct qcom_jpeg_fmt {
	u32 fourcc;
	u8 num_planes;
	u8 cbcr_order;
	bool is_capture;
};

static const struct qcom_jpeg_fmt qcom_jpeg_formats[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.num_planes = 1,
		.cbcr_order = 0,
		.is_capture = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV21,
		.num_planes = 1,
		.cbcr_order = 1,
		.is_capture = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV12M,
		.num_planes = 2,
		.cbcr_order = 0,
		.is_capture = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV21M,
		.num_planes = 2,
		.cbcr_order = 1,
		.is_capture = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_JPEG,
		.num_planes = 1,
		.cbcr_order = 0,
		.is_capture = true,
	},
};

struct qcom_jpeg_q_data {
	const struct qcom_jpeg_fmt *fmt;
	u32 width;
	u32 height;
	u32 bytesperline[2];
	u32 sizeimage[2];
};

struct qcom_jpeg_dev {
	struct device *dev;
	void __iomem *base;
	void __iomem *vbif_base;
	int irq;
	u32 hw_version;

	struct clk_bulk_data clks[QCOM_JPEG_NUM_CLKS];
	struct clk *core_clk;
	struct icc_path *icc_path;

	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m_dev;
	struct video_device vdev;
	struct mutex lock;
	spinlock_t hw_lock;

	struct completion reset_done;
	struct delayed_work timeout_work;
	struct qcom_jpeg_ctx *active_ctx;
};

struct qcom_jpeg_ctx {
	struct v4l2_fh fh;
	struct qcom_jpeg_dev *jpeg;
	struct v4l2_ctrl_handler ctrl_handler;

	struct qcom_jpeg_q_data out_q;
	struct qcom_jpeg_q_data cap_q;
	u8 quality;
	u32 header_len;
	u32 out_buf_limit;
};

static inline struct qcom_jpeg_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct qcom_jpeg_ctx, fh);
}

static const struct qcom_jpeg_fmt *qcom_jpeg_find_fmt(u32 fourcc, bool capture)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(qcom_jpeg_formats); i++) {
		if (qcom_jpeg_formats[i].fourcc == fourcc &&
		    qcom_jpeg_formats[i].is_capture == capture)
			return &qcom_jpeg_formats[i];
	}
	return NULL;
}

static void qcom_jpeg_scale_qtable(const u8 *base, u8 *out_zigzag, u8 quality)
{
	u32 scale, val;
	unsigned int i;

	quality = clamp_t(u8, quality, 1, 100);
	if (quality < 50)
		scale = 5000 / quality;
	else
		scale = 200 - 2 * quality;

	for (i = 0; i < 64; i++) {
		val = (base[jpeg_zigzag[i]] * scale + 50) / 100;
		out_zigzag[i] = clamp_t(u32, val, 1, 255);
	}
}

static u8 *put_be16(u8 *p, u16 v)
{
	*p++ = v >> 8;
	*p++ = v & 0xff;
	return p;
}

static u8 *put_dht(u8 *p, u8 tc_th, const u8 bits[16], const u8 *vals, size_t nvals)
{
	*p++ = 0xff;
	*p++ = 0xc4;
	p = put_be16(p, 2 + 1 + 16 + nvals);
	*p++ = tc_th;
	memcpy(p, bits, 16);
	p += 16;
	memcpy(p, vals, nvals);
	p += nvals;
	return p;
}

static u32 qcom_jpeg_write_header(u8 *buf, u32 width, u32 height,
				  const u8 luma_qt[64], const u8 chroma_qt[64])
{
	static const u8 app0_jfif[18] = {
		0xff, 0xe0, 0x00, 0x10, 'J', 'F', 'I', 'F', 0x00,
		0x01, 0x01, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00,
	};
	static const u8 com_pad[17] = {
		0xff, 0xfe, 0x00, 0x0f,
		'q', 'c', 'o', 'm', '-', 'j', 'p', 'e', 'g',
		0x00, 0x00, 0x00, 0x00,
	};
	u8 *p = buf;

	/* SOI (2) */
	*p++ = 0xff;
	*p++ = 0xd8;

	/* APP0 JFIF (18) */
	memcpy(p, app0_jfif, sizeof(app0_jfif));
	p += sizeof(app0_jfif);

	/* COM padding (17) -> total header length = 640 (64-byte aligned) */
	memcpy(p, com_pad, sizeof(com_pad));
	p += sizeof(com_pad);

	/* DQT 0: Luma (69) */
	*p++ = 0xff;
	*p++ = 0xdb;
	p = put_be16(p, 67);
	*p++ = 0x00;
	memcpy(p, luma_qt, 64);
	p += 64;

	/* DQT 1: Chroma (69) */
	*p++ = 0xff;
	*p++ = 0xdb;
	p = put_be16(p, 67);
	*p++ = 0x01;
	memcpy(p, chroma_qt, 64);
	p += 64;

	/* SOF0: 8-bit baseline YCbCr 4:2:0 (19) */
	*p++ = 0xff;
	*p++ = 0xc0;
	p = put_be16(p, 17);
	*p++ = 8;
	p = put_be16(p, height);
	p = put_be16(p, width);
	*p++ = 3;
	*p++ = 1; *p++ = 0x22; *p++ = 0; /* Y:  2x2, QT 0 */
	*p++ = 2; *p++ = 0x11; *p++ = 1; /* Cb: 1x1, QT 1 */
	*p++ = 3; *p++ = 0x11; *p++ = 1; /* Cr: 1x1, QT 1 */

	/* DHT: DC0, AC0, DC1, AC1 (33 + 183 + 33 + 183 = 432) */
	p = put_dht(p, 0x00, std_dc_lum_bits, std_dc_lum_vals, sizeof(std_dc_lum_vals));
	p = put_dht(p, 0x10, std_ac_lum_bits, std_ac_lum_vals, sizeof(std_ac_lum_vals));
	p = put_dht(p, 0x01, std_dc_chr_bits, std_dc_chr_vals, sizeof(std_dc_chr_vals));
	p = put_dht(p, 0x11, std_ac_chr_bits, std_ac_chr_vals, sizeof(std_ac_chr_vals));

	/* SOS (14) */
	*p++ = 0xff;
	*p++ = 0xda;
	p = put_be16(p, 12);
	*p++ = 3;
	*p++ = 1; *p++ = 0x00;
	*p++ = 2; *p++ = 0x11;
	*p++ = 3; *p++ = 0x11;
	*p++ = 0x00;
	*p++ = 0x3f;
	*p++ = 0x00;

	return p - buf;
}

static void qcom_jpeg_hw_init_vbif(struct qcom_jpeg_dev *jpeg)
{
	writel(0x1, jpeg->vbif_base + JPEG_VBIF_CLKON);

	writel(0x1111, jpeg->base + JPEG_MMU_PF_CFG);
	writel(0x31, jpeg->base + JPEG_S0_MMU_PF_CFG);
	writel(0x31, jpeg->base + JPEG_S1_MMU_PF_CFG);
	writel(0x31, jpeg->base + JPEG_S2_MMU_PF_CFG);
	writel(0x0, jpeg->base + JPEG_S3_MMU_PF_CFG);
}

static int qcom_jpeg_hw_reset(struct qcom_jpeg_dev *jpeg)
{
	u32 status;
	int ret;

	writel(0, jpeg->base + JPEG_IRQ_MASK);
	wmb();
	writel(JPEG_IRQ_CLEAR_ALL, jpeg->base + JPEG_IRQ_CLEAR);
	wmb();
	writel(JPEG_RESET_DEFAULT, jpeg->base + JPEG_RESET_CMD);
	wmb();

	ret = readl_poll_timeout_atomic(jpeg->base + JPEG_IRQ_STATUS, status,
					status & JPEG_IRQ_RESET_ACK,
					10, 50000);
	if (ret) {
		dev_err(jpeg->dev,
			"hardware reset timed out (irq_status=0x%08x mask=0x%08x)\n",
			status, readl(jpeg->base + JPEG_IRQ_MASK));
		return -ETIMEDOUT;
	}

	writel(JPEG_IRQ_CLEAR_ALL, jpeg->base + JPEG_IRQ_CLEAR);
	wmb();
	return 0;
}

static void qcom_jpeg_hw_set_quant(struct qcom_jpeg_dev *jpeg,
				   const u8 luma_qt[64], const u8 chroma_qt[64])
{
	unsigned int i;
	u32 val;

	writel(0, jpeg->base + JPEG_DMI_ADDR);
	writel(JPEG_DMI_CFG_QUANT_WRITE, jpeg->base + JPEG_DMI_CFG);

	for (i = 0; i < 64; i++) {
		val = luma_qt[i] < 2 ? 0xffff : (0x10000U / luma_qt[i]);
		writel(val, jpeg->base + JPEG_DMI_DATA);
	}
	for (i = 0; i < 64; i++) {
		val = chroma_qt[i] < 2 ? 0xffff : (0x10000U / chroma_qt[i]);
		writel(val, jpeg->base + JPEG_DMI_DATA);
	}

	writel(0, jpeg->base + JPEG_DMI_CFG);
}

static void qcom_jpeg_hw_program(struct qcom_jpeg_ctx *ctx,
				 dma_addr_t y_dma, u32 y_size,
				 dma_addr_t cbcr_dma, u32 cbcr_size,
				 dma_addr_t out_dma, u32 out_size,
				 const u8 luma_qt[64], const u8 chroma_qt[64])
{
	struct qcom_jpeg_dev *jpeg = ctx->jpeg;
	u32 w = ctx->out_q.width;
	u32 h = ctx->out_q.height;
	u32 stride = ctx->out_q.bytesperline[0];
	u32 cbcr_h = h / 2;
	u32 mcu_cols = DIV_ROUND_UP(w, 16);
	u32 mcu_rows = DIV_ROUND_UP(h, 16);
	u32 we_height = 1;
	u32 we_width, we_bufsize;
	u32 fe_cfg;

	/* Core config (scale disabled) */
	writel(JPEG_CORE_CFG_DEFAULT, jpeg->base + JPEG_CORE_CFG);
	writel(JPEG_IRQ_MASK_ENABLE, jpeg->base + JPEG_IRQ_MASK);

	/* FE config: 2-plane semi-planar YCbCr 4:2:0 */
	fe_cfg = JPEG_FE_CFG_BASE | JPEG_FE_CFG_PLN0_EN | JPEG_FE_CFG_PLN1_EN |
		 JPEG_FE_CFG_2PLANE_MODE |
		 ((u32)ctx->out_q.fmt->cbcr_order << JPEG_FE_CFG_CBCR_ORDER_SHIFT);
	writel(fe_cfg, jpeg->base + JPEG_FE_CFG);

	/* FE buffer config */
	writel(((h - 1) << 16) | (w - 1), jpeg->base + JPEG_FE_PLN0_BUFSIZE);
	writel(stride, jpeg->base + JPEG_FE_PLN0_STRIDE);
	writel(((cbcr_h - 1) << 16) | (w - 1), jpeg->base + JPEG_FE_PLN1_BUFSIZE);
	writel(stride, jpeg->base + JPEG_FE_PLN1_STRIDE);
	writel(0, jpeg->base + JPEG_FE_PLN2_BUFSIZE);
	writel(0, jpeg->base + JPEG_FE_PLN2_STRIDE);
	writel(0, jpeg->base + JPEG_FE_H2V2_SUB0);
	writel(0, jpeg->base + JPEG_FE_H2V2_SUB1);
	writel(0, jpeg->base + JPEG_FE_H2V2_SUB2);
	writel(0, jpeg->base + JPEG_FE_H2V2_SUB3);

	/* WE config */
	writel(JPEG_WE_CFG_DEFAULT, jpeg->base + JPEG_WE_CFG);
	writel(JPEG_WE_QOS_DEFAULT, jpeg->base + JPEG_WE_QOS);

	/* WE buffer config: split out_size into width x height <= 0xffff */
	while ((out_size / we_height) > 0xffff && we_height < 0x8000)
		we_height <<= 1;
	we_width = out_size / we_height;
	out_size = we_width * we_height;

	if ((jpeg->hw_version >> 28) < 5 &&
	    ((jpeg->hw_version & 0xf0000000) != 0x40000000 ||
	     (jpeg->hw_version & 0x0fff0000) == 0))
		we_bufsize = (we_height << 16) | we_width;
	else
		we_bufsize = out_size;

	writel(we_bufsize, jpeg->base + JPEG_WE_PLN0_BUFSIZE);
	writel(we_width, jpeg->base + JPEG_WE_PLN0_STRIDE);
	writel(0, jpeg->base + JPEG_WE_PLN1_STRIDE);
	writel(0, jpeg->base + JPEG_WE_PLN2_STRIDE);
	writel(we_width, jpeg->base + JPEG_WE_PLN0_HSTEP);
	writel(we_height, jpeg->base + JPEG_WE_PLN0_VSTEP);
	writel(0, jpeg->base + JPEG_WE_PLN0_OFFSET);

	/* Encode config: H2V2 4:2:0 */
	writel(JPEG_ENCODE_CFG_ENABLE | JPEG_ENCODE_CFG_H2V2,
	       jpeg->base + JPEG_ENCODE_CFG);
	writel(((mcu_rows - 1) << 16) | (mcu_cols - 1),
	       jpeg->base + JPEG_ENCODE_IMAGE_SIZE);
	writel(mcu_rows - 1, jpeg->base + JPEG_ENCODE_MCU_ROWS);
	writel(0, jpeg->base + JPEG_ENCODE_RESTART_INTERVAL);
	writel(0, jpeg->base + JPEG_ENCODE_RST_MARKER);
	writel(0, jpeg->base + JPEG_ENCODE_DC_PRED_CFG);
	writel(0, jpeg->base + JPEG_ENCODE_CFG_RSVD0);
	writel(0, jpeg->base + JPEG_ENCODE_CFG_RSVD1);
	writel(0, jpeg->base + JPEG_ENCODE_CFG_RSVD2);
	writel(0, jpeg->base + JPEG_ENCODE_CFG_RSVD3);

	/* Default 1:1 scale config */
	writel(JPEG_SCALE_UNITY, jpeg->base + JPEG_SCALE_DEFAULT_0);
	writel(JPEG_SCALE_UNITY, jpeg->base + JPEG_SCALE_DEFAULT_1);
	writel(JPEG_SCALE_UNITY, jpeg->base + JPEG_SCALE_DEFAULT_2);
	writel(JPEG_SCALE_UNITY, jpeg->base + JPEG_SCALE_DEFAULT_3);
	writel(JPEG_SCALE_UNITY, jpeg->base + JPEG_SCALE_DEFAULT_4);
	writel(JPEG_SCALE_UNITY, jpeg->base + JPEG_SCALE_DEFAULT_5);

	/* Clear encoder state */
	writel(0, jpeg->base + JPEG_ENCODE_STATE0);
	writel(0, jpeg->base + JPEG_ENCODE_STATE1);
	writel(0, jpeg->base + JPEG_ENCODE_STATE2);
	writel(0, jpeg->base + JPEG_ENCODE_STATE3);
	writel(0, jpeg->base + JPEG_ENCODE_STATE4);
	writel(0, jpeg->base + JPEG_ENCODE_STATE5);
	writel(0, jpeg->base + JPEG_ENCODE_STATE6);
	writel(0, jpeg->base + JPEG_ENCODE_STATE7);

	/* Quantization tables */
	qcom_jpeg_hw_set_quant(jpeg, luma_qt, chroma_qt);

	/* Clear write queues and program FE/WE buffer addresses + MMU prefetch */
	writel(JPEG_CMD_CLEAR_WRITE_QUEUES, jpeg->base + JPEG_CMD);

	writel(0, jpeg->base + JPEG_PLN0_RD_OFFSET);
	writel((u32)y_dma, jpeg->base + JPEG_PLN0_RD_PNTR);
	writel(0, jpeg->base + JPEG_PLN1_RD_OFFSET);
	writel((u32)cbcr_dma, jpeg->base + JPEG_PLN1_RD_PNTR);
	writel(0, jpeg->base + JPEG_PLN2_RD_OFFSET);
	writel(0, jpeg->base + JPEG_PLN2_RD_PNTR);

	writel((u32)y_dma, jpeg->base + JPEG_S0_MMU_PF_ADDR_MIN);
	writel((u32)(y_dma + y_size - 1), jpeg->base + JPEG_S0_MMU_PF_ADDR_MAX);
	writel((u32)cbcr_dma, jpeg->base + JPEG_S1_MMU_PF_ADDR_MIN);
	writel((u32)(cbcr_dma + cbcr_size - 1), jpeg->base + JPEG_S1_MMU_PF_ADDR_MAX);

	writel((u32)out_dma, jpeg->base + JPEG_S3_MMU_PF_ADDR_MIN);
	writel((u32)(out_dma + out_size - 1), jpeg->base + JPEG_S3_MMU_PF_ADDR_MAX);

	writel((u32)out_dma, jpeg->base + JPEG_PLN0_WR_PNTR);
	writel(0, jpeg->base + JPEG_PLN1_WR_PNTR);
	writel(0, jpeg->base + JPEG_PLN2_WR_PNTR);

	/* Ensure all descriptor writes land before starting offline encode */
	wmb();
	writel(JPEG_IRQ_MASK_ENABLE, jpeg->base + JPEG_IRQ_MASK);
	writel(JPEG_CMD_START_OFFLINE, jpeg->base + JPEG_CMD);
}

static void qcom_jpeg_finish_job(struct qcom_jpeg_dev *jpeg,
				 struct qcom_jpeg_ctx *ctx,
				 enum vb2_buffer_state state,
				 u32 hw_encoded_bytes)
{
	struct vb2_v4l2_buffer *src_buf, *dst_buf;

	src_buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (src_buf && dst_buf) {
		v4l2_m2m_buf_copy_metadata(src_buf, dst_buf);
		if (state == VB2_BUF_STATE_DONE) {
			u32 total = ctx->header_len + hw_encoded_bytes;
			u8 *vaddr = vb2_plane_vaddr(&dst_buf->vb2_buf, 0);

			if (vaddr && hw_encoded_bytes >= 2 &&
			    !(vaddr[total - 2] == 0xff && vaddr[total - 1] == 0xd9) &&
			    total + 2 <= vb2_plane_size(&dst_buf->vb2_buf, 0)) {
				vaddr[total++] = 0xff;
				vaddr[total++] = 0xd9;
			}
			vb2_set_plane_payload(&dst_buf->vb2_buf, 0, total);
		}
		if (v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src_buf)) {
			dst_buf->flags |= V4L2_BUF_FLAG_LAST;
			v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		}
		v4l2_m2m_buf_done(src_buf, state);
		v4l2_m2m_buf_done(dst_buf, state);
	}

	pm_runtime_mark_last_busy(jpeg->dev);
	pm_runtime_put_autosuspend(jpeg->dev);
	v4l2_m2m_job_finish(jpeg->m2m_dev, ctx->fh.m2m_ctx);
}

static void qcom_jpeg_timeout_work(struct work_struct *work)
{
	struct qcom_jpeg_dev *jpeg =
		container_of(work, struct qcom_jpeg_dev, timeout_work.work);
	struct qcom_jpeg_ctx *ctx;
	unsigned long flags;

	spin_lock_irqsave(&jpeg->hw_lock, flags);
	ctx = jpeg->active_ctx;
	jpeg->active_ctx = NULL;
	spin_unlock_irqrestore(&jpeg->hw_lock, flags);

	if (!ctx)
		return;

	dev_err(jpeg->dev, "encode timed out (irq_status=0x%08x mask=0x%08x out_sz=%u)\n",
		readl(jpeg->base + JPEG_IRQ_STATUS),
		readl(jpeg->base + JPEG_IRQ_MASK),
		readl(jpeg->base + JPEG_ENCODE_OUTPUT_SIZE_STATUS) &
		JPEG_ENCODE_OUTPUT_SIZE_MASK);
	writel(0, jpeg->base + JPEG_IRQ_MASK);
	writel(JPEG_IRQ_CLEAR_ALL, jpeg->base + JPEG_IRQ_CLEAR);

	qcom_jpeg_finish_job(jpeg, ctx, VB2_BUF_STATE_ERROR, 0);
}

static irqreturn_t qcom_jpeg_irq(int irq, void *priv)
{
	struct qcom_jpeg_dev *jpeg = priv;
	struct qcom_jpeg_ctx *ctx = NULL;
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	u32 status, encoded_bytes = 0;
	unsigned long flags;

	status = readl(jpeg->base + JPEG_IRQ_STATUS);
	writel(status, jpeg->base + JPEG_IRQ_CLEAR);

	if (status & JPEG_IRQ_RESET_ACK)
		complete(&jpeg->reset_done);

	if (status & (JPEG_IRQ_FRAMEDONE | JPEG_IRQ_BUS_ERROR | JPEG_IRQ_VIOLATION)) {
		spin_lock_irqsave(&jpeg->hw_lock, flags);
		ctx = jpeg->active_ctx;
		jpeg->active_ctx = NULL;
		spin_unlock_irqrestore(&jpeg->hw_lock, flags);

		if (ctx) {
			cancel_delayed_work(&jpeg->timeout_work);
			if ((status & JPEG_IRQ_FRAMEDONE) &&
			    !(status & (JPEG_IRQ_BUS_ERROR | JPEG_IRQ_VIOLATION))) {
				encoded_bytes = readl(jpeg->base +
						      JPEG_ENCODE_OUTPUT_SIZE_STATUS) &
						JPEG_ENCODE_OUTPUT_SIZE_MASK;
				if (encoded_bytes > 0 &&
				    encoded_bytes <= ctx->out_buf_limit)
					state = VB2_BUF_STATE_DONE;
				else
					dev_err(jpeg->dev,
						"invalid encoded size %u (limit %u)\n",
						encoded_bytes, ctx->out_buf_limit);
			} else {
				dev_err(jpeg->dev, "encode error irq_status=0x%08x\n",
					status);
			}
			qcom_jpeg_finish_job(jpeg, ctx, state, encoded_bytes);
		}
	}

	return IRQ_HANDLED;
}

static void qcom_jpeg_device_run(void *priv)
{
	struct qcom_jpeg_ctx *ctx = priv;
	struct qcom_jpeg_dev *jpeg = ctx->jpeg;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	dma_addr_t y_dma, cbcr_dma, out_dma;
	u32 y_size, cbcr_size, dst_size, avail;
	u8 luma_qt[64], chroma_qt[64];
	u8 *dst_vaddr;
	unsigned long flags;
	int ret;

	ret = pm_runtime_resume_and_get(jpeg->dev);
	if (ret < 0) {
		dev_err(jpeg->dev, "pm_runtime_resume_and_get failed: %d\n", ret);
		goto err_no_pm;
	}

	src_buf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!src_buf || !dst_buf)
		goto err_put_pm;

	dst_size = vb2_plane_size(&dst_buf->vb2_buf, 0);
	dst_vaddr = vb2_plane_vaddr(&dst_buf->vb2_buf, 0);
	if (!dst_vaddr || dst_size <= QCOM_JPEG_HEADER_SIZE + 1024) {
		dev_err(jpeg->dev, "invalid capture buffer (vaddr=%p size=%u)\n",
			dst_vaddr, dst_size);
		goto err_put_pm;
	}

	y_size = ctx->out_q.bytesperline[0] * ctx->out_q.height;
	cbcr_size = ctx->out_q.bytesperline[0] * (ctx->out_q.height / 2);

	y_dma = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0);
	if (ctx->out_q.fmt->num_planes == 2)
		cbcr_dma = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 1);
	else
		cbcr_dma = y_dma + y_size;

	qcom_jpeg_scale_qtable(std_luma_qt, luma_qt, ctx->quality);
	qcom_jpeg_scale_qtable(std_chroma_qt, chroma_qt, ctx->quality);

	ctx->header_len = qcom_jpeg_write_header(dst_vaddr,
						 ctx->out_q.width,
						 ctx->out_q.height,
						 luma_qt, chroma_qt);
	/* Ensure header writes are visible before DMA starts */
	wmb();

	avail = dst_size - ctx->header_len;
	ctx->out_buf_limit = avail;
	out_dma = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0) +
		  ctx->header_len;

	ret = qcom_jpeg_hw_reset(jpeg);
	if (ret)
		goto err_put_pm;

	spin_lock_irqsave(&jpeg->hw_lock, flags);
	jpeg->active_ctx = ctx;
	spin_unlock_irqrestore(&jpeg->hw_lock, flags);

	schedule_delayed_work(&jpeg->timeout_work,
			      msecs_to_jiffies(QCOM_JPEG_TIMEOUT_MS));

	qcom_jpeg_hw_program(ctx, y_dma, y_size, cbcr_dma, cbcr_size,
			     out_dma, avail, luma_qt, chroma_qt);
	return;

err_put_pm:
	qcom_jpeg_finish_job(jpeg, ctx, VB2_BUF_STATE_ERROR, 0);
	return;

err_no_pm:
	src_buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (src_buf)
		v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
	if (dst_buf)
		v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
	v4l2_m2m_job_finish(jpeg->m2m_dev, ctx->fh.m2m_ctx);
}

static const struct v4l2_m2m_ops qcom_jpeg_m2m_ops = {
	.device_run = qcom_jpeg_device_run,
};

/* V4L2 ioctls */
static int qcom_jpeg_querycap(struct file *file, void *priv,
			      struct v4l2_capability *cap)
{
	strscpy(cap->driver, QCOM_JPEG_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Qualcomm SDM660 JPEG Encoder", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 QCOM_JPEG_NAME);
	return 0;
}

static int qcom_jpeg_enum_fmt(struct file *file, void *priv,
			      struct v4l2_fmtdesc *f)
{
	bool capture = V4L2_TYPE_IS_CAPTURE(f->type);
	unsigned int i, idx = 0;

	for (i = 0; i < ARRAY_SIZE(qcom_jpeg_formats); i++) {
		if (qcom_jpeg_formats[i].is_capture != capture)
			continue;
		if (idx == f->index) {
			f->pixelformat = qcom_jpeg_formats[i].fourcc;
			return 0;
		}
		idx++;
	}
	return -EINVAL;
}

static struct qcom_jpeg_q_data *qcom_jpeg_get_q_data(struct qcom_jpeg_ctx *ctx,
						     enum v4l2_buf_type type)
{
	if (V4L2_TYPE_IS_OUTPUT(type))
		return &ctx->out_q;
	return &ctx->cap_q;
}

static void qcom_jpeg_calc_plane_sizes(const struct qcom_jpeg_fmt *fmt,
				       u32 w, u32 h,
				       u32 bpl[2], u32 size[2])
{
	u32 stride = ALIGN(w, 16);

	if (fmt->is_capture) {
		bpl[0] = 0;
		/* Generous upper bound for high-quality JPEG bitstream */
		size[0] = max_t(u32, ALIGN(w * h * 3 / 2 + QCOM_JPEG_HEADER_SIZE, PAGE_SIZE),
				SZ_128K);
		bpl[1] = 0;
		size[1] = 0;
	} else if (fmt->num_planes == 2) {
		bpl[0] = stride;
		size[0] = stride * h;
		bpl[1] = stride;
		size[1] = stride * (h / 2);
	} else {
		bpl[0] = stride;
		size[0] = stride * h * 3 / 2;
		bpl[1] = 0;
		size[1] = 0;
	}
}

static int qcom_jpeg_g_fmt_mplane(struct file *file, void *priv,
				  struct v4l2_format *f)
{
	struct qcom_jpeg_ctx *ctx = fh_to_ctx(file->private_data);
	struct qcom_jpeg_q_data *q = qcom_jpeg_get_q_data(ctx, f->type);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	unsigned int i;

	pix->width = q->width;
	pix->height = q->height;
	pix->pixelformat = q->fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_JPEG;
	pix->num_planes = q->fmt->num_planes;

	for (i = 0; i < pix->num_planes; i++) {
		pix->plane_fmt[i].bytesperline = q->bytesperline[i];
		pix->plane_fmt[i].sizeimage = q->sizeimage[i];
	}
	return 0;
}

static int qcom_jpeg_try_fmt_mplane(struct file *file, void *priv,
				    struct v4l2_format *f)
{
	bool capture = V4L2_TYPE_IS_CAPTURE(f->type);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	const struct qcom_jpeg_fmt *fmt;
	u32 bpl[2], size[2];
	unsigned int i;

	fmt = qcom_jpeg_find_fmt(pix->pixelformat, capture);
	if (!fmt)
		fmt = qcom_jpeg_find_fmt(capture ? V4L2_PIX_FMT_JPEG : V4L2_PIX_FMT_NV12,
					 capture);

	pix->pixelformat = fmt->fourcc;
	pix->width = clamp_t(u32, ALIGN(pix->width, 2),
			     QCOM_JPEG_MIN_WIDTH, QCOM_JPEG_MAX_WIDTH);
	pix->height = clamp_t(u32, ALIGN(pix->height, 2),
			      QCOM_JPEG_MIN_HEIGHT, QCOM_JPEG_MAX_HEIGHT);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_JPEG;
	pix->num_planes = fmt->num_planes;

	qcom_jpeg_calc_plane_sizes(fmt, pix->width, pix->height, bpl, size);
	if (!capture && pix->plane_fmt[0].bytesperline > bpl[0]) {
		u32 custom_stride = ALIGN(pix->plane_fmt[0].bytesperline, 16);

		if (fmt->num_planes == 2) {
			bpl[0] = custom_stride;
			size[0] = custom_stride * pix->height;
			bpl[1] = custom_stride;
			size[1] = custom_stride * (pix->height / 2);
		} else {
			bpl[0] = custom_stride;
			size[0] = custom_stride * pix->height * 3 / 2;
		}
	}
	if (capture && pix->plane_fmt[0].sizeimage > size[0])
		size[0] = ALIGN(pix->plane_fmt[0].sizeimage, PAGE_SIZE);

	for (i = 0; i < pix->num_planes; i++) {
		pix->plane_fmt[i].bytesperline = bpl[i];
		pix->plane_fmt[i].sizeimage = size[i];
	}
	return 0;
}

static int qcom_jpeg_s_fmt_mplane(struct file *file, void *priv,
				  struct v4l2_format *f)
{
	struct qcom_jpeg_ctx *ctx = fh_to_ctx(file->private_data);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	struct qcom_jpeg_q_data *q = qcom_jpeg_get_q_data(ctx, f->type);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	bool capture = V4L2_TYPE_IS_CAPTURE(f->type);
	unsigned int i;
	int ret;

	if (vb2_is_busy(vq))
		return -EBUSY;

	ret = qcom_jpeg_try_fmt_mplane(file, priv, f);
	if (ret)
		return ret;

	q->fmt = qcom_jpeg_find_fmt(pix->pixelformat, capture);
	q->width = pix->width;
	q->height = pix->height;
	for (i = 0; i < pix->num_planes; i++) {
		q->bytesperline[i] = pix->plane_fmt[i].bytesperline;
		q->sizeimage[i] = pix->plane_fmt[i].sizeimage;
	}

	/* Keep capture dimensions synchronized with output dimensions */
	if (!capture) {
		ctx->cap_q.width = q->width;
		ctx->cap_q.height = q->height;
		qcom_jpeg_calc_plane_sizes(ctx->cap_q.fmt, q->width, q->height,
					   ctx->cap_q.bytesperline,
					   ctx->cap_q.sizeimage);
	}
	return 0;
}

static int qcom_jpeg_enum_framesizes(struct file *file, void *priv,
				     struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;

	if (!qcom_jpeg_find_fmt(fsize->pixel_format, false) &&
	    !qcom_jpeg_find_fmt(fsize->pixel_format, true))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = QCOM_JPEG_MIN_WIDTH;
	fsize->stepwise.max_width = QCOM_JPEG_MAX_WIDTH;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = QCOM_JPEG_MIN_HEIGHT;
	fsize->stepwise.max_height = QCOM_JPEG_MAX_HEIGHT;
	fsize->stepwise.step_height = 2;
	return 0;
}

static const struct v4l2_ioctl_ops qcom_jpeg_ioctl_ops = {
	.vidioc_querycap		= qcom_jpeg_querycap,
	.vidioc_enum_fmt_vid_cap	= qcom_jpeg_enum_fmt,
	.vidioc_enum_fmt_vid_out	= qcom_jpeg_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane	= qcom_jpeg_g_fmt_mplane,
	.vidioc_g_fmt_vid_out_mplane	= qcom_jpeg_g_fmt_mplane,
	.vidioc_try_fmt_vid_cap_mplane	= qcom_jpeg_try_fmt_mplane,
	.vidioc_try_fmt_vid_out_mplane	= qcom_jpeg_try_fmt_mplane,
	.vidioc_s_fmt_vid_cap_mplane	= qcom_jpeg_s_fmt_mplane,
	.vidioc_s_fmt_vid_out_mplane	= qcom_jpeg_s_fmt_mplane,
	.vidioc_enum_framesizes		= qcom_jpeg_enum_framesizes,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,

	.vidioc_subscribe_event		= v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
	.vidioc_encoder_cmd		= v4l2_m2m_ioctl_encoder_cmd,
	.vidioc_try_encoder_cmd		= v4l2_m2m_ioctl_try_encoder_cmd,
};

/* VB2 queue ops */
static int qcom_jpeg_queue_setup(struct vb2_queue *vq,
				 unsigned int *nbuffers,
				 unsigned int *nplanes,
				 unsigned int sizes[],
				 struct device *alloc_devs[])
{
	struct qcom_jpeg_ctx *ctx = vb2_get_drv_priv(vq);
	struct qcom_jpeg_q_data *q = qcom_jpeg_get_q_data(ctx, vq->type);
	unsigned int i;

	if (*nplanes) {
		if (*nplanes != q->fmt->num_planes)
			return -EINVAL;
		for (i = 0; i < *nplanes; i++) {
			if (sizes[i] < q->sizeimage[i])
				return -EINVAL;
		}
		return 0;
	}

	*nplanes = q->fmt->num_planes;
	for (i = 0; i < *nplanes; i++)
		sizes[i] = q->sizeimage[i];

	return 0;
}

static int qcom_jpeg_buf_prepare(struct vb2_buffer *vb)
{
	struct qcom_jpeg_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct qcom_jpeg_q_data *q = qcom_jpeg_get_q_data(ctx, vb->vb2_queue->type);
	unsigned int i;

	for (i = 0; i < q->fmt->num_planes; i++) {
		if (vb2_plane_size(vb, i) < q->sizeimage[i])
			return -EINVAL;
	}
	return 0;
}

static void qcom_jpeg_buf_queue(struct vb2_buffer *vb)
{
	struct qcom_jpeg_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void qcom_jpeg_stop_streaming(struct vb2_queue *vq)
{
	struct qcom_jpeg_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops qcom_jpeg_qops = {
	.queue_setup	= qcom_jpeg_queue_setup,
	.buf_prepare	= qcom_jpeg_buf_prepare,
	.buf_queue	= qcom_jpeg_buf_queue,
	.stop_streaming	= qcom_jpeg_stop_streaming,
};

static int qcom_jpeg_queue_init(void *priv, struct vb2_queue *src_vq,
				struct vb2_queue *dst_vq)
{
	struct qcom_jpeg_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &qcom_jpeg_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->jpeg->lock;
	src_vq->dev = ctx->jpeg->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &qcom_jpeg_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->jpeg->lock;
	dst_vq->dev = ctx->jpeg->dev;

	return vb2_queue_init(dst_vq);
}

/* V4L2 controls */
static int qcom_jpeg_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct qcom_jpeg_ctx *ctx =
		container_of(ctrl->handler, struct qcom_jpeg_ctx, ctrl_handler);

	switch (ctrl->id) {
	case V4L2_CID_JPEG_COMPRESSION_QUALITY:
		ctx->quality = ctrl->val;
		break;
	case V4L2_CID_JPEG_CHROMA_SUBSAMPLING:
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct v4l2_ctrl_ops qcom_jpeg_ctrl_ops = {
	.s_ctrl = qcom_jpeg_s_ctrl,
};

static int qcom_jpeg_open(struct file *file)
{
	struct qcom_jpeg_dev *jpeg = video_drvdata(file);
	struct qcom_jpeg_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->jpeg = jpeg;
	ctx->quality = 92;

	ctx->out_q.fmt = qcom_jpeg_find_fmt(V4L2_PIX_FMT_NV12, false);
	ctx->out_q.width = QCOM_JPEG_DEF_WIDTH;
	ctx->out_q.height = QCOM_JPEG_DEF_HEIGHT;
	qcom_jpeg_calc_plane_sizes(ctx->out_q.fmt, ctx->out_q.width,
				   ctx->out_q.height, ctx->out_q.bytesperline,
				   ctx->out_q.sizeimage);

	ctx->cap_q.fmt = qcom_jpeg_find_fmt(V4L2_PIX_FMT_JPEG, true);
	ctx->cap_q.width = QCOM_JPEG_DEF_WIDTH;
	ctx->cap_q.height = QCOM_JPEG_DEF_HEIGHT;
	qcom_jpeg_calc_plane_sizes(ctx->cap_q.fmt, ctx->cap_q.width,
				   ctx->cap_q.height, ctx->cap_q.bytesperline,
				   ctx->cap_q.sizeimage);

	v4l2_ctrl_handler_init(&ctx->ctrl_handler, 2);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &qcom_jpeg_ctrl_ops,
			  V4L2_CID_JPEG_COMPRESSION_QUALITY, 1, 100, 1, 92);
	v4l2_ctrl_new_std_menu(&ctx->ctrl_handler, &qcom_jpeg_ctrl_ops,
			       V4L2_CID_JPEG_CHROMA_SUBSAMPLING,
			       V4L2_JPEG_CHROMA_SUBSAMPLING_420,
			       ~BIT(V4L2_JPEG_CHROMA_SUBSAMPLING_420),
			       V4L2_JPEG_CHROMA_SUBSAMPLING_420);
	if (ctx->ctrl_handler.error) {
		ret = ctx->ctrl_handler.error;
		goto err_ctrl;
	}

	ctx->fh.ctrl_handler = &ctx->ctrl_handler;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(jpeg->m2m_dev, ctx,
					    qcom_jpeg_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrl;
	}

	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int qcom_jpeg_release(struct file *file)
{
	struct qcom_jpeg_ctx *ctx = fh_to_ctx(file->private_data);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations qcom_jpeg_fops = {
	.owner		= THIS_MODULE,
	.open		= qcom_jpeg_open,
	.release	= qcom_jpeg_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

/* Runtime PM */
static int qcom_jpeg_runtime_resume(struct device *dev)
{
	struct qcom_jpeg_dev *jpeg = dev_get_drvdata(dev);
	int ret;

	if (jpeg->icc_path) {
		ret = icc_set_bw(jpeg->icc_path,
				 kbps_to_icc(QCOM_JPEG_ICC_BW_KBPS),
				 kbps_to_icc(QCOM_JPEG_ICC_BW_KBPS));
		if (ret)
			return ret;
	}

	ret = clk_set_rate(jpeg->core_clk, QCOM_JPEG_CORE_CLK_HZ);
	if (ret)
		dev_warn(dev, "failed to set core clock rate: %d\n", ret);

	ret = clk_bulk_prepare_enable(QCOM_JPEG_NUM_CLKS, jpeg->clks);
	if (ret) {
		if (jpeg->icc_path)
			icc_set_bw(jpeg->icc_path, 0, 0);
		return ret;
	}

	qcom_jpeg_hw_init_vbif(jpeg);
	jpeg->hw_version = readl(jpeg->base + JPEG_HW_VERSION);
	return 0;
}

static int qcom_jpeg_runtime_suspend(struct device *dev)
{
	struct qcom_jpeg_dev *jpeg = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(QCOM_JPEG_NUM_CLKS, jpeg->clks);
	if (jpeg->icc_path)
		icc_set_bw(jpeg->icc_path, 0, 0);
	return 0;
}

static const struct dev_pm_ops qcom_jpeg_pm_ops = {
	RUNTIME_PM_OPS(qcom_jpeg_runtime_suspend, qcom_jpeg_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static int qcom_jpeg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qcom_jpeg_dev *jpeg;
	unsigned int i;
	int ret;

	jpeg = devm_kzalloc(dev, sizeof(*jpeg), GFP_KERNEL);
	if (!jpeg)
		return -ENOMEM;

	jpeg->dev = dev;
	mutex_init(&jpeg->lock);
	spin_lock_init(&jpeg->hw_lock);
	init_completion(&jpeg->reset_done);
	INIT_DELAYED_WORK(&jpeg->timeout_work, qcom_jpeg_timeout_work);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	jpeg->base = devm_platform_ioremap_resource_byname(pdev, "jpeg_hw");
	if (IS_ERR(jpeg->base))
		return PTR_ERR(jpeg->base);

	jpeg->vbif_base = devm_platform_ioremap_resource_byname(pdev, "jpeg_vbif");
	if (IS_ERR(jpeg->vbif_base))
		return PTR_ERR(jpeg->vbif_base);

	jpeg->irq = platform_get_irq(pdev, 0);
	if (jpeg->irq < 0)
		return jpeg->irq;

	for (i = 0; i < QCOM_JPEG_NUM_CLKS; i++)
		jpeg->clks[i].id = qcom_jpeg_clk_names[i];

	ret = devm_clk_bulk_get(dev, QCOM_JPEG_NUM_CLKS, jpeg->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	jpeg->core_clk = jpeg->clks[2].clk;

	jpeg->icc_path = devm_of_icc_get(dev, "jpeg-mem");
	if (IS_ERR(jpeg->icc_path))
		return dev_err_probe(dev, PTR_ERR(jpeg->icc_path),
				     "failed to get interconnect\n");

	ret = devm_request_irq(dev, jpeg->irq, qcom_jpeg_irq, 0,
			       dev_name(dev), jpeg);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	platform_set_drvdata(pdev, jpeg);

	pm_runtime_set_autosuspend_delay(dev, QCOM_JPEG_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	/* Probe hardware version once to confirm clocks/GDSC/MMIO work */
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0) {
		dev_err(dev, "initial runtime resume failed: %d\n", ret);
		goto err_pm;
	}
	dev_info(dev, "Qualcomm JPEG encoder HW version 0x%08x\n",
		 jpeg->hw_version);
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);

	ret = v4l2_device_register(dev, &jpeg->v4l2_dev);
	if (ret)
		goto err_pm;

	jpeg->m2m_dev = v4l2_m2m_init(&qcom_jpeg_m2m_ops);
	if (IS_ERR(jpeg->m2m_dev)) {
		ret = PTR_ERR(jpeg->m2m_dev);
		goto err_v4l2;
	}

	jpeg->vdev.fops = &qcom_jpeg_fops;
	jpeg->vdev.ioctl_ops = &qcom_jpeg_ioctl_ops;
	jpeg->vdev.release = video_device_release_empty;
	jpeg->vdev.lock = &jpeg->lock;
	jpeg->vdev.vfl_dir = VFL_DIR_M2M;
	jpeg->vdev.v4l2_dev = &jpeg->v4l2_dev;
	jpeg->vdev.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	strscpy(jpeg->vdev.name, QCOM_JPEG_NAME, sizeof(jpeg->vdev.name));
	video_set_drvdata(&jpeg->vdev, jpeg);

	ret = video_register_device(&jpeg->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	dev_info(dev, "registered V4L2 M2M JPEG encoder as /dev/%s\n",
		 video_device_node_name(&jpeg->vdev));
	return 0;

err_m2m:
	v4l2_m2m_release(jpeg->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&jpeg->v4l2_dev);
err_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	return ret;
}

static void qcom_jpeg_remove(struct platform_device *pdev)
{
	struct qcom_jpeg_dev *jpeg = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&jpeg->timeout_work);
	video_unregister_device(&jpeg->vdev);
	v4l2_m2m_release(jpeg->m2m_dev);
	v4l2_device_unregister(&jpeg->v4l2_dev);
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id qcom_jpeg_of_match[] = {
	{ .compatible = "qcom,sdm660-jpeg" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, qcom_jpeg_of_match);

static struct platform_driver qcom_jpeg_driver = {
	.probe = qcom_jpeg_probe,
	.remove = qcom_jpeg_remove,
	.driver = {
		.name = QCOM_JPEG_NAME,
		.of_match_table = qcom_jpeg_of_match,
		.pm = pm_ptr(&qcom_jpeg_pm_ops),
	},
};
module_platform_driver(qcom_jpeg_driver);

MODULE_DESCRIPTION("Qualcomm SDM660/SDM630 V4L2 M2M JPEG encoder driver");
MODULE_AUTHOR("Aman <duckyduckg65@gmail.com>");
MODULE_LICENSE("GPL");
