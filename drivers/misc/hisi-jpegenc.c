// SPDX-License-Identifier: GPL-2.0
/*
 * HiSilicon Kirin 990 (ISP/VCodec) V4L2 mem2mem hardware JPEG encoder (JPGENC)
 *
 * Hardware blocks:
 *   - JPGENC core:  0xE8000000 (size 0x1000)
 *   - subctrl:      0xE8004000 (clock enable +0x100, merged IRQ +0x110..0x118)
 *   - CVDR DMA:     0xE8006000 (write port 25, read port 4)
 *   - private SMMU: 0xE8020000 (ARMv7 LPAE stage-1, non-coherent page walk)
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/genalloc.h>
#include <linux/io.h>
#include <linux/io-pgtable.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/videodev2.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-sg.h>
#include <media/videobuf2-v4l2.h>

#include "hisi-jpegenc-tables.h"

#define HJPEG_NAME		"hisi-jpegenc"
#define HJPEG_MIN_W		32
#define HJPEG_MIN_H		32
#define HJPEG_MAX_W		8192
#define HJPEG_MAX_H		8192
#define HJPEG_DEFAULT_W		1280
#define HJPEG_DEFAULT_H		720

/* JPGENC core registers */
#define JPGENC_ENCODE		0x04
#define JPGENC_INIT		0x08
#define JPGENC_HRIGHT1		0x18
#define JPGENC_VBOTTOM		0x1c
#define JPGENC_PIC_FORMAT	0x20
#define JPGENC_RESTART		0x24
#define JPGENC_TQ_Y		0x28
#define JPGENC_TQ_U		0x2c
#define JPGENC_TQ_V		0x30
#define JPGENC_TABLE_DATA	0x3c
#define JPGENC_TABLE_ID		0x40
#define JPGENC_TAC0_LEN		0x44
#define JPGENC_TDC0_LEN		0x48
#define JPGENC_TAC1_LEN		0x4c
#define JPGENC_TDC1_LEN		0x50
#define JPGENC_ERROR_RIS	0x6c
#define JPGENC_ERROR_ICR	0x74
#define JPGENC_STATUS_RIS	0x80
#define JPGENC_STATUS_ICR	0x88
#define JPGENC_JPE_CONFIG	0x90
#define JPGENC_Y_ADDR		0x94
#define JPGENC_UV_ADDR		0x98
#define JPGENC_STRIDE		0x9c
#define JPGENC_SYNCCFG		0x100
#define JPGENC_HRIGHT2		0x104
#define JPGENC_BYTE_CNT		0x108
#define JPGENC_PREFETCH		0x10c
#define JPGENC_PREREAD		0x120
#define JPGENC_INPUT_SWAP	0x124
#define JPGENC_FORCE_CLK_ON	0x130

/* CVDR write port 25 (update group) & read port 4 */
#define CVDR_VP_WR_CFG_25	0x1c0
#define CVDR_VP_WR_AXI_FS_25	0x1c4
#define CVDR_VP_WR_AXI_LINE_25	0x1c8
#define CVDR_VP_WR_IF_CFG_25	0x1cc
#define CVDR_LIMITER_25		0x894
#define CVDR_NR_RD_CFG_4	0x1570
#define CVDR_NR_RD_LIMIT_4	0x1578

/* Private SMMU */
#define SMMU_GLOBAL_BYPASS	0x00
#define SMMU_SMRX_NS(n)		(0x20 + 4 * (n))

#define PIX_FMT_D64		0x1e
#define JPEG_IOVA_START		0x10000000UL
#define JPEG_IOVA_END		0xe0000000UL
#define JPGENC_HEAD_RESERVE	640

struct hjpeg_vb2_buf {
	struct v4l2_m2m_buffer m2m;
	u64 iova;
	size_t mapped_size;
};

static inline struct hjpeg_vb2_buf *vb_to_hjpeg(struct vb2_buffer *vb)
{
	return container_of(vb, struct hjpeg_vb2_buf, m2m.vb.vb2_buf);
}

struct hjpeg_mmu {
	struct io_pgtable_ops *ops;
	struct io_pgtable_cfg cfg;
	struct gen_pool *pool;
	u64 ttbr;
	void *err_va;
	dma_addr_t err_dma;
	bool ready;
};

struct hjpeg_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m_dev;
	struct video_device vdev;
	struct mutex vdev_lock;
	struct mutex hw_lock;

	void __iomem *regs;
	void __iomem *subctrl;
	void __iomem *cvdr;
	void __iomem *smmu;

	struct regulator *media_supply;
	struct regulator *srt_supply;
	struct clk *clk_func;
	struct clk *aclk;
	struct clk *pclk;

	bool powered;
	int open_cnt;
	struct hjpeg_mmu mmu;
	u8 cur_q_luma[64];
	u8 cur_q_chroma[64];
	int cur_quality;
};

struct hjpeg_ctx {
	struct v4l2_fh fh;
	struct hjpeg_dev *dev;
	struct v4l2_ctrl_handler ctrl_hdl;
	u32 width;
	u32 height;
	u32 y_stride;
	u32 in_sizeimage;
	u32 out_sizeimage;
	int quality;
};

static inline struct hjpeg_ctx *file_to_ctx(struct file *file)
{
	return container_of(file->private_data, struct hjpeg_ctx, fh);
}

static inline void jw(struct hjpeg_dev *j, u32 off, u32 val)
{
	writel(val, j->regs + off);
}

static inline u32 jr(struct hjpeg_dev *j, u32 off)
{
	return readl(j->regs + off);
}

/* ------------------------------------------------------------------ SMMU */

static void hjpeg_tlb_flush_all(void *cookie) {}
static void hjpeg_tlb_flush_walk(unsigned long iova, size_t size,
				 size_t granule, void *cookie) {}

static const struct iommu_flush_ops hjpeg_flush_ops = {
	.tlb_flush_all = hjpeg_tlb_flush_all,
	.tlb_flush_walk = hjpeg_tlb_flush_walk,
};

static int hjpeg_mmu_init(struct hjpeg_dev *j)
{
	struct hjpeg_mmu *m = &j->mmu;

	if (m->ready)
		return 0;

	m->cfg = (struct io_pgtable_cfg) {
		.pgsize_bitmap	= SZ_4K,
		.ias		= 32,
		.oas		= 40,
		.coherent_walk	= false, /* Kirin 990 SMMU is non-coherent */
		.tlb		= &hjpeg_flush_ops,
		.iommu_dev	= j->dev,
		.quirks		= IO_PGTABLE_QUIRK_ARM_NS,
	};
	m->ops = alloc_io_pgtable_ops(ARM_32_LPAE_S1, &m->cfg, j);
	if (!m->ops)
		return -ENOMEM;

	m->pool = gen_pool_create(PAGE_SHIFT, -1);
	if (!m->pool)
		goto err_ops;
	if (gen_pool_add(m->pool, JPEG_IOVA_START,
			 JPEG_IOVA_END - JPEG_IOVA_START, -1))
		goto err_pool;

	m->err_va = dma_alloc_coherent(j->dev, PAGE_SIZE, &m->err_dma, GFP_KERNEL);
	if (!m->err_va)
		goto err_pool;

	m->ttbr = m->cfg.arm_lpae_s1_cfg.ttbr;
	m->ready = true;
	return 0;

err_pool:
	gen_pool_destroy(m->pool);
	m->pool = NULL;
err_ops:
	free_io_pgtable_ops(m->ops);
	m->ops = NULL;
	return -ENOMEM;
}

static void hjpeg_mmu_fini(struct hjpeg_dev *j)
{
	struct hjpeg_mmu *m = &j->mmu;

	if (!m->ready)
		return;
	if (m->err_va)
		dma_free_coherent(j->dev, PAGE_SIZE, m->err_va, m->err_dma);
	if (m->pool)
		gen_pool_destroy(m->pool);
	if (m->ops)
		free_io_pgtable_ops(m->ops);
	memset(m, 0, sizeof(*m));
}

static void hjpeg_mmu_unmap_sgt(struct hjpeg_dev *j, u64 iova, size_t size)
{
	unsigned long cur = iova;
	size_t remain = size;

	if (!iova || !size || !j->mmu.ready)
		return;
	while (remain) {
		size_t got = j->mmu.ops->unmap_pages(j->mmu.ops, cur, SZ_4K,
						     remain / SZ_4K, NULL);
		if (!got)
			break;
		cur += got;
		remain -= got;
	}
	gen_pool_free(j->mmu.pool, iova, size);
}

static int hjpeg_mmu_map_sgt(struct hjpeg_dev *j, struct sg_table *sgt,
			     size_t size, u64 *out_iova, size_t *out_size)
{
	size_t aligned = PAGE_ALIGN(size);
	unsigned long iova, cur;
	size_t mapped_total = 0;
	struct scatterlist *sg;
	unsigned int i;
	int ret = 0;

	iova = gen_pool_alloc(j->mmu.pool, aligned);
	if (!iova)
		return -ENOMEM;

	cur = iova;
	for_each_sgtable_sg(sgt, sg, i) {
		phys_addr_t pa = sg_phys(sg);
		size_t len = min_t(size_t, sg->length, aligned - mapped_total);

		if (!len)
			break;
		while (len) {
			size_t got = 0;

			ret = j->mmu.ops->map_pages(j->mmu.ops, cur, pa, SZ_4K,
						    len / SZ_4K,
						    IOMMU_READ | IOMMU_WRITE,
						    GFP_KERNEL, &got);
			cur += got;
			pa += got;
			len -= got;
			mapped_total += got;
			if (ret)
				break;
		}
		if (ret)
			break;
	}
	if (ret) {
		hjpeg_mmu_unmap_sgt(j, iova, mapped_total);
		return ret;
	}
	*out_iova = iova;
	*out_size = aligned;
	return 0;
}

static void hjpeg_smmu_setup(struct hjpeg_dev *j)
{
	u64 ttbr = j->mmu.ttbr;
	u64 err = j->mmu.err_dma;
	u32 scr, fama0, fama1, msb;
	int i;

	scr = readl(j->smmu + SMMU_GLOBAL_BYPASS);
	scr &= ~BIT(0);
	scr &= ~(0xf << 16);
	scr |= (5 << 16);
	scr &= ~(0x3f << 20);
	scr |= (0x1d << 20);
	writel(scr, j->smmu + SMMU_GLOBAL_BYPASS);

	writel(0xff, j->smmu + 0x1c);
	writel(0x00, j->smmu + 0x10);

	writel(lower_32_bits(ttbr), j->smmu + 0x204);
	writel(readl(j->smmu + 0x20c) | BIT(0), j->smmu + 0x20c);

	fama1 = readl(j->smmu + 0x224);
	fama1 = (fama1 & ~0x7f) | (upper_32_bits(ttbr) & 0x7f);
	writel(fama1, j->smmu + 0x224);

	fama0 = readl(j->smmu + 0x220);
	fama0 |= BIT(7);
	writel(fama0, j->smmu + 0x220);

	writel(lower_32_bits(err), j->smmu + 0x304);
	writel(lower_32_bits(err), j->smmu + 0x308);
	msb = readl(j->smmu + 0x300);
	msb &= ~(0x7f | (0x7f << 16));
	msb |= ((upper_32_bits(err) & 0x7f) |
		((upper_32_bits(err) & 0x7f) << 16));
	writel(msb, j->smmu + 0x300);

	/* Stream IDs 0, 4, 5: LPAE translation enabled */
	for (i = 0; i < 3; i++) {
		u32 id = (i == 0) ? 0 : (i == 1) ? 4 : 5;

		writel(readl(j->smmu + SMMU_SMRX_NS(id)) & ~BIT(0),
		       j->smmu + SMMU_SMRX_NS(id));
	}
}

/* ------------------------------------------------------------------ HW */

static void table_data(struct hjpeg_dev *j, const u8 *data, int n)
{
	int i;

	for (i = 0; i + 1 < n; i += 2)
		jw(j, JPGENC_TABLE_DATA, ((u32)data[i] << 8) | data[i + 1]);
}

static void hjpeg_scale_qtable(u8 *dst, const u8 *base, int quality)
{
	/* Vendor luma/chroma_qtable1 are calibrated around IJG quality 85 (scale=30) */
	int scale = (quality < 50) ? (5000 / quality) : (200 - quality * 2);
	int i;

	for (i = 0; i < 64; i++) {
		int v = ((int)base[i] * scale + 15) / 30;
		dst[i] = clamp_t(int, v, 1, 255);
	}
}

static void hjpeg_load_qtables(struct hjpeg_dev *j, int quality)
{
	if (j->cur_quality == quality)
		return;

	hjpeg_scale_qtable(j->cur_q_luma, luma_qtable1, quality);
	hjpeg_scale_qtable(j->cur_q_chroma, chroma_qtable1, quality);

	jw(j, JPGENC_TABLE_ID, 0);
	table_data(j, j->cur_q_luma, 64);
	jw(j, JPGENC_TABLE_ID, 1);
	table_data(j, j->cur_q_chroma, 64);
	jw(j, JPGENC_TABLE_ID, 2);
	table_data(j, luma_qtable2, 64);
	jw(j, JPGENC_TABLE_ID, 3);
	table_data(j, chroma_qtable2, 64);
	j->cur_quality = quality;
}

static void hjpeg_hw_init(struct hjpeg_dev *j)
{
	jw(j, JPGENC_TDC0_LEN, ARRAY_SIZE(luma_dc_bits) + ARRAY_SIZE(luma_dc_value));
	jw(j, JPGENC_TABLE_ID, 4);
	table_data(j, luma_dc_bits, ARRAY_SIZE(luma_dc_bits));
	table_data(j, luma_dc_value, ARRAY_SIZE(luma_dc_value));

	jw(j, JPGENC_TAC0_LEN, ARRAY_SIZE(luma_ac_bits) + ARRAY_SIZE(luma_ac_value));
	jw(j, JPGENC_TABLE_ID, 5);
	table_data(j, luma_ac_bits, ARRAY_SIZE(luma_ac_bits));
	table_data(j, luma_ac_value, ARRAY_SIZE(luma_ac_value));

	jw(j, JPGENC_TDC1_LEN, ARRAY_SIZE(chroma_dc_bits) + ARRAY_SIZE(chroma_dc_value));
	jw(j, JPGENC_TABLE_ID, 6);
	table_data(j, chroma_dc_bits, ARRAY_SIZE(chroma_dc_bits));
	table_data(j, chroma_dc_value, ARRAY_SIZE(chroma_dc_value));

	jw(j, JPGENC_TAC1_LEN, ARRAY_SIZE(chroma_ac_bits) + ARRAY_SIZE(chroma_ac_value));
	jw(j, JPGENC_TABLE_ID, 7);
	table_data(j, chroma_ac_bits, ARRAY_SIZE(chroma_ac_bits));
	table_data(j, chroma_ac_value, ARRAY_SIZE(chroma_ac_value));

	j->cur_quality = -1;
	hjpeg_load_qtables(j, 85);

	jw(j, JPGENC_PREFETCH, 0x975);
	jw(j, JPGENC_RESTART, 0);
	jw(j, JPGENC_SYNCCFG, 0x5);
	jw(j, JPGENC_JPE_CONFIG, 0);
}

static int hjpeg_power_on(struct hjpeg_dev *j)
{
	int ret;

	if (j->powered)
		return 0;

	ret = regulator_enable(j->media_supply);
	if (ret)
		return ret;
	ret = clk_prepare_enable(j->clk_func);
	if (ret)
		goto err_media;
	clk_set_rate(j->clk_func, 600000000);
	ret = regulator_enable(j->srt_supply);
	if (ret)
		goto err_clk;
	if (j->aclk)
		clk_prepare_enable(j->aclk);
	if (j->pclk)
		clk_prepare_enable(j->pclk);

	writel(0x00000000, j->subctrl + 0x80);
	writel(0x08000105, j->subctrl + 0x84);
	writel(0x00000000, j->subctrl + 0x88);
	writel(0x08000085, j->subctrl + 0x8c);
	writel(0x00000000, j->subctrl + 0x90);
	writel(0x08000105, j->subctrl + 0x94);
	writel(0x00000000, j->subctrl + 0x98);
	writel(0x08000085, j->subctrl + 0x9c);

	writel(readl(j->subctrl + 0x100) | BIT(0), j->subctrl + 0x100);
	jw(j, JPGENC_FORCE_CLK_ON, 1);

	hjpeg_smmu_setup(j);
	hjpeg_hw_init(j);
	j->powered = true;
	return 0;

err_clk:
	clk_disable_unprepare(j->clk_func);
err_media:
	regulator_disable(j->media_supply);
	return ret;
}

static void hjpeg_power_off(struct hjpeg_dev *j)
{
	if (!j->powered)
		return;
	jw(j, JPGENC_FORCE_CLK_ON, 0);
	if (j->pclk)
		clk_disable_unprepare(j->pclk);
	if (j->aclk)
		clk_disable_unprepare(j->aclk);
	regulator_disable(j->srt_supply);
	clk_disable_unprepare(j->clk_func);
	regulator_disable(j->media_supply);
	j->powered = false;
}

/* Build standard JFIF + DQT + SOF0 + DHT + SOS header */
static size_t hjpeg_write_header(struct hjpeg_dev *j, u8 *dst, u32 width, u32 height)
{
	u8 *p = dst;
	u16 len;

	/* SOI */
	*p++ = 0xff; *p++ = 0xd8;

	/* DQT 0 (Luma) */
	*p++ = 0xff; *p++ = 0xdb; *p++ = 0x00; *p++ = 67;
	*p++ = 0x00;
	memcpy(p, j->cur_q_luma, 64); p += 64;

	/* DQT 1 (Chroma) */
	*p++ = 0xff; *p++ = 0xdb; *p++ = 0x00; *p++ = 67;
	*p++ = 0x01;
	memcpy(p, j->cur_q_chroma, 64); p += 64;

	/* SOF0 (Baseline DCT, YUV 4:2:0) */
	*p++ = 0xff; *p++ = 0xc0; *p++ = 0x00; *p++ = 17;
	*p++ = 8;
	*p++ = (height >> 8) & 0xff; *p++ = height & 0xff;
	*p++ = (width >> 8) & 0xff;  *p++ = width & 0xff;
	*p++ = 3;
	*p++ = 1; *p++ = 0x22; *p++ = 0; /* Y: 2x2, q0 */
	*p++ = 2; *p++ = 0x11; *p++ = 1; /* Cb: 1x1, q1 */
	*p++ = 3; *p++ = 0x11; *p++ = 1; /* Cr: 1x1, q1 */

	/* DHT DC0 */
	len = 3 + 16 + ARRAY_SIZE(luma_dc_value);
	*p++ = 0xff; *p++ = 0xc4; *p++ = len >> 8; *p++ = len & 0xff;
	*p++ = 0x00;
	memcpy(p, luma_dc_bits, 16); p += 16;
	memcpy(p, luma_dc_value, ARRAY_SIZE(luma_dc_value)); p += ARRAY_SIZE(luma_dc_value);

	/* DHT AC0 */
	len = 3 + 16 + ARRAY_SIZE(luma_ac_value);
	*p++ = 0xff; *p++ = 0xc4; *p++ = len >> 8; *p++ = len & 0xff;
	*p++ = 0x10;
	memcpy(p, luma_ac_bits, 16); p += 16;
	memcpy(p, luma_ac_value, ARRAY_SIZE(luma_ac_value)); p += ARRAY_SIZE(luma_ac_value);

	/* DHT DC1 */
	len = 3 + 16 + ARRAY_SIZE(chroma_dc_value);
	*p++ = 0xff; *p++ = 0xc4; *p++ = len >> 8; *p++ = len & 0xff;
	*p++ = 0x01;
	memcpy(p, chroma_dc_bits, 16); p += 16;
	memcpy(p, chroma_dc_value, ARRAY_SIZE(chroma_dc_value)); p += ARRAY_SIZE(chroma_dc_value);

	/* DHT AC1 */
	len = 3 + 16 + ARRAY_SIZE(chroma_ac_value);
	*p++ = 0xff; *p++ = 0xc4; *p++ = len >> 8; *p++ = len & 0xff;
	*p++ = 0x11;
	memcpy(p, chroma_ac_bits, 16); p += 16;
	memcpy(p, chroma_ac_value, ARRAY_SIZE(chroma_ac_value)); p += ARRAY_SIZE(chroma_ac_value);

	/* SOS */
	*p++ = 0xff; *p++ = 0xda; *p++ = 0x00; *p++ = 12;
	*p++ = 3;
	*p++ = 1; *p++ = 0x00;
	*p++ = 2; *p++ = 0x11;
	*p++ = 3; *p++ = 0x11;
	*p++ = 0; *p++ = 63; *p++ = 0;

	return p - dst;
}

static void hjpeg_device_run(void *priv)
{
	struct hjpeg_ctx *ctx = priv;
	struct hjpeg_dev *j = ctx->dev;
	struct vb2_v4l2_buffer *src_vb, *dst_vb;
	struct hjpeg_vb2_buf *sbuf, *dbuf;
	struct sg_table *src_sgt, *dst_sgt;
	u8 *dst_va;
	u32 width = ctx->width;
	u32 height = ctx->height;
	u32 stride = ctx->y_stride;
	u32 y_size = stride * height;
	u32 last_page, start, cfg, line, ifcfg, rd_cfg;
	u32 bc = 0, i;
	size_t hdr_len, dst_cap;
	u64 y_iova, uv_iova, out_iova;
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;

	mutex_lock(&j->hw_lock);

	src_vb = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (!src_vb || !dst_vb)
		goto out_unlock;

	sbuf = vb_to_hjpeg(&src_vb->vb2_buf);
	dbuf = vb_to_hjpeg(&dst_vb->vb2_buf);
	src_sgt = vb2_dma_sg_plane_desc(&src_vb->vb2_buf, 0);
	dst_sgt = vb2_dma_sg_plane_desc(&dst_vb->vb2_buf, 0);
	dst_va = vb2_plane_vaddr(&dst_vb->vb2_buf, 0);
	dst_cap = vb2_plane_size(&dst_vb->vb2_buf, 0);
	if (!sbuf->iova || !dbuf->iova || !src_sgt || !dst_sgt || !dst_va)
		goto out_done;

	if (hjpeg_power_on(j)) {
		dev_err(j->dev, "power_on failed\n");
		goto out_done;
	}

	dma_sync_sgtable_for_device(j->dev, src_sgt, DMA_TO_DEVICE);
	dma_sync_sgtable_for_device(j->dev, dst_sgt, DMA_FROM_DEVICE);
	hjpeg_load_qtables(j, ctx->quality);

	y_iova = sbuf->iova;
	uv_iova = y_iova + y_size;
	out_iova = dbuf->iova;

	/* Arm CVDR write port 25 (update group); prefetch_bypass=0 for SMMU */
	last_page = (out_iova + dbuf->mapped_size) >> 15;
	start = (out_iova + JPGENC_HEAD_RESERVE) >> 4;
	cfg = (PIX_FMT_D64 & 0x1f) | BIT(5) | ((last_page & 0x7ffff) << 13);
	writel(cfg, j->cvdr + CVDR_VP_WR_CFG_25);
	writel((start & 0x3fffffff) << 2, j->cvdr + CVDR_VP_WR_AXI_FS_25);
	line = 0x3f | (0xf << 11) | (0x3fff << 15);
	writel(line, j->cvdr + CVDR_VP_WR_AXI_LINE_25);
	ifcfg = readl(j->cvdr + CVDR_VP_WR_IF_CFG_25);
	writel(ifcfg & ~BIT(31), j->cvdr + CVDR_VP_WR_IF_CFG_25);
	writel(0x2222, j->cvdr + CVDR_LIMITER_25);

	rd_cfg = readl(j->cvdr + CVDR_NR_RD_CFG_4);
	rd_cfg &= ~(0x1f << 5);
	rd_cfg |= (0x0f << 5) | BIT(17) | BIT(18) | BIT(31);
	writel(rd_cfg, j->cvdr + CVDR_NR_RD_CFG_4);
	writel(0x0fffffff, j->cvdr + CVDR_NR_RD_LIMIT_4);

	/* Program JPGENC core */
	jw(j, JPGENC_PIC_FORMAT, 1); /* YUV420 semi-planar NV12 */
	jw(j, JPGENC_INPUT_SWAP, 0);
	jw(j, JPGENC_HRIGHT1, (width - 1) & 0x1fff);
	jw(j, JPGENC_VBOTTOM, (height - 1) & 0x1fff);
	jw(j, JPGENC_HRIGHT2, 0);
	jw(j, JPGENC_TQ_Y, 0);
	jw(j, JPGENC_TQ_U, 1);
	jw(j, JPGENC_TQ_V, 1);
	/* U_JPEGENC_ADDRESS (huawei,iova_update=1): 30-bit (addr >> 4) in [31:2] */
	jw(j, JPGENC_Y_ADDR, ((u32)(y_iova >> 4)) << 2);
	jw(j, JPGENC_UV_ADDR, ((u32)(uv_iova >> 4)) << 2);
	jw(j, JPGENC_STRIDE, (stride >> 4) << 4);
	jw(j, JPGENC_PREREAD, 4);

	writel(0x1d, j->subctrl + 0x114);
	writel(0x2, j->subctrl + 0x110);
	jw(j, JPGENC_STATUS_ICR, 0x30);
	jw(j, JPGENC_ERROR_ICR, 0xff);
	jw(j, JPGENC_ENCODE, 1);
	jw(j, JPGENC_INIT, 1);

	for (i = 0; i < 500; i++) {
		if ((readl(j->subctrl + 0x118) & 0x2) ||
		    (jr(j, JPGENC_STATUS_RIS) & BIT(4)))
			break;
		usleep_range(100, 200);
	}
	bc = jr(j, JPGENC_BYTE_CNT);
	writel(0x2, j->subctrl + 0x110);
	jw(j, JPGENC_STATUS_ICR, 0x30);
	jw(j, JPGENC_ERROR_ICR, 0xff);

	dma_sync_sgtable_for_cpu(j->dev, dst_sgt, DMA_FROM_DEVICE);

	if (bc > 0 && bc + JPGENC_HEAD_RESERVE <= dst_cap) {
		hdr_len = hjpeg_write_header(j, dst_va, width, height);
		if (hdr_len <= JPGENC_HEAD_RESERVE) {
			memmove(dst_va + hdr_len, dst_va + JPGENC_HEAD_RESERVE, bc);
			vb2_set_plane_payload(&dst_vb->vb2_buf, 0, hdr_len + bc);
			v4l2_m2m_buf_copy_metadata(src_vb, dst_vb, true);
			dst_vb->field = V4L2_FIELD_NONE;
			if (ctx->fh.m2m_ctx->is_draining &&
			    v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) == 0) {
				static const struct v4l2_event eos_ev = {
					.type = V4L2_EVENT_EOS,
				};

				dst_vb->flags |= V4L2_BUF_FLAG_LAST;
				v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
				v4l2_event_queue_fh(&ctx->fh, &eos_ev);
			}
			state = VB2_BUF_STATE_DONE;
		}
	} else {
		dev_warn(j->dev, "encode failed: bc=%u status=%#x err=%#x in=%#llx out=%#llx\n",
			 bc, jr(j, JPGENC_STATUS_RIS), jr(j, JPGENC_ERROR_RIS),
			 y_iova, out_iova);
	}

out_done:
	v4l2_m2m_buf_done(src_vb, state);
	v4l2_m2m_buf_done(dst_vb, state);
out_unlock:
	v4l2_m2m_job_finish(j->m2m_dev, ctx->fh.m2m_ctx);
	mutex_unlock(&j->hw_lock);
}

static const struct v4l2_m2m_ops hjpeg_m2m_ops = {
	.device_run = hjpeg_device_run,
};

/* ------------------------------------------------------------------ vb2 */

static int hjpeg_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			     unsigned int *nplanes, unsigned int sizes[],
			     struct device *alloc_devs[])
{
	struct hjpeg_ctx *ctx = vb2_get_drv_priv(vq);
	u32 sz = V4L2_TYPE_IS_OUTPUT(vq->type) ? ctx->in_sizeimage : ctx->out_sizeimage;

	if (*nplanes)
		return sizes[0] < sz ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = sz;
	return 0;
}

static int hjpeg_buf_init(struct vb2_buffer *vb)
{
	struct hjpeg_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct hjpeg_vb2_buf *b = vb_to_hjpeg(vb);
	struct sg_table *sgt = vb2_dma_sg_plane_desc(vb, 0);

	if (vb->memory == VB2_MEMORY_DMABUF || !sgt)
		return 0;
	return hjpeg_mmu_map_sgt(ctx->dev, sgt, vb2_plane_size(vb, 0),
				 &b->iova, &b->mapped_size);
}

static void hjpeg_buf_cleanup(struct vb2_buffer *vb)
{
	struct hjpeg_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct hjpeg_vb2_buf *b = vb_to_hjpeg(vb);

	if (b->iova) {
		hjpeg_mmu_unmap_sgt(ctx->dev, b->iova, b->mapped_size);
		b->iova = 0;
		b->mapped_size = 0;
	}
}

static int hjpeg_buf_prepare(struct vb2_buffer *vb)
{
	struct hjpeg_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	u32 sz = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
		 ctx->in_sizeimage : ctx->out_sizeimage;

	if (vb2_plane_size(vb, 0) < sz)
		return -EINVAL;
	if (vb->memory == VB2_MEMORY_DMABUF) {
		struct hjpeg_vb2_buf *b = vb_to_hjpeg(vb);
		struct sg_table *sgt = vb2_dma_sg_plane_desc(vb, 0);

		if (!sgt)
			return -EINVAL;
		if (!b->iova)
			return hjpeg_mmu_map_sgt(ctx->dev, sgt,
						 vb2_plane_size(vb, 0),
						 &b->iova, &b->mapped_size);
	}
	return 0;
}

static void hjpeg_buf_finish(struct vb2_buffer *vb)
{
	if (vb->memory == VB2_MEMORY_DMABUF)
		hjpeg_buf_cleanup(vb);
}

static void hjpeg_buf_queue(struct vb2_buffer *vb)
{
	struct hjpeg_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void hjpeg_stop_streaming(struct vb2_queue *vq)
{
	struct hjpeg_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		vbuf = V4L2_TYPE_IS_OUTPUT(vq->type) ?
		       v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
		       v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops hjpeg_qops = {
	.queue_setup = hjpeg_queue_setup,
	.buf_init = hjpeg_buf_init,
	.buf_cleanup = hjpeg_buf_cleanup,
	.buf_prepare = hjpeg_buf_prepare,
	.buf_finish = hjpeg_buf_finish,
	.buf_queue = hjpeg_buf_queue,
	.stop_streaming = hjpeg_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int hjpeg_queue_init(void *priv, struct vb2_queue *src_vq,
			    struct vb2_queue *dst_vq)
{
	struct hjpeg_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct hjpeg_vb2_buf);
	src_vq->ops = &hjpeg_qops;
	src_vq->mem_ops = &vb2_dma_sg_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->vdev_lock;
	src_vq->dev = ctx->dev->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct hjpeg_vb2_buf);
	dst_vq->ops = &hjpeg_qops;
	dst_vq->mem_ops = &vb2_dma_sg_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->vdev_lock;
	dst_vq->dev = ctx->dev->dev;

	return vb2_queue_init(dst_vq);
}

/* ------------------------------------------------------------------ ioctls */

static int hjpeg_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, HJPEG_NAME, sizeof(cap->driver));
	strscpy(cap->card, "HiSilicon Kirin 990 JPGENC", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:" HJPEG_NAME, sizeof(cap->bus_info));
	return 0;
}

static int hjpeg_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV12;
	return 0;
}

static int hjpeg_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_JPEG;
	f->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int hjpeg_enum_framesizes(struct file *file, void *priv,
				 struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index)
		return -EINVAL;
	if (fsize->pixel_format != V4L2_PIX_FMT_NV12 &&
	    fsize->pixel_format != V4L2_PIX_FMT_JPEG)
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = HJPEG_MIN_W;
	fsize->stepwise.max_width = HJPEG_MAX_W;
	fsize->stepwise.step_width = 16;
	fsize->stepwise.min_height = HJPEG_MIN_H;
	fsize->stepwise.max_height = HJPEG_MAX_H;
	fsize->stepwise.step_height = 2;
	return 0;
}

static int hjpeg_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct hjpeg_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;

	pix->width = ctx->width;
	pix->height = ctx->height;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_JPEG;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		pix->pixelformat = V4L2_PIX_FMT_NV12;
		pix->bytesperline = ctx->y_stride;
		pix->sizeimage = ctx->in_sizeimage;
	} else {
		pix->pixelformat = V4L2_PIX_FMT_JPEG;
		pix->bytesperline = 0;
		pix->sizeimage = ctx->out_sizeimage;
	}
	return 0;
}

static int hjpeg_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format *pix = &f->fmt.pix;
	u32 w = ALIGN(clamp_t(u32, pix->width, HJPEG_MIN_W, HJPEG_MAX_W), 16);
	u32 h = ALIGN(clamp_t(u32, pix->height, HJPEG_MIN_H, HJPEG_MAX_H), 2);

	pix->width = w;
	pix->height = h;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_JPEG;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		pix->pixelformat = V4L2_PIX_FMT_NV12;
		pix->bytesperline = w;
		pix->sizeimage = w * h * 3 / 2;
	} else {
		pix->pixelformat = V4L2_PIX_FMT_JPEG;
		pix->bytesperline = 0;
		pix->sizeimage = clamp_t(u32, w * h, 256 * 1024, 8 * 1024 * 1024);
	}
	return 0;
}

static int hjpeg_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct hjpeg_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	int ret;

	if (vb2_is_busy(vq))
		return -EBUSY;

	ret = hjpeg_try_fmt(file, priv, f);
	if (ret)
		return ret;

	ctx->width = f->fmt.pix.width;
	ctx->height = f->fmt.pix.height;
	ctx->y_stride = ctx->width;
	ctx->in_sizeimage = ctx->y_stride * ctx->height * 3 / 2;
	ctx->out_sizeimage = clamp_t(u32, ctx->width * ctx->height,
				     256 * 1024, 8 * 1024 * 1024);
	return 0;
}

static int hjpeg_subscribe_event(struct v4l2_fh *fh,
				 const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

static int hjpeg_encoder_cmd(struct file *file, void *fh,
			     struct v4l2_encoder_cmd *ec)
{
	struct hjpeg_ctx *ctx = file_to_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_encoder_cmd(file, fh, ec);
	if (ret)
		return ret;

	if (ec->cmd == V4L2_ENC_CMD_STOP &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx)) {
		static const struct v4l2_event eos_ev = { .type = V4L2_EVENT_EOS };
		v4l2_event_queue_fh(&ctx->fh, &eos_ev);
	}
	return 0;
}

static const struct v4l2_ioctl_ops hjpeg_ioctl_ops = {
	.vidioc_querycap = hjpeg_querycap,
	.vidioc_enum_fmt_vid_out = hjpeg_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = hjpeg_enum_fmt_cap,
	.vidioc_enum_framesizes = hjpeg_enum_framesizes,
	.vidioc_g_fmt_vid_out = hjpeg_g_fmt,
	.vidioc_g_fmt_vid_cap = hjpeg_g_fmt,
	.vidioc_try_fmt_vid_out = hjpeg_try_fmt,
	.vidioc_try_fmt_vid_cap = hjpeg_try_fmt,
	.vidioc_s_fmt_vid_out = hjpeg_s_fmt,
	.vidioc_s_fmt_vid_cap = hjpeg_s_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = hjpeg_encoder_cmd,
	.vidioc_subscribe_event = hjpeg_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ------------------------------------------------------------------ ctrls */

static int hjpeg_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct hjpeg_ctx *ctx = container_of(ctrl->handler, struct hjpeg_ctx, ctrl_hdl);

	if (ctrl->id == V4L2_CID_JPEG_COMPRESSION_QUALITY)
		ctx->quality = ctrl->val;
	return 0;
}

static const struct v4l2_ctrl_ops hjpeg_ctrl_ops = {
	.s_ctrl = hjpeg_s_ctrl,
};

/* ------------------------------------------------------------------ fops */

static int hjpeg_open(struct file *file)
{
	struct hjpeg_dev *j = video_drvdata(file);
	struct hjpeg_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;
	ctx->dev = j;
	ctx->width = HJPEG_DEFAULT_W;
	ctx->height = HJPEG_DEFAULT_H;
	ctx->y_stride = ctx->width;
	ctx->in_sizeimage = ctx->y_stride * ctx->height * 3 / 2;
	ctx->out_sizeimage = clamp_t(u32, ctx->width * ctx->height,
				     256 * 1024, 8 * 1024 * 1024);
	ctx->quality = 85;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, 1);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &hjpeg_ctrl_ops,
			  V4L2_CID_JPEG_COMPRESSION_QUALITY, 1, 100, 1, 85);
	if (ctx->ctrl_hdl.error) {
		ret = ctx->ctrl_hdl.error;
		goto err_ctrl;
	}
	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(j->m2m_dev, ctx, hjpeg_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrl;
	}

	mutex_lock(&j->hw_lock);
	j->open_cnt++;
	mutex_unlock(&j->hw_lock);

	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int hjpeg_release(struct file *file)
{
	struct hjpeg_ctx *ctx = file_to_ctx(file);
	struct hjpeg_dev *j = ctx->dev;

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);

	mutex_lock(&j->hw_lock);
	if (j->open_cnt > 0 && --j->open_cnt == 0)
		hjpeg_power_off(j);
	mutex_unlock(&j->hw_lock);
	return 0;
}

static const struct v4l2_file_operations hjpeg_fops = {
	.owner = THIS_MODULE,
	.open = hjpeg_open,
	.release = hjpeg_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* ------------------------------------------------------------------ probe */

static int hjpeg_probe(struct platform_device *pdev)
{
	struct hjpeg_dev *j;
	u32 base[2];
	int ret;

	j = devm_kzalloc(&pdev->dev, sizeof(*j), GFP_KERNEL);
	if (!j)
		return -ENOMEM;
	j->dev = &pdev->dev;
	mutex_init(&j->vdev_lock);
	mutex_init(&j->hw_lock);

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(40));
	if (ret)
		return ret;

	j->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(j->regs))
		return PTR_ERR(j->regs);

	if (of_property_read_u32_array(pdev->dev.of_node, "huawei,subctrl-base",
				       base, 2))
		return -EINVAL;
	j->subctrl = devm_ioremap(&pdev->dev, base[0], base[1]);
	j->cvdr = devm_ioremap(&pdev->dev, 0xe8006000, 0x2000);
	j->smmu = devm_ioremap(&pdev->dev, 0xe8020000, 0x20000);
	if (!j->subctrl || !j->cvdr || !j->smmu)
		return -ENOMEM;

	j->media_supply = devm_regulator_get(&pdev->dev, "hjpeg-media");
	if (IS_ERR(j->media_supply))
		return dev_err_probe(&pdev->dev, PTR_ERR(j->media_supply), "hjpeg-media\n");
	j->srt_supply = devm_regulator_get(&pdev->dev, "hjpeg-srt");
	if (IS_ERR(j->srt_supply))
		return dev_err_probe(&pdev->dev, PTR_ERR(j->srt_supply), "hjpeg-srt\n");

	j->clk_func = devm_clk_get(&pdev->dev, "clk_jpg_func");
	if (IS_ERR(j->clk_func))
		return dev_err_probe(&pdev->dev, PTR_ERR(j->clk_func), "clk_jpg_func\n");
	j->aclk = devm_clk_get_optional(&pdev->dev, "aclk_jpg");
	if (IS_ERR(j->aclk))
		return PTR_ERR(j->aclk);
	j->pclk = devm_clk_get_optional(&pdev->dev, "pclk_jpg");
	if (IS_ERR(j->pclk))
		return PTR_ERR(j->pclk);

	ret = hjpeg_mmu_init(j);
	if (ret)
		return ret;

	ret = v4l2_device_register(&pdev->dev, &j->v4l2_dev);
	if (ret)
		goto err_mmu;

	j->m2m_dev = v4l2_m2m_init(&hjpeg_m2m_ops);
	if (IS_ERR(j->m2m_dev)) {
		ret = PTR_ERR(j->m2m_dev);
		goto err_v4l2;
	}

	j->vdev.lock = &j->vdev_lock;
	j->vdev.v4l2_dev = &j->v4l2_dev;
	j->vdev.fops = &hjpeg_fops;
	j->vdev.ioctl_ops = &hjpeg_ioctl_ops;
	j->vdev.release = video_device_release_empty;
	j->vdev.vfl_dir = VFL_DIR_M2M;
	j->vdev.device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M;
	strscpy(j->vdev.name, HJPEG_NAME, sizeof(j->vdev.name));
	video_set_drvdata(&j->vdev, j);

	ret = video_register_device(&j->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	platform_set_drvdata(pdev, j);
	dev_info(&pdev->dev, "Kirin 990 V4L2 JPEG encoder registered as /dev/%s\n",
		 video_device_node_name(&j->vdev));
	return 0;

err_m2m:
	v4l2_m2m_release(j->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&j->v4l2_dev);
err_mmu:
	hjpeg_mmu_fini(j);
	return ret;
}

static void hjpeg_remove(struct platform_device *pdev)
{
	struct hjpeg_dev *j = platform_get_drvdata(pdev);

	video_unregister_device(&j->vdev);
	v4l2_m2m_release(j->m2m_dev);
	v4l2_device_unregister(&j->v4l2_dev);
	hjpeg_power_off(j);
	hjpeg_mmu_fini(j);
}

static const struct of_device_id hjpeg_of_match[] = {
	{ .compatible = "huawei,hjpeg" },
	{ }
};
MODULE_DEVICE_TABLE(of, hjpeg_of_match);

static struct platform_driver hjpeg_driver = {
	.probe = hjpeg_probe,
	.remove = hjpeg_remove,
	.driver = {
		.name = HJPEG_NAME,
		.of_match_table = hjpeg_of_match,
	},
};
module_platform_driver(hjpeg_driver);

MODULE_DESCRIPTION("HiSilicon Kirin 990 V4L2 M2M hardware JPEG encoder (JPGENC)");
MODULE_AUTHOR("misaka-imouto");
MODULE_LICENSE("GPL");
