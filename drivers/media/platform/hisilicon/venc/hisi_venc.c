// SPDX-License-Identifier: GPL-2.0
/*
 * HiSilicon Kirin 990 (VCodec V500, VEDU V500R003) video encoder driver
 *
 * Implements a standard V4L2 mem2mem stateful video encoder for H.264 and HEVC.
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/panic_notifier.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-sg.h>

#include "hisi_venc.h"

static unsigned int clk_level = 1;
module_param(clk_level, uint, 0644);
MODULE_PARM_DESC(clk_level, "encoder clock: 0 = 640 MHz, 1 = 480 MHz, 2 = 332 MHz, 3 = 207.5 MHz");

/*
 * The encoder is still bring-up only: the VEDU needs a large register set and
 * internal work buffers (PMV, QPG, NBI, PME and the rec headers) that this
 * driver does not program yet.  Starting it faults in the SMMU and the
 * asynchronous SError panics the machine, so refuse to encode unless asked.
 */
static bool bringup = true;
module_param(bringup, bool, 0644);
MODULE_PARM_DESC(bringup, "allow starting the encoder (default 1)");

/* bring-up: the EMUI10 register ABI may be shifted relative to our header */
static uint reg_shift;
module_param(reg_shift, uint, 0644);
MODULE_PARM_DESC(reg_shift, "byte offset added to VEDU core register writes");

static uint qos_cfg;
module_param(qos_cfg, uint, 0644);
MODULE_PARM_DESC(qos_cfg, "program the VENC bus QoS registers on power on (hard-resets this board)");

static uint core_sel;
module_param(core_sel, uint, 0644);
MODULE_PARM_DESC(core_sel, "VEDU core to drive (0 or 1)");

static uint mode_extra;
module_param(mode_extra, uint, 0644);
MODULE_PARM_DESC(mode_extra, "bits ORed into the template MODE value");

static uint start_mode;
module_param(start_mode, uint, 0644);
MODULE_PARM_DESC(start_mode, "start sequence variant (bring-up)");

/* bring-up bisect: skip the VEDU register programming / the start kick */
static bool skip_regs;
module_param(skip_regs, bool, 0644);
MODULE_PARM_DESC(skip_regs, "do not program the VEDU core registers");

static bool no_start;
module_param(no_start, bool, 0644);
MODULE_PARM_DESC(no_start, "program the VEDU but do not kick it");

/*
 * The vendor HAL sets encode_info->is_reset on the first frame, which makes the
 * vendor driver power the core off and on again before it programs the
 * registers (venc_regulator_reset()).  The 6.18 driver only powers up once at
 * probe.  Try doing the same power cycle before the first frame.
 */
static bool power_cycle;
module_param(power_cycle, bool, 0644);
MODULE_PARM_DESC(power_cycle, "power-cycle the VEDU core before the first frame (tried, no effect)");

/*
 * The CRG has separate power/isolation bits for VENC.  The ATF ip-regulator
 * call may only switch the power domain; if the core stays isolated, the
 * register file is reachable but the pipeline never runs.  Read the status and
 * optionally request power + deassert isolation.
 */
static bool crg_fix;
module_param(crg_fix, bool, 0644);
MODULE_PARM_DESC(crg_fix, "set PERPWREN and ISODIS for VENC in the CRG");

/* Cycle the CRG power switch itself (PERPWRDIS -> PERPWREN -> ISODIS). */
static bool crg_reset;
module_param(crg_reset, bool, 0644);
MODULE_PARM_DESC(crg_reset, "hard power-cycle VENC through the CRG before enabling clocks (hard-resets this board)");

static bool use_template = true;
module_param(use_template, bool, 0644);
MODULE_PARM_DESC(use_template, "apply hivenc_idr_template[] (0 = minimal IDR like Round 3/4)");

static bool fix_mode = true;
module_param(fix_mode, bool, 0644);
MODULE_PARM_DESC(fix_mode, "override template MODE to non-HFBC IDR with timer enabled");

static bool scan_status;
module_param(scan_status, bool, 0644);
MODULE_PARM_DESC(scan_status, "scan VEDU status ranges on IRQ/timeout");

static bool smmu_bypass;
module_param(smmu_bypass, bool, 0644);
MODULE_PARM_DESC(smmu_bypass, "enable SMMU global bypass and use physical DMA-coherent addresses");

#define VENC_CRG_BASE		0xfff05000
#define VENC_CRG_ISOEN		0x144
#define VENC_CRG_ISODIS		0x148
#define VENC_CRG_ISOSTAT	0x14c
#define VENC_CRG_PERPWREN	0x150
#define VENC_CRG_PERPWRSTAT	0x158
#define VENC_CRG_PERPWRACK	0x15c
#define VENC_CRG_PERPWRDIS	0x154
#define VENC_CRG_PERI_STAT2	0x118
#define VENC_CRG_PWR_BIT	BIT(1)	/* vencpwren / venc_iso_en */

#define VENC_MEDIA2_CRG_BASE	0xe9300000
#define VENC_MEDIA2_ATDIV_BIT	BIT(13)	/* clk_atdiv_venc gate */

/* ------------------------------------------------------------------ formats */

static const u32 hivenc_raw_fmts[] = {
	V4L2_PIX_FMT_NV12,
	V4L2_PIX_FMT_NV21,
	V4L2_PIX_FMT_YUV420,
};

static const u32 hivenc_coded_fmts[] = {
	V4L2_PIX_FMT_H264,
	V4L2_PIX_FMT_HEVC,
};

static inline struct hivenc_ctx *file_to_ctx(struct file *file)
{
	return container_of(file->private_data, struct hivenc_ctx, fh);
}

static struct hivenc_q_data *hivenc_get_q_data(struct hivenc_ctx *ctx,
					       enum v4l2_buf_type type)
{
	if (V4L2_TYPE_IS_OUTPUT(type))
		return &ctx->out_q;
	return &ctx->cap_q;
}


/*
 * H.264 IDR register template for 320x240, extracted from the vendor userspace
 * HAL (libOMX.hisi.video.encoder.so, EMUI 10) by emulating
 * VencDrvInitParaCfgH264() + VeduHalCfgReg() with Unicorn.  The EMUI10
 * all_reg struct is our CFG layout shifted by +0x18, which is how the offsets
 * below were derived.  Address/stride/stream registers are not part of the
 * template; they are programmed per frame.
 */
static const struct {
	u32 reg;
	u32 val;
} hivenc_idr_template[] = {
	{0x00000, 0x000000cf}, /* VEDU_VCPI_INTMASK */
	{0x00018, 0x40021504}, /* VEDU_VCPI_MODE */
	{0x0003c, 0x00008903}, /* VEDU_VCPI_RC_ENABLE */
	{0x00048, 0x00000001}, /* VEDU_PPFD_ST_CFG */
	{0x0004c, 0x00080c00}, /* VEDU_VCPI_QPCFG */
	{0x00050, 0x0001330a}, /* VEDU_QPG_MAX_MIN_QP */
	{0x00058, 0x00000001}, /* VEDU_QPG_ROW_TARGET_BITS */
	{0x0005c, 0x00000016}, /* VEDU_QPG_AVERAGE_LCU_BITS */
	{0x00060, 0x03030201}, /* VEDU_QPG_CU_QP_DELTA_THRESH_REG0 */
	{0x00064, 0x05050404}, /* VEDU_QPG_CU_QP_DELTA_THRESH_REG1 */
	{0x00068, 0x0f080808}, /* VEDU_QPG_CU_QP_DELTA_THRESH_REG2 */
	{0x0006c, 0x1919140f}, /* VEDU_QPG_CU_QP_DELTA_THRESH_REG3 */
	{0x00070, 0x5555555a}, /* VEDU_QPG_DELTA_LEVEL */
	{0x00074, 0x00000008}, /* VEDU_QPG_MADI_SWITCH_THR */
	{0x00078, 0x20220080}, /* VEDU_QPG_CURR_SAD_EN */
	{0x0007c, 0x55555555}, /* VEDU_QPG_CURR_SAD_LEVEL */
	{0x00084, 0x05050303}, /* VEDU_QPG_CURR_SAD_THRESH1 */
	{0x00088, 0x0f080808}, /* VEDU_QPG_CURR_SAD_THRESH2 */
	{0x0008c, 0x19191414}, /* VEDU_QPG_CURR_SAD_THRESH3 */
	{0x00090, 0x02800000}, /* VEDU_LUMA_RC */
	{0x00094, 0x55555550}, /* VEDU_LUMA_LEVEL */
	{0x00098, 0x14140101}, /* VEDU_LUMA_THRESH0 */
	{0x0009c, 0x32322828}, /* VEDU_LUMA_THRESH1 */
	{0x000a0, 0xe6e6c8c8}, /* VEDU_LUMA_THRESH2 */
	{0x000a4, 0xffffffff}, /* VEDU_LUMA_THRESH3 */
	{0x000f0, 0x0000071f}, /* VEDU_VCPI_OUTSTD */
	{0x000f4, 0x00001806}, /* VEDU_VCTRL_LCU_BASELINE */
	{0x000f8, 0x00015858}, /* VEDU_VCPI_SPMEM_CTRL_0 */
	{0x000fc, 0x55554505}, /* VEDU_VCPI_SPMEM_CTRL_1 */
	{0x00100, 0x00052a05}, /* VEDU_VCPI_SPMEM_CTRL_2 */
	{0x00104, 0x00000850}, /* VEDU_VCPI_TPMEM_CTRL_0 */
	{0x00108, 0x00004858}, /* VEDU_VCPI_TPMEM_CTRL_1 */
	{0x00200, 0x00100000}, /* VEDU_CURLD_GCFG */
	{0x0020c, 0x0000f307}, /* VEDU_VCPI_INTRA_INTER_CU_EN */
	{0x00210, 0x00000001}, /* VEDU_VCPI_CROSS_TILE_SLC */
	{0x0021c, 0x000f001f}, /* VEDU_VCPI_SW_L0_SIZE */
	{0x00220, 0x000f001f}, /* VEDU_VCPI_SW_L1_SIZE */
	{0x00234, 0xffffffff}, /* VEDU_INTRA_CHNL4_ANG_0EN */
	{0x00238, 0x00000007}, /* VEDU_INTRA_CHNL4_ANG_1EN */
	{0x0023c, 0xffffffff}, /* VEDU_INTRA_CHNL8_ANG_0EN */
	{0x00240, 0x00000007}, /* VEDU_INTRA_CHNL8_ANG_1EN */
	{0x00244, 0xffffffff}, /* VEDU_INTRA_CHNL16_ANG_0EN */
	{0x00248, 0x00000007}, /* VEDU_INTRA_CHNL16_ANG_1EN */
	{0x0024c, 0xffffffff}, /* VEDU_INTRA_CHNL32_ANG_0EN */
	{0x00250, 0x00000007}, /* VEDU_INTRA_CHNL32_ANG_1EN */
	{0x00254, 0x00000020}, /* VEDU_PACK_CU_PARAMETER */
	{0x00258, 0x00000033}, /* VEDU_PACK_PCM_PARAMETER */
	{0x00290, 0x03c00040}, /* VEDU_VCPI_OSD_POS_4 */
	{0x00294, 0x03ac0040}, /* VEDU_VCPI_OSD_POS_5 */
	{0x0038c, 0x03ff03ff}, /* VEDU_VCTRL_ROI_SIZE_0 */
	{0x00390, 0x03ff03ff}, /* VEDU_VCTRL_ROI_SIZE_1 */
	{0x00394, 0x03ff03ff}, /* VEDU_VCTRL_ROI_SIZE_2 */
	{0x00398, 0x03ff03ff}, /* VEDU_VCTRL_ROI_SIZE_3 */
	{0x0039c, 0x03ff03ff}, /* VEDU_VCTRL_ROI_SIZE_4 */
	{0x003a0, 0x03ff03ff}, /* VEDU_VCTRL_ROI_SIZE_5 */
	{0x003a4, 0x03ff03ff}, /* VEDU_VCTRL_ROI_SIZE_6 */
	{0x003a8, 0x03ff03ff}, /* VEDU_VCTRL_ROI_SIZE_7 */
	{0x003ac, 0x01ff01ff}, /* VEDU_VCTRL_ROI_START_0 */
	{0x003b0, 0x01ff01ff}, /* VEDU_VCTRL_ROI_START_1 */
	{0x003b4, 0x01ff01ff}, /* VEDU_VCTRL_ROI_START_2 */
	{0x003b8, 0x01ff01ff}, /* VEDU_VCTRL_ROI_START_3 */
	{0x003bc, 0x01ff01ff}, /* VEDU_VCTRL_ROI_START_4 */
	{0x003c0, 0x01ff01ff}, /* VEDU_VCTRL_ROI_START_5 */
	{0x003c4, 0x01ff01ff}, /* VEDU_VCTRL_ROI_START_6 */
	{0x003c8, 0x01ff01ff}, /* VEDU_VCTRL_ROI_START_7 */
	{0x00404, 0x013f00ef}, /* VEDU_VCPI_PICSIZE_PIX */
	{0x00410, 0x00000003}, /* VEDU_VCPI_VLC_CONFIG */
	{0x0041c, 0x00000003}, /* VEDU_VCPI_TMV_LOAD */
	{0x00438, 0x02010200}, /* VEDU_CABAC_GLB_CFG */
	{0x004ac, 0x007f3f3f}, /* VEDU_VLC_SLCHDRPARA */
	{0x00500, 0x00043300}, /* VEDU_QPG_LOWLUMA */
	{0x00504, 0x00003300}, /* VEDU_QPG_HEDGE */
	{0x00508, 0x00003300}, /* VEDU_QPG_HEDGE_MOVE */
	{0x0050c, 0x0003330a}, /* VEDU_QPG_SKIN */
	{0x0051c, 0x0000001a}, /* VEDU_QPG_LAMBDA_MODE */
	{0x00520, 0x00055108}, /* VEDU_QPG_QP_RESTRAIN */
	{0x00524, 0x0c080401}, /* VEDU_QPG_CU_MIN_SAD_THRESH_0 */
	{0x0052c, 0x0000a334}, /* VEDU_QPG_FLAT_REGION */
	{0x00530, 0x00008080}, /* VEDU_QPG_RES_COEF */
	{0x00534, 0x00000010}, /* VEDU_TILE_RC */
	{0x00538, 0x0030a330}, /* VEDU_CHROMA_PROTECT */
	{0x0053c, 0x02850000}, /* VEDU_PME_QPG_RC_THR0 */
	{0x00544, 0x003c0400}, /* VEDU_PME_LOW_LUMA_THR */
	{0x00548, 0x7d857b85}, /* VEDU_PME_CHROMA_FLAT */
	{0x0054c, 0x64280201}, /* VEDU_PME_LUMA_FLAT */
	{0x00550, 0x16b20040}, /* VEDU_PME_MADI_FLAT */
	{0x00558, 0x00000100}, /* VEDU_PPFD_ST_LEN0 */
	{0x00564, 0x000055ab}, /* VEDU_TQITQ_DEADZONE */
	{0x00568, 0x10100000}, /* VEDU_VCPI_PME_PARAM */
	{0x00570, 0x00008080}, /* VEDU_VCPI_PINTRA_THRESH0 */
	{0x00574, 0x00008080}, /* VEDU_VCPI_PINTRA_THRESH1 */
	{0x00580, 0x00010100}, /* VEDU_VCPI_INTRA16_LOW_POWER */
	{0x00584, 0x00000100}, /* VEDU_VCPI_INTRA_REDUCE_RDO_NUM */
	{0x0058c, 0x00000808}, /* VEDU_PME_SKIP_LARGE_RES */
	{0x00624, 0x00000f25}, /* VEDU_PME_NEW_COST */
	{0x00630, 0x000001ff}, /* VEDU_PME_INTRABLK_DET */
	{0x00634, 0x05050f0f}, /* VEDU_PME_INTRABLK_DET_THR */
	{0x00638, 0x87a0647f}, /* VEDU_PME_SKIN_THR */
	{0x0063c, 0x009a1420}, /* VEDU_PME_STRONG_EDGE */
	{0x00640, 0x00010003}, /* VEDU_PME_LARGE_MOVE_THR */
	{0x00644, 0x00400308}, /* VEDU_PME_INTER_STRONG_EDGE */
	{0x00648, 0x08030401}, /* VEDU_PME_CHROMA_STRONG_EDGE */
	{0x0064c, 0x00000404}, /* VEDU_CHROMA_SAD_THR */
	{0x00650, 0xe68c8764}, /* VEDU_CHROMA_FG_THR */
	{0x00654, 0x88788c74}, /* VEDU_CHROMA_BG_THR */
	{0x00658, 0x014a010c}, /* VEDU_CHROMA_SUM_FG_THR */
	{0x0065c, 0x01040064}, /* VEDU_CHROMA_SUM_BG_THR */
	{0x00660, 0x00f00010}, /* VEDU_CHROMA_FG_COUNT_THR */
	{0x00664, 0x00f00010}, /* VEDU_CHROMA_BG_COUNT_THR */
	{0x00668, 0x00000004}, /* VEDU_PME_MOVE_SCENE_THR */
	{0x00694, 0x0000000d}, /* VEDU_INTRA_BIT_WEIGHT */
	{0x0084c, 0x00000002}, /* VEDU_VCPI_LOW_POWER */
	{0x00854, 0x00000012}, /* VEDU_VCPI_PRE_JUDGE_EXT_EN */
	{0x00884, 0x00080008}, /* VEDU_PME_WINDOW_SIZE0_L0 */
	{0x00888, 0x00080008}, /* VEDU_PME_WINDOW_SIZE0_L1 */
	{0x00894, 0x00140100}, /* VEDU_VCPI_PRE_JUDGE_COST_THR */
	{0x00898, 0xa0c000ff}, /* VEDU_VCPI_IBLK_PRE_MV_THR */
	{0x0089c, 0x00000400}, /* VEDU_PME_IBLK_COST_THR */
	{0x008a0, 0x00c04010}, /* VEDU_PME_TR_WEIGHTX */
	{0x008a4, 0x00302010}, /* VEDU_PME_TR_WEIGHTY */
	{0x008a8, 0x00000124}, /* VEDU_PME_SR_WEIGHT */
	{0x008b0, 0x0000050a}, /* VEDU_IME_FME_LPOW_THR */
	{0x00b94, 0x000001e0}, /* VEDU_VCPI_PMEST_STRIDE */
};

static const struct {
	u32 reg;
	u32 val;
} hivenc_hevc_template[] = {
	{0x00000, 0x000000cf}, /* VEDU_VCPI_INTMASK */
	{0x00018, 0x401181c0}, /* VEDU_VCPI_MODE */
	{0x0003c, 0x00000013}, /* VEDU_VCPI_RC_ENABLE */
	{0x00048, 0x00000001}, /* VEDU_PPFD_ST_CFG */
	{0x0004c, 0x000c0fbd}, /* VEDU_VCPI_QPCFG */
	{0x00050, 0x0001280f}, /* VEDU_QPG_MAX_MIN_QP */
	{0x00058, 0x002e5582}, /* VEDU_QPG_ROW_TARGET_BITS */
	{0x0005c, 0x00000316}, /* VEDU_QPG_AVERAGE_LCU_BITS */
	{0x00060, 0x03030201}, /* VEDU_QPG_CU_QP_DELTA_THRESH_REG0 */
	{0x00064, 0x05050404}, /* VEDU_QPG_CU_QP_DELTA_THRESH_REG1 */
	{0x00068, 0x14140a0a}, /* VEDU_QPG_CU_QP_DELTA_THRESH_REG2 */
	{0x0006c, 0xffffffff}, /* VEDU_QPG_CU_QP_DELTA_THRESH_REG3 */
	{0x00070, 0x5555555a}, /* VEDU_QPG_DELTA_LEVEL */
	{0x00074, 0x00000008}, /* VEDU_QPG_MADI_SWITCH_THR */
	{0x00078, 0x20220080}, /* VEDU_QPG_CURR_SAD_EN */
	{0x0007c, 0x55555555}, /* VEDU_QPG_CURR_SAD_LEVEL */
	{0x00084, 0x05050303}, /* VEDU_QPG_CURR_SAD_THRESH1 */
	{0x00088, 0x0f080808}, /* VEDU_QPG_CURR_SAD_THRESH2 */
	{0x0008c, 0x19191414}, /* VEDU_QPG_CURR_SAD_THRESH3 */
	{0x00090, 0x02800080}, /* VEDU_LUMA_RC */
	{0x00094, 0x55555555}, /* VEDU_LUMA_LEVEL */
	{0x00098, 0x14140101}, /* VEDU_LUMA_THRESH0 */
	{0x0009c, 0x32322828}, /* VEDU_LUMA_THRESH1 */
	{0x000a0, 0xe6e6c8c8}, /* VEDU_LUMA_THRESH2 */
	{0x000a4, 0xffffffff}, /* VEDU_LUMA_THRESH3 */
	{0x000bc, 0x00300000}, /* VEDU_VCPI_BG_THR1 */
	{0x000f0, 0x0000071f}, /* VEDU_VCPI_OUTSTD */
	{0x000f4, 0x00001806}, /* VEDU_VCTRL_LCU_BASELINE */
	{0x000f8, 0x00015858}, /* VEDU_VCPI_SPMEM_CTRL_0 */
	{0x000fc, 0x55554505}, /* VEDU_VCPI_SPMEM_CTRL_1 */
	{0x00100, 0x00052a05}, /* VEDU_VCPI_SPMEM_CTRL_2 */
	{0x00104, 0x00000850}, /* VEDU_VCPI_TPMEM_CTRL_0 */
	{0x00108, 0x00004858}, /* VEDU_VCPI_TPMEM_CTRL_1 */
	{0x00200, 0x00100000}, /* VEDU_CURLD_GCFG */
	{0x0020c, 0x0000ff2f}, /* VEDU_VCPI_INTRA_INTER_CU_EN */
	{0x0021c, 0x001f0047}, /* VEDU_VCPI_SW_L0_SIZE */
	{0x00220, 0x001f0047}, /* VEDU_VCPI_SW_L1_SIZE */
	{0x00234, 0xffffffff}, /* VEDU_INTRA_CHNL4_ANG_0EN */
	{0x00238, 0x00000007}, /* VEDU_INTRA_CHNL4_ANG_1EN */
	{0x0023c, 0xffffffff}, /* VEDU_INTRA_CHNL8_ANG_0EN */
	{0x00240, 0x00000007}, /* VEDU_INTRA_CHNL8_ANG_1EN */
	{0x00244, 0xffffffff}, /* VEDU_INTRA_CHNL16_ANG_0EN */
	{0x00248, 0x00000007}, /* VEDU_INTRA_CHNL16_ANG_1EN */
	{0x0024c, 0xffffffff}, /* VEDU_INTRA_CHNL32_ANG_0EN */
	{0x00250, 0x00000007}, /* VEDU_INTRA_CHNL32_ANG_1EN */
	{0x00254, 0x00000020}, /* VEDU_PACK_CU_PARAMETER */
	{0x00258, 0x00000033}, /* VEDU_PACK_PCM_PARAMETER */
	{0x00290, 0x03c00040}, /* VEDU_VCPI_OSD_POS_4 */
	{0x00294, 0x03ac0040}, /* VEDU_VCPI_OSD_POS_5 */
	{0x00404, 0x04ff02cf}, /* VEDU_VCPI_PICSIZE_PIX */
	{0x00410, 0x00000003}, /* VEDU_VCPI_VLC_CONFIG */
	{0x00418, 0x00000000}, /* VEDU_PMV_TMV_EN */
	{0x0041c, 0x00000000}, /* VEDU_VCPI_TMV_LOAD */
	{0x00438, 0x26010200}, /* VEDU_CABAC_GLB_CFG */
	{0x00500, 0x000a0f00}, /* VEDU_QPG_LOWLUMA */
	{0x00504, 0x00003300}, /* VEDU_QPG_HEDGE */
	{0x00508, 0x00003300}, /* VEDU_QPG_HEDGE_MOVE */
	{0x0050c, 0x00022b00}, /* VEDU_QPG_SKIN */
	{0x00510, 0x00043300}, /* VEDU_QPG_INTRA_DET */
	{0x00518, 0x000000cc}, /* VEDU_QPG_CU32_DELTA */
	{0x0051c, 0x00001000}, /* VEDU_QPG_LAMBDA_MODE */
	{0x00520, 0x0005410a}, /* VEDU_QPG_QP_RESTRAIN */
	{0x00524, 0x0c080401}, /* VEDU_QPG_CU_MIN_SAD_THRESH_0 */
	{0x00528, 0x00100055}, /* VEDU_QPG_CU_MIN_SAD_REG */
	{0x0052c, 0x0000f335}, /* VEDU_QPG_FLAT_REGION */
	{0x00530, 0x00008080}, /* VEDU_QPG_RES_COEF */
	{0x00538, 0x0030a330}, /* VEDU_CHROMA_PROTECT */
	{0x00540, 0x50500505}, /* VEDU_PME_QPG_RC_THR1 */
	{0x00544, 0x000f0500}, /* VEDU_PME_LOW_LUMA_THR */
	{0x00548, 0x7d857d85}, /* VEDU_PME_CHROMA_FLAT */
	{0x0054c, 0x64280201}, /* VEDU_PME_LUMA_FLAT */
	{0x00550, 0x16b20040}, /* VEDU_PME_MADI_FLAT */
	{0x00554, 0x00000001}, /* VEDU_VLCST_DESCRIPTOR */
	{0x00558, 0x00000100}, /* VEDU_PPFD_ST_LEN0 */
	{0x00564, 0x000055ab}, /* VEDU_TQITQ_DEADZONE */
	{0x00568, 0x02020000}, /* VEDU_VCPI_PME_PARAM */
	{0x0056c, 0x00000003}, /* VEDU_VCPI_PIC_STRONG_EN */
	{0x00570, 0x00005e51}, /* VEDU_VCPI_PINTRA_THRESH0 */
	{0x00574, 0x00004c66}, /* VEDU_VCPI_PINTRA_THRESH1 */
	{0x00578, 0x00020080}, /* VEDU_VCPI_PINTRA_THRESH2 */
	{0x0057c, 0x00010400}, /* VEDU_VCPI_INTRA32_LOW_POWER */
	{0x00580, 0x00010200}, /* VEDU_VCPI_INTRA16_LOW_POWER */
	{0x00584, 0x00000100}, /* VEDU_VCPI_INTRA_REDUCE_RDO_NUM */
	{0x0058c, 0x00000808}, /* VEDU_PME_SKIP_LARGE_RES */
	{0x00590, 0x00000004}, /* VEDU_PME_SKIN_SAD_THR */
	{0x00594, 0x040b41b8}, /* VEDU_VCTRL_NM_ACOFFSET_DENOISE */
	{0x00598, 0x0aa3d933}, /* VEDU_VCTRL_NM_ENGTHR_DENOISE */
	{0x0059c, 0xbb238931}, /* VEDU_VCTRL_NM_TU8_DENOISE */
	{0x005a0, 0x040f41ff}, /* VEDU_VCTRL_SK_ACOFFSET_DENOISE */
	{0x005a4, 0x10a3d933}, /* VEDU_VCTRL_SK_ENGTHR_DENOISE */
	{0x005a8, 0xff218931}, /* VEDU_VCTRL_SK_TU8_DENOISE */
	{0x005ac, 0x040e41df}, /* VEDU_VCTRL_ST_ACOFFSET_DENOISE */
	{0x005b0, 0x0aa3d933}, /* VEDU_VCTRL_ST_ENGTHR_DENOISE */
	{0x005b4, 0xff218931}, /* VEDU_VCTRL_ST_TU8_DENOISE */
	{0x005b8, 0x041f41ff}, /* VEDU_VCTRL_SE_ACOFFSET_DENOISE */
	{0x005bc, 0x0aa3da36}, /* VEDU_VCTRL_SE_ENGTHR_DENOISE */
	{0x005c0, 0xff208931}, /* VEDU_VCTRL_SE_TU8_DENOISE */
	{0x005c4, 0x040f41ff}, /* VEDU_VCTRL_SELM_ACOFFSET_DENOISE */
	{0x005c8, 0x0aa3d933}, /* VEDU_VCTRL_SELM_ENGTHR_DENOISE */
	{0x005cc, 0xff218931}, /* VEDU_VCTRL_SELM_TU8_DENOISE */
	{0x005d0, 0x040f41ff}, /* VEDU_VCTRL_WS_ACOFFSET_DENOISE */
	{0x005d4, 0x0453d933}, /* VEDU_VCTRL_WS_ENGTHR_DENOISE */
	{0x005d8, 0xff228831}, /* VEDU_VCTRL_WS_TU8_DENOISE */
	{0x005dc, 0x040f41ff}, /* VEDU_VCTRL_SSSE_ACOFFSET_DENOISE */
	{0x005e0, 0x0aa3d933}, /* VEDU_VCTRL_SSSE_ENGTHR_DENOISE */
	{0x005e4, 0xff218831}, /* VEDU_VCTRL_SSSE_TU8_DENOISE */
	{0x00600, 0x00001122}, /* VEDU_VCTRL_INTRA_RDO_FACTOR_0 */
	{0x00604, 0x0000f222}, /* VEDU_VCTRL_INTRA_RDO_FACTOR_1 */
	{0x00608, 0x00001222}, /* VEDU_VCTRL_INTRA_RDO_FACTOR_2 */
	{0x00624, 0x00000f26}, /* VEDU_PME_NEW_COST */
	{0x00630, 0x00000174}, /* VEDU_PME_INTRABLK_DET */
	{0x00634, 0x04040202}, /* VEDU_PME_INTRABLK_DET_THR */
	{0x00638, 0x87a0647f}, /* VEDU_PME_SKIN_THR */
	{0x0063c, 0x00463c80}, /* VEDU_PME_STRONG_EDGE */
	{0x00640, 0x00020003}, /* VEDU_PME_LARGE_MOVE_THR */
	{0x00644, 0x003c0101}, /* VEDU_PME_INTER_STRONG_EDGE */
	{0x00648, 0x08030401}, /* VEDU_PME_CHROMA_STRONG_EDGE */
	{0x0064c, 0x00000404}, /* VEDU_CHROMA_SAD_THR */
	{0x00650, 0xe68c8764}, /* VEDU_CHROMA_FG_THR */
	{0x00654, 0x88788c74}, /* VEDU_CHROMA_BG_THR */
	{0x00658, 0x014a010c}, /* VEDU_CHROMA_SUM_FG_THR */
	{0x0065c, 0x01040064}, /* VEDU_CHROMA_SUM_BG_THR */
	{0x00660, 0x00f00010}, /* VEDU_CHROMA_FG_COUNT_THR */
	{0x00664, 0x00f00010}, /* VEDU_CHROMA_BG_COUNT_THR */
	{0x00668, 0x00000004}, /* VEDU_PME_MOVE_SCENE_THR */
	{0x0066c, 0x140f0a05}, /* VEDU_PME_NEW_MADI_TH */
	{0x00670, 0x0000005a}, /* VEDU_PME_NEW_LAMBDA */
	{0x00694, 0x0000000d}, /* VEDU_INTRA_BIT_WEIGHT */
	{0x00700, 0x00000012}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG00 */
	{0x00704, 0x00000016}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG01 */
	{0x00708, 0x0000001c}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG02 */
	{0x0070c, 0x00000024}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG03 */
	{0x00710, 0x0000002d}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG04 */
	{0x00714, 0x00000039}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG05 */
	{0x00718, 0x00000048}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG06 */
	{0x0071c, 0x0000005b}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG07 */
	{0x00720, 0x00000073}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG08 */
	{0x00724, 0x00000091}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG09 */
	{0x00728, 0x000000b7}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG10 */
	{0x0072c, 0x000000e7}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG11 */
	{0x00730, 0x00000123}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG12 */
	{0x00734, 0x0000016f}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG13 */
	{0x00738, 0x000001cf}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG14 */
	{0x0073c, 0x00000247}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG15 */
	{0x00740, 0x000002df}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG16 */
	{0x00744, 0x0000039e}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG17 */
	{0x00748, 0x0000048f}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG18 */
	{0x0074c, 0x000005be}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG19 */
	{0x00750, 0x0000073d}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG20 */
	{0x00754, 0x0000091e}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG21 */
	{0x00758, 0x00000b7d}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG22 */
	{0x0075c, 0x00000e7a}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG23 */
	{0x00760, 0x0000123d}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG24 */
	{0x00764, 0x000016fb}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG25 */
	{0x00768, 0x00001cf4}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG26 */
	{0x0076c, 0x0000247a}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG27 */
	{0x00770, 0x00002df6}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG28 */
	{0x00774, 0x000039e8}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG29 */
	{0x00778, 0x000048f5}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG30 */
	{0x0077c, 0x00005bec}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG31 */
	{0x00780, 0x000073d1}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG32 */
	{0x00784, 0x000091eb}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG33 */
	{0x00788, 0x0000b7d9}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG34 */
	{0x0078c, 0x0000e7a2}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG35 */
	{0x00790, 0x000123d7}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG36 */
	{0x00794, 0x00016fb2}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG37 */
	{0x00798, 0x0001cf44}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG38 */
	{0x0079c, 0x0001ffff}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG39 */
	{0x007a0, 0x000000c1}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG40 */
	{0x007a4, 0x000000d8}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG41 */
	{0x007a8, 0x000000f3}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG42 */
	{0x007ac, 0x00000111}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG43 */
	{0x007b0, 0x00000132}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG44 */
	{0x007b4, 0x00000158}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG45 */
	{0x007b8, 0x00000182}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG46 */
	{0x007bc, 0x000001b1}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG47 */
	{0x007c0, 0x000001e7}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG48 */
	{0x007c4, 0x00000222}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG49 */
	{0x007c8, 0x00000265}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG50 */
	{0x007cc, 0x000002b0}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG51 */
	{0x007d0, 0x00000305}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG52 */
	{0x007d4, 0x00000363}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG53 */
	{0x007d8, 0x000003ce}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG54 */
	{0x007dc, 0x00000445}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG55 */
	{0x007e0, 0x000004cb}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG56 */
	{0x007e4, 0x00000561}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG57 */
	{0x007e8, 0x0000060a}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG58 */
	{0x007ec, 0x000006c7}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG59 */
	{0x007f0, 0x0000079c}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG60 */
	{0x007f4, 0x0000088a}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG61 */
	{0x007f8, 0x00000996}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG62 */
	{0x007fc, 0x00000ac3}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG63 */
	{0x00800, 0x00000c14}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG64 */
	{0x00804, 0x00000d8f}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG65 */
	{0x00808, 0x00000f38}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG66 */
	{0x0080c, 0x00001115}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG67 */
	{0x00810, 0x0000132c}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG68 */
	{0x00814, 0x00001586}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG69 */
	{0x00818, 0x00001828}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG70 */
	{0x0081c, 0x00001b1e}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG71 */
	{0x00820, 0x00001e70}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG72 */
	{0x00824, 0x0000222a}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG73 */
	{0x00828, 0x00002659}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG74 */
	{0x0082c, 0x00002b0c}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG75 */
	{0x00830, 0x00003051}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG76 */
	{0x00834, 0x0000363c}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG77 */
	{0x00838, 0x00003ce0}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG78 */
	{0x0083c, 0x00004455}, /* VEDU_QPG_QP_LAMBDA_CTRL_REG79 */
	{0x00844, 0x0040002f}, /* VEDU_MRG_FORCE_ZERO_EN */
	{0x0084c, 0x00000006}, /* VEDU_VCPI_LOW_POWER */
	{0x00850, 0x00000002}, /* VEDU_IME_INTER_MODE */
	{0x00854, 0x00000010}, /* VEDU_VCPI_PRE_JUDGE_EXT_EN */
	{0x00884, 0x00100010}, /* VEDU_PME_WINDOW_SIZE0_L0 */
	{0x00888, 0x00100010}, /* VEDU_PME_WINDOW_SIZE0_L1 */
	{0x0088c, 0x0000001e}, /* VEDU_PME_SKIP_PRE */
	{0x00890, 0x00c80101}, /* VEDU_PME_PBLK_PRE1 */
	{0x00894, 0x006401f4}, /* VEDU_VCPI_PRE_JUDGE_COST_THR */
	{0x00898, 0x05050f0f}, /* VEDU_VCPI_IBLK_PRE_MV_THR */
	{0x0089c, 0x020002ff}, /* VEDU_PME_IBLK_COST_THR */
	{0x008a0, 0x00301004}, /* VEDU_PME_TR_WEIGHTX */
	{0x008a4, 0x000c0804}, /* VEDU_PME_TR_WEIGHTY */
	{0x008a8, 0x00000246}, /* VEDU_PME_SR_WEIGHT */
	{0x008ac, 0x0000140a}, /* VEDU_PME_INTRA_LOWPOW */
	{0x008b0, 0x0000040a}, /* VEDU_IME_FME_LPOW_THR */
	{0x008b4, 0x00050314}, /* VEDU_PME_SKIP_FLAG */
	{0x008bc, 0x0000000a}, /* VEDU_PME_PBLK_PRE2 */
	{0x008c0, 0x010e0070}, /* VEDU_IME_LAYER3TO2_THR */
	{0x008c4, 0x00000100}, /* VEDU_IME_LAYER3TO2_THR1 */
	{0x008c8, 0x00000500}, /* VEDU_IME_LAYER3TO1_THR */
	{0x008cc, 0x10000bb8}, /* VEDU_IME_LAYER3TO1_THR1 */
	{0x008d0, 0x00000001}, /* VEDU_FME_PU64_LWP */
	{0x008d4, 0x00000082}, /* VEDU_MRG_FORCE_SKIP_EN */
	{0x008d8, 0x00001110}, /* VEDU_INTRA_CFG */
	{0x008dc, 0x4d634b53}, /* VEDU_INTRA_LOW_POW */
	{0x00b94, 0x000000c0}, /* VEDU_VCPI_PMEST_STRIDE */
	{0x00b98, 0x000000c0}, /* VEDU_VCPI_PMELD_STRIDE */
};

/* ------------------------------------------------------------------ power */

/*
 * The vendor driver programs the VENC QoS/bandwidth registers at power on
 * (VENC_QOS_CFG): mode from the DT's venc_qos_mode, then bandwidth,
 * saturation and extended control.  Without them the VEDU's AXI traffic can
 * be left without bus credits.
 */
#define VENC_QOS_BASE		0xE8940000
#define VENC_QOS_MODE		0x0c
#define VENC_QOS_BANDWIDTH	0x10
#define VENC_QOS_SATURATION	0x14
#define VENC_QOS_EXTCONTROL	0x18

static void hivenc_config_qos(struct hivenc_dev *venc)
{
	void __iomem *qos;

	if (!qos_cfg)
		return;

	qos = ioremap(VENC_QOS_BASE, 0x20);
	if (!qos) {
		dev_warn(venc->dev, "cannot map the VENC QoS registers\n");
		return;
	}
	writel(venc->qos_mode, qos + VENC_QOS_MODE);
	writel(0x1000, qos + VENC_QOS_BANDWIDTH);
	writel(0x20, qos + VENC_QOS_SATURATION);
	writel(0x1, qos + VENC_QOS_EXTCONTROL);
	iounmap(qos);

	dev_info(venc->dev, "VENC QoS mode %u programmed\n", venc->qos_mode);
}

static int hivenc_power_on(struct hivenc_dev *venc)
{
	unsigned int level = min(clk_level, 3U);
	int ret;

	if (core_sel && venc->regs1)
		venc->regs = venc->regs1;
	else
		venc->regs = venc->regs0;

	ret = regulator_enable(venc->media_supply);
	if (ret)
		return ret;

	ret = clk_prepare_enable(venc->clk);
	if (ret)
		goto err_media;

	ret = clk_set_rate(venc->clk, venc->clk_rate[3]);
	if (ret)
		goto err_clk;

	ret = regulator_enable(venc->venc_supply);
	if (ret)
		goto err_clk;

	if (venc->crg) {
		u32 iso_en = readl(venc->crg + VENC_CRG_ISOEN);
		u32 iso_stat = readl(venc->crg + VENC_CRG_ISOSTAT);
		u32 pwren = readl(venc->crg + VENC_CRG_PERPWREN);
		u32 pwstat = readl(venc->crg + VENC_CRG_PERPWRSTAT);

		dev_dbg(venc->dev,
			"CRG before: PERPWREN %#x PERPWRSTAT %#x ISOEN %#x ISOSTAT %#x ACK %#x STAT2 %#x\n",
			pwren, pwstat, iso_en, iso_stat,
			readl(venc->crg + VENC_CRG_PERPWRACK),
			readl(venc->crg + VENC_CRG_PERI_STAT2));
		dev_dbg(venc->dev,
			"CRG PERRSTSTAT0..5: %#x %#x %#x %#x %#x %#x\n",
			readl(venc->crg + 0x68), readl(venc->crg + 0x74),
			readl(venc->crg + 0x80), readl(venc->crg + 0x8c),
			readl(venc->crg + 0x98), readl(venc->crg + 0xa4));
		if (venc->m2crg) {
			u32 off, val;

			for (off = 0; off <= 0x9c; off += 4) {
				val = readl(venc->m2crg + off);
				if (val)
					dev_dbg(venc->dev, "media2 CRG %#04x = %#x\n",
						off, val);
			}
		}
		if (crg_reset) {
			dev_info(venc->dev, "CRG reset: PERPWRDIS/PERPWREN/ISODIS\n");
			writel(VENC_CRG_PWR_BIT, venc->crg + VENC_CRG_PERPWRDIS);
			usleep_range(1000, 2000);
			writel(VENC_CRG_PWR_BIT, venc->crg + VENC_CRG_PERPWREN);
			writel(VENC_CRG_PWR_BIT, venc->crg + VENC_CRG_ISODIS);
			usleep_range(1000, 2000);
			dev_info(venc->dev,
				 "CRG reset done: PERPWRSTAT %#x ACK %#x ISOSTAT %#x\n",
				 readl(venc->crg + VENC_CRG_PERPWRSTAT),
				 readl(venc->crg + VENC_CRG_PERPWRACK),
				 readl(venc->crg + VENC_CRG_ISOSTAT));
		}
		if (crg_fix) {
			writel(readl(venc->crg + VENC_CRG_PERPWREN) |
			       VENC_CRG_PWR_BIT,
			       venc->crg + VENC_CRG_PERPWREN);
			writel(readl(venc->crg + VENC_CRG_ISODIS) |
			       VENC_CRG_PWR_BIT,
			       venc->crg + VENC_CRG_ISODIS);
			usleep_range(1000, 2000);
			dev_info(venc->dev,
				 "CRG after: PERPWREN %#x PERPWRSTAT %#x ISOEN %#x ISOSTAT %#x\n",
				 readl(venc->crg + VENC_CRG_PERPWREN),
				 readl(venc->crg + VENC_CRG_PERPWRSTAT),
				 readl(venc->crg + VENC_CRG_ISOEN),
				 readl(venc->crg + VENC_CRG_ISOSTAT));
		}
	}

	if (venc->venc1_supply && regulator_enable(venc->venc1_supply))
		dev_warn(venc->dev, "failed to enable venc1_supply\n");
	if (venc->clk1) {
		clk_prepare_enable(venc->clk1);
		if (level != 3)
			clk_set_rate(venc->clk1, venc->clk_rate[level]);
	}
	/*
	 * The DVFS clocks above only cover the mux/divider; the real core gate
	 * (CRG 0xf0 bit 9) and the media AXI/APB gates are separate clocks.
	 * Without them the VEDU register file answers but the pipeline never runs.
	 */
	clk_prepare_enable(venc->clk_gate);
	clk_prepare_enable(venc->aclk);
	clk_prepare_enable(venc->pclk);
	clk_prepare_enable(venc->clkfreq);
	if (venc->clk_atdiv) {
		int ar = clk_prepare_enable(venc->clk_atdiv);

		dev_dbg(venc->dev, "clk_atdiv_venc enable %d rate %lu\n",
			ar, clk_get_rate(venc->clk_atdiv));
	}

	if (level != 3) {
		ret = clk_set_rate(venc->clk, venc->clk_rate[level]);
		if (ret)
			dev_warn(venc->dev, "clock rate %u failed: %d\n",
				 venc->clk_rate[level], ret);
	}
	dev_dbg(venc->dev, "clocks: venc %lu freq %lu atdiv %lu\n",
		clk_get_rate(venc->clk),
		venc->clkfreq ? clk_get_rate(venc->clkfreq) : 0,
		venc->clk_atdiv ? clk_get_rate(venc->clk_atdiv) : 0);

	venc->powered = true;
	if (smmu_bypass)
		hivenc_mmu_hw_setup_bypass(venc);
	else
		hivenc_mmu_hw_setup(venc);
	hivenc_config_qos(venc);

	/* Clear and unmask interrupts; ensure bus idle request is deasserted */
	vedu_write(venc, VEDU_REG_VEDU_BUS_IDLE_REQ, 0);
	vedu_write(venc, VEDU_VCPI_INTCLR, ~0U);
	vedu_write(venc, VEDU_VCPI_INTMASK,
		   RAWINT_VE_EOP | RAWINT_VEDU_SLC_END | RAWINT_VE_BUFFULL |
		   RAWINT_VEDU_TIMEOUT);

	/* is the block really clocked and decoding our writes? */
	vedu_write(venc, VEDU_REG_VEDU_VCPI_FRAMENO, 0x12345678);
	ret = vedu_read(venc, VEDU_REG_VEDU_VCPI_FRAMENO);
	dev_dbg(venc->dev, "VEDU bus idle flag %#x (idle_req=0)\n",
		vedu_read(venc, VEDU_REG_FUNC_VCPI_BUS_IDLE_FLAG));

	dev_dbg(venc->dev,
		"VEDU probe: frameno %#x clk %lu Hz gate %s aclk %s pclk %s freq %s\n",
		ret, clk_get_rate(venc->clk),
		venc->clk_gate ? "on" : "none", venc->aclk ? "on" : "none",
		venc->pclk ? "on" : "none", venc->clkfreq ? "on" : "none");
	return 0;

err_clk:
	clk_disable_unprepare(venc->clk);
err_media:
	regulator_disable(venc->media_supply);
	return ret;
}

static void hivenc_power_off(struct hivenc_dev *venc)
{
	if (!venc->powered)
		return;
	venc->powered = false;
	vedu_write(venc, VEDU_REG_VEDU_BUS_IDLE_REQ, 1);
	udelay(10);
	vedu_write(venc, VEDU_VCPI_INTMASK, 0);
	if (venc->clk_atdiv)
		clk_disable_unprepare(venc->clk_atdiv);
	clk_disable_unprepare(venc->clkfreq);
	clk_disable_unprepare(venc->pclk);
	clk_disable_unprepare(venc->aclk);
	clk_disable_unprepare(venc->clk_gate);
	regulator_disable(venc->venc_supply);
	clk_set_rate(venc->clk, venc->clk_rate[3]);
	clk_disable_unprepare(venc->clk);
	regulator_disable(venc->media_supply);
	hivenc_mmu_powered_off(venc);
}

/* ------------------------------------------------------------------ watchdog */

static void hivenc_scan_regs(struct hivenc_dev *venc, const char *tag)
{
	u32 off, val;
	int found = 0;

	if (!scan_status)
		return;

	for (off = 0x0a00; off < 0x0c00 && found < 48; off += 4) {
		val = vedu_read(venc, off);
		if (val) {
			dev_info(venc->dev, "scan[%s] %#06x = %#x\n", tag, off, val);
			found++;
		}
	}
	for (off = 0x3000; off < 0x3800 && found < 64; off += 4) {
		val = vedu_read(venc, off);
		if (val) {
			dev_info(venc->dev, "scan[%s] %#06x = %#x\n", tag, off, val);
			found++;
		}
	}
	dev_info(venc->dev, "scan[%s] total_nz=%d smmu_scr=%#x smmu_int=%#x mstr00=%#x mstr40=%#x mstr44=%#x\n",
		 tag, found,
		 vedu_read(venc, SMMU_SCR),
		 vedu_read(venc, SMMU_INTSTAT_NS),
		 vedu_read(venc, SMMU_MSTR_GLB_BYPASS),
		 vedu_read(venc, SMMU_MSTR_DEBUG(0x40)),
		 vedu_read(venc, SMMU_MSTR_DEBUG(0x44)));
}

static void hivenc_watchdog_func(struct work_struct *work)
{
	struct hivenc_dev *venc = container_of(to_delayed_work(work),
					       struct hivenc_dev, watchdog_work);
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	struct hivenc_ctx *ctx;

	mutex_lock(&venc->hw_lock);
	ctx = v4l2_m2m_get_curr_priv(venc->m2m_dev);
	if (!ctx) {
		mutex_unlock(&venc->hw_lock);
		return;
	}

	dev_err(venc->dev,
		"encoding timeout! mode=%#x picsize=%#x src=%#x/%#x start=%#x rawint=%#x intstat=%#x timer=%#x busy=%#x strm=%u smmu=%#x rd=%#x wr=%#x\n",
		vedu_read(venc, VEDU_REG_VEDU_VCPI_MODE),
		vedu_read(venc, VEDU_REG_VEDU_VCPI_PICSIZE_PIX),
		vedu_read(venc, VEDU_REG_VEDU_VCPI_SRC_YADDR_L),
		vedu_read(venc, VEDU_REG_VEDU_VCPI_SRC_YADDR_H),
		vedu_read(venc, VEDU_REG_VEDU_VCPI_START),
		vedu_read(venc, VEDU_REG_FUNC_VCPI_RAWINT),
		vedu_read(venc, VEDU_REG_FUNC_VCPI_INTSTAT),
		vedu_read(venc, VEDU_REG_FUNC_VCPI_VEDU_TIMER),
		vedu_read(venc, VEDU_REG_FUNC_VCPI_BUS_IDLE_FLAG),
		vedu_read(venc, VEDU_REG_FUNC_VLC_PIC_STRMSIZE),
		vedu_read(venc, SMMU_INTSTAT_NS),
		vedu_read(venc, SMMU_ERR_RDADDR_NS),
		vedu_read(venc, SMMU_ERR_WRADDR_NS));
	hivenc_scan_regs(venc, "wdt");

	/* Abort job */
	src_buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (src_buf)
		v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
	if (dst_buf)
		v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);

	vedu_write(venc, VEDU_VCPI_INTCLR, ~0U);
	v4l2_m2m_job_finish(venc->m2m_dev, ctx->fh.m2m_ctx);
	mutex_unlock(&venc->hw_lock);
	pm_runtime_put_autosuspend(venc->dev);
}

/* ------------------------------------------------------------------ irq */

/* the SMMU latches its own fault interrupt and must be cleared separately */
static void hivenc_smmu_clear_fault(struct hivenc_dev *venc)
{
	u32 st = vedu_read(venc, SMMU_INTSTAT_NS);

	if (st)
		vedu_write(venc, SMMU_INTCLR_NS, st);
	vedu_write(venc, SMMU_MSTR_DEBUG(0x4c), 0x1f);
}

static irqreturn_t hivenc_irq(int irq, void *priv)
{
	struct hivenc_dev *venc = priv;
	u32 st, raw, smmu, mst, sid, addr, wsid, waddr;

	/* the vendor ISR reads FUNC_VCPI_INTSTAT, RAWINT is only for the info */
	st = vedu_read(venc, VEDU_REG_FUNC_VCPI_INTSTAT);
	raw = vedu_read(venc, VEDU_REG_FUNC_VCPI_RAWINT);
	smmu = vedu_read(venc, SMMU_INTSTAT_NS);
	mst = vedu_read(venc, SMMU_MSTR_DEBUG(0x40));
	if (!st && !raw && !smmu && !mst) {
		if (!venc->irq_scanned) {
			venc->irq_scanned = true;
			hivenc_scan_regs(venc, "irq-unlatched");
		}
		dev_info_ratelimited(venc->dev,
			"irq: nothing latched (intstat %#x raw %#x smmu %#x mstr44 %#x)\n",
			st, raw, smmu, vedu_read(venc, SMMU_MSTR_DEBUG(0x44)));
		return IRQ_NONE;
	}

	sid = vedu_read(venc, SMMU_MSTR_DEBUG(0x50));
	addr = vedu_read(venc, SMMU_MSTR_DEBUG(0x54));
	wsid = vedu_read(venc, SMMU_MSTR_DEBUG(0x58));
	waddr = vedu_read(venc, SMMU_MSTR_DEBUG(0x5c));
	dev_dbg(venc->dev,
		"irq: intstat %#x raw %#x smmu %#x/%#x mstr %#x sid %#x addr %#x w %#x/%#x\n",
		st, raw, smmu, vedu_read(venc, SMMU_ERR_RDADDR_NS), mst,
		sid, addr, wsid, waddr);

	vedu_write(venc, VEDU_VCPI_INTCLR, st ? st : 0xffffffff);
	hivenc_smmu_clear_fault(venc);

	if (!st) {
		if (!venc->irq_scanned) {
			venc->irq_scanned = true;
			hivenc_scan_regs(venc, "irq-no-st");
		}
		return IRQ_HANDLED;
	}

	venc->hw_status = st;
	return IRQ_WAKE_THREAD;
}

static irqreturn_t hivenc_irq_thread(int irq, void *priv)
{
	struct hivenc_dev *venc = priv;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	struct hivenc_ctx *ctx;
	u32 bytes_encoded = 0;
	bool is_idr;

	cancel_delayed_work(&venc->watchdog_work);

	mutex_lock(&venc->hw_lock);
	ctx = v4l2_m2m_get_curr_priv(venc->m2m_dev);
	if (!ctx) {
		mutex_unlock(&venc->hw_lock);
		pm_runtime_put_autosuspend(venc->dev);
		return IRQ_HANDLED;
	}

	src_buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (!src_buf || !dst_buf) {
		mutex_unlock(&venc->hw_lock);
		pm_runtime_put_autosuspend(venc->dev);
		return IRQ_HANDLED;
	}

	if (venc->hw_status & RAWINT_VE_EOP) {
		u8 *dst_vaddr = vb2_plane_vaddr(&dst_buf->vb2_buf, 0);
		size_t hdr_len = 0;

		bytes_encoded = vedu_read(venc,
			ctx->proto == HIVENC_PROTO_HEVC ?
			VEDU_REG_FUNC_CABAC_PIC_STRMSIZE :
			VEDU_REG_FUNC_VLC_PIC_STRMSIZE);
		venc->encoded_bytes = bytes_encoded;
		dev_dbg(venc->dev, "EOP! strm=%u bytes timer=%#x\n",
			bytes_encoded, vedu_read(venc, VEDU_REG_FUNC_VCPI_VEDU_TIMER));

		is_idr = (ctx->frame_count == 0) || ctx->force_key_frame ||
			 ((ctx->gop_size > 0) && (ctx->frame_count % ctx->gop_size == 0));

		/*
		 * Sync DMA buffer for CPU before memmove(): vb2_dma_sg only
		 * invalidates CPU caches inside vb2_buffer_done(), so reading
		 * dst_vaddr before syncing returns stale cache lines on ARM64!
		 */
		if (dst_vaddr && bytes_encoded + 64 <= dst_buf->vb2_buf.planes[0].length) {
			struct sg_table *dst_sgt = vb2_dma_sg_plane_desc(&dst_buf->vb2_buf, 0);

			if (dst_sgt)
				dma_sync_sgtable_for_cpu(venc->dev, dst_sgt, DMA_FROM_DEVICE);

			if (is_idr) {
				size_t max_hdr_space = 512;
				u8 hdr_tmp[512];

				if (ctx->proto == HIVENC_PROTO_H264)
					hdr_len = hivenc_h264_write_headers(ctx, hdr_tmp, max_hdr_space);
				else
					hdr_len = hivenc_hevc_write_headers(ctx, hdr_tmp, max_hdr_space);

				if (hdr_len > 0 && bytes_encoded + hdr_len <= dst_buf->vb2_buf.planes[0].length) {
					memmove(dst_vaddr + hdr_len, dst_vaddr + 64, bytes_encoded);
					memcpy(dst_vaddr, hdr_tmp, hdr_len);
					bytes_encoded += hdr_len;
				} else {
					memmove(dst_vaddr, dst_vaddr + 64, bytes_encoded);
				}
			} else {
				memmove(dst_vaddr, dst_vaddr + 64, bytes_encoded);
			}
		}

		vb2_set_plane_payload(&dst_buf->vb2_buf, 0, bytes_encoded);
		dst_buf->vb2_buf.timestamp = src_buf->vb2_buf.timestamp;
		dst_buf->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
				    V4L2_BUF_FLAG_BFRAME);

		if (is_idr) {
			dst_buf->flags |= V4L2_BUF_FLAG_KEYFRAME;
			ctx->force_key_frame = false;
		} else {
			dst_buf->flags |= V4L2_BUF_FLAG_PFRAME;
		}

		/* Dynamic rate control: steer rc_qp smoothly toward bitrate / fps */
		if (ctx->rc_mode != V4L2_MPEG_VIDEO_BITRATE_MODE_CQ &&
		    ctx->bitrate > 0 && ctx->fps_den > 0) {
			u64 target = div_u64((u64)ctx->bitrate * ctx->fps_num,
					     8ULL * ctx->fps_den);
			u64 ref_target = is_idr ? (target * 5 / 2) : target;

			if (ref_target < 512)
				ref_target = 512;
			if (bytes_encoded > ref_target * 2)
				ctx->rc_qp = min_t(u32, ctx->rc_qp + 3, 48);
			else if (bytes_encoded > ref_target * 5 / 4)
				ctx->rc_qp = min_t(u32, ctx->rc_qp + 1, 48);
			else if (bytes_encoded * 2 < ref_target)
				ctx->rc_qp = max_t(u32, ctx->rc_qp > 2 ? ctx->rc_qp - 2 : 12, 12);
			else if (bytes_encoded * 5 < ref_target * 4)
				ctx->rc_qp = max_t(u32, ctx->rc_qp > 1 ? ctx->rc_qp - 1 : 12, 12);
		}

		/* Swap reconstructed buffer */
		ctx->cur_rec_idx ^= 1;
		ctx->has_ref = true;
		ctx->frame_count++;
		ctx->gop_frame_num = is_idr ? 1 : ((ctx->gop_frame_num + 1) & 0xff);

		if (ctx->fh.m2m_ctx->is_draining &&
		    v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) == 0) {
			static const struct v4l2_event eos_ev = {
				.type = V4L2_EVENT_EOS,
			};

			dst_buf->flags |= V4L2_BUF_FLAG_LAST;
			v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
			v4l2_event_queue_fh(&ctx->fh, &eos_ev);
		}

		v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_DONE);
		v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_DONE);
	} else {
		dev_err(venc->dev, "encode error interrupt status=%#x\n", venc->hw_status);
		v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
		v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
	}

	v4l2_m2m_job_finish(venc->m2m_dev, ctx->fh.m2m_ctx);
	mutex_unlock(&venc->hw_lock);
	pm_runtime_put_autosuspend(venc->dev);

	return IRQ_HANDLED;
}

/* ------------------------------------------------------------------ m2m */

static inline void hivenc_write64(struct hivenc_dev *venc, u32 off_l, u64 val)
{
	vedu_write(venc, off_l, lower_32_bits(val));
	vedu_write(venc, off_l + 4, upper_32_bits(val));
}

/* MODE: protocol in bits 3:2, frame type 11:10, idr 16, entropy 12 */
static u32 hivenc_vcpu_mode(struct hivenc_ctx *ctx, bool is_idr)
{
	u32 v = (1u << 2);		/* VEDU_H264 */
	u32 ft = is_idr ? 0 : 1;	/* I / P */

	if (ctx->proto == HIVENC_PROTO_HEVC)
		v = 0;			/* VEDU_H265 */
	v |= BIT(4);			/* register config mode (not cmdlist) */
	v |= BIT(5);			/* slice interrupt enable */
	v |= BIT(28);			/* vedu timer enable */
	v |= (ft & 3) << 10;
	if (is_idr)
		v |= BIT(16);
	if (ctx->proto == HIVENC_PROTO_HEVC)
		v |= BIT(6) | BIT(7);	/* sao luma/chroma */
	return v;
}

static void hivenc_device_run(void *priv)
{
	struct hivenc_ctx *ctx = priv;
	struct hivenc_dev *venc = ctx->dev;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	struct hivenc_src_buffer *sbuf;
	struct hivenc_dst_buffer *dbuf;
	u32 width = ctx->out_q.width;
	u32 height = ctx->out_q.height;
	u32 y_stride = ctx->out_q.bytesperline;
	u32 c_stride = (ctx->out_q.fourcc == V4L2_PIX_FMT_YUV420) ?
		       (y_stride / 2) : y_stride;
	u32 rec_stride = ALIGN(width, 64);
	u32 rec_h = ALIGN(height, 64);
	u32 rec_size = rec_stride * rec_h * 3 / 2;
	u32 pme_stride = ALIGN(ALIGN(width, 64) / 4, 64);
	u32 pme_size = ALIGN(pme_stride * (rec_h / 4), PAGE_SIZE);
	u32 pmei_size = ALIGN(max_t(u32, 128 * 1024,
				    (rec_stride / 64) * (rec_h / 64) * 128),
			      PAGE_SIZE);
	u32 work_size = 2 * pme_size + 2 * pmei_size + 512 * 1024 + 512 * 1024 + 256 * 1024;
	u32 strfmt = 0;
	u64 src_y_iova, src_c_iova, src_v_iova = 0, strm_iova;
	u64 rec_y_iova, rec_c_iova;
	u64 ref_y_iova = 0, ref_c_iova = 0;
	bool is_idr;
	int ret, rec_idx, ref_idx, i;

	mutex_lock(&venc->hw_lock);

	src_buf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!src_buf || !dst_buf) {
		mutex_unlock(&venc->hw_lock);
		return;
	}
	sbuf = vb2_to_hivenc_src(&src_buf->vb2_buf);
	dbuf = vb2_to_hivenc_dst(&dst_buf->vb2_buf);

	ret = pm_runtime_resume_and_get(venc->dev);
	if (ret < 0) {
		v4l2_m2m_job_finish(venc->m2m_dev, ctx->fh.m2m_ctx);
		mutex_unlock(&venc->hw_lock);
		return;
	}

	if (power_cycle && !ctx->power_cycled) {
		dev_info(venc->dev, "power-cycling the VEDU core before the first frame\n");
		hivenc_power_off(venc);
		hivenc_power_on(venc);
		ctx->power_cycled = true;
	}

	if (skip_regs) {
		dev_warn(venc->dev, "skip_regs: powered on and SMMU programmed only\n");
		schedule_delayed_work(&venc->watchdog_work, msecs_to_jiffies(500));
		mutex_unlock(&venc->hw_lock);
		return;
	}

	rec_idx = ctx->cur_rec_idx;
	ref_idx = rec_idx ^ 1;
	if (!ctx->rec_buf[0].vaddr || ctx->rec_buf[0].size < rec_size ||
	    ctx->work_buf.size < work_size) {
		hivenc_aux_free(venc, &ctx->work_buf);
		hivenc_aux_free(venc, &ctx->ptr_buf);
		hivenc_aux_free(venc, &ctx->rec_buf[1]);
		hivenc_aux_free(venc, &ctx->rec_buf[0]);

		ret = hivenc_aux_alloc(venc, &ctx->rec_buf[0], rec_size);
		if (ret)
			goto err_pm;
		ret = hivenc_aux_alloc(venc, &ctx->rec_buf[1], rec_size);
		if (ret) {
			hivenc_aux_free(venc, &ctx->rec_buf[0]);
			goto err_pm;
		}
		ret = hivenc_aux_alloc(venc, &ctx->ptr_buf, PAGE_SIZE);
		if (ret) {
			hivenc_aux_free(venc, &ctx->rec_buf[1]);
			hivenc_aux_free(venc, &ctx->rec_buf[0]);
			goto err_pm;
		}
		/* Dedicated non-overlapping work pool (PME/NBI/PMEINFO/QPG/etc.) */
		ret = hivenc_aux_alloc(venc, &ctx->work_buf, work_size);
		if (ret) {
			hivenc_aux_free(venc, &ctx->ptr_buf);
			hivenc_aux_free(venc, &ctx->rec_buf[1]);
			hivenc_aux_free(venc, &ctx->rec_buf[0]);
			goto err_pm;
		}
		memset(ctx->work_buf.vaddr, 0, ctx->work_buf.size);
	}
	memset(ctx->ptr_buf.vaddr, 0, 128);

	if (ctx->out_q.fourcc == V4L2_PIX_FMT_NV21)
		strfmt = 1u << 10;	/* YUV420 semi-planar VU (package_sel=1) */
	else if (ctx->out_q.fourcc == V4L2_PIX_FMT_YUV420)
		strfmt = 3u << 6;	/* YUV420 planar I420 (str_fmt=3) */

	if (smmu_bypass) {
		src_y_iova = ctx->rec_buf[0].dma;
		src_c_iova = src_y_iova + y_stride * height;
		src_v_iova = src_c_iova + (y_stride / 2) * (height / 2);
		rec_y_iova = ctx->rec_buf[1].dma;
		rec_c_iova = rec_y_iova + rec_stride * rec_h;
		strm_iova = ctx->rec_buf[1].dma;
	} else {
		src_y_iova = sbuf->map.iova;
		src_c_iova = src_y_iova + y_stride * height;
		src_v_iova = src_c_iova + (y_stride / 2) * (height / 2);
		strm_iova = dbuf->map.iova;

		rec_y_iova = ctx->rec_buf[rec_idx].map.iova;
		rec_c_iova = rec_y_iova + rec_stride * rec_h;

		if (ctx->has_ref) {
			ref_y_iova = ctx->rec_buf[ref_idx].map.iova;
			ref_c_iova = ref_y_iova + rec_stride * rec_h;
		}
	}
	venc->irq_scanned = false;

	is_idr = (ctx->frame_count == 0) || ctx->force_key_frame ||
		 ((ctx->gop_size > 0) && (ctx->frame_count % ctx->gop_size == 0));

	/* real VEDU V500 offsets, see hisi_venc_regs.h */
	vedu_write(venc, VEDU_REG_VEDU_VCPI_INTMASK, 0xcf);
	vedu_write(venc, VEDU_REG_VEDU_VCPI_FRAMENO, ctx->frame_count);
	vedu_write(venc, VEDU_REG_VEDU_VCPI_MODE, hivenc_vcpu_mode(ctx, is_idr));
	vedu_write(venc, VEDU_REG_VEDU_VCPI_PICSIZE_PIX,
		   ((width - 1) & 0xffff) | (((height - 1) & 0xffff) << 16));

	hivenc_write64(venc, VEDU_REG_VEDU_VCPI_SRC_YADDR_L, src_y_iova);
	hivenc_write64(venc, VEDU_REG_VEDU_VCPI_SRC_CADDR_L, src_c_iova);
	hivenc_write64(venc, VEDU_REG_VEDU_VCPI_SRC_VADDR_L, src_v_iova);
	/* STRIDE: chroma stride in the low half, luma stride in the high half */
	vedu_write(venc, VEDU_REG_VEDU_VCPI_STRIDE,
		   (c_stride & 0xffff) | ((y_stride & 0xffff) << 16));

	hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REC_YADDR_L, rec_y_iova);
	hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REC_CADDR_L, rec_c_iova);
	/* no HFBC: point the rec headers at the rec buffer for now */
	hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REC_YH_ADDR_L, rec_y_iova);
	hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REC_CH_ADDR_L, rec_c_iova);
	vedu_write(venc, VEDU_REG_VEDU_VCPI_REC_STRIDE,
		   (rec_stride & 0xffff) | ((rec_stride & 0xffff) << 16));

	if (!is_idr && ctx->has_ref) {
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REFY_L0_ADDR_L, ref_y_iova);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REFC_L0_ADDR_L, ref_c_iova);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_REF_L0_STRIDE,
			   (rec_stride & 0xffff) | ((rec_stride & 0xffff) << 16));
		vedu_write(venc, VEDU_REG_VEDU_VCPI_REF_FLAG, 1);
	} else {
		vedu_write(venc, VEDU_REG_VEDU_VCPI_REF_FLAG, 0);
	}

	vedu_write(venc, VEDU_REG_VEDU_PMV_POC_0, 0);
	vedu_write(venc, VEDU_REG_VEDU_PMV_POC_1, 0);

	hivenc_write64(venc, VEDU_REG_VEDU_VCPI_STRMADDR_L, strm_iova);
	dev_dbg(venc->dev,
		"imm_rd: src=%#x/%#x rec=%#x/%#x strm=%#x/%#x\n",
		vedu_read(venc, VEDU_REG_VEDU_VCPI_SRC_YADDR_L),
		vedu_read(venc, VEDU_REG_VEDU_VCPI_SRC_YADDR_H),
		vedu_read(venc, VEDU_REG_VEDU_VCPI_REC_YADDR_L),
		vedu_read(venc, VEDU_REG_VEDU_VCPI_REC_YADDR_H),
		vedu_read(venc, VEDU_REG_VEDU_VCPI_STRMADDR_L),
		vedu_read(venc, VEDU_REG_VEDU_VCPI_STRMADDR_H));
	vedu_write(venc, VEDU_REG_VEDU_VLCST_STRMBUFLEN, ctx->cap_q.sizeimage);

	/* QPCFG: cr/cb offsets in 4:0 and 9:5, frame QP in 15:10 */
	vedu_write(venc, VEDU_REG_VEDU_VCPI_QPCFG, (ctx->qp & 0x3f) << 10);
	vedu_write(venc, VEDU_REG_VEDU_QPG_MAX_MIN_QP,
		   (10 & 0x3f) | ((51 & 0x3f) << 8) | BIT(16));
	vedu_write(venc, VEDU_REG_VEDU_VCPI_DBLKCFG, 0);

	/*
	 * Carve separate non-overlapping IOVA regions out of ctx->work_buf
	 * (dynamically sized for up to 4K) so PME/NBI/PMEINFO/QPG/header
	 * writes NEVER clobber rec_buf[0..1] pixels!
	 */
	{
		u64 wbase = smmu_bypass ? ctx->work_buf.dma : ctx->work_buf.map.iova;
		u64 pme_st = wbase + (rec_idx ? pme_size : 0);
		u64 pme_ld = wbase + (ref_idx ? pme_size : 0);
		u64 pmei_base = wbase + 2 * pme_size;
		u64 pmei_st = pmei_base + (rec_idx ? pmei_size : 0);
		u64 pmei_ld = pmei_base + (ref_idx ? pmei_size : 0);
		u64 nbi_buf = pmei_base + 2 * pmei_size;
		u64 qpg_buf = nbi_buf + 512 * 1024;
		u64 scratch = qpg_buf + 512 * 1024;

		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_LLILD_ADDR_L, scratch);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_TUNLCELL_ADDR_L, scratch);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_YH_ADDR_L, scratch);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_CH_ADDR_L, scratch);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REC_YH_ADDR_L, scratch);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REC_CH_ADDR_L, scratch);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REFY_L0_ADDR_L,
			       (!is_idr && ctx->has_ref) ? ref_y_iova : rec_y_iova);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REFC_L0_ADDR_L,
			       (!is_idr && ctx->has_ref) ? ref_c_iova : rec_c_iova);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REFYH_L0_ADDR_L, scratch);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REFCH_L0_ADDR_L, scratch);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REFY_L1_ADDR_L, scratch);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REFC_L1_ADDR_L, scratch);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REFYH_L1_ADDR_L, scratch);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REFCH_L1_ADDR_L, scratch);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_PMELD_L0_ADDR_L, pme_ld);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_PMELD_L1_ADDR_L, pme_ld);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_PMEST_ADDR_L, pme_st);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_NBI_MVST_ADDR_L, nbi_buf);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_NBI_MVLD_ADDR_L, nbi_buf);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_PMEINFO_ST_ADDR_L, pmei_st);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_PMEINFO_LD0_ADDR_L, pmei_ld);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_PMEINFO_LD1_ADDR_L, pmei_ld);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_QPGLD_INF_ADDR_L, qpg_buf);
		hivenc_write64(venc, VEDU_REG_VEDU_SKIPWEIGHT_LD_ADDR_L, qpg_buf);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_PMEST_STRIDE, pme_stride);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_PMELD_STRIDE, pme_stride);
	}

	/* ring-buffer pointers: separate zeroed scratch page (not strm_iova!) */
	hivenc_write64(venc, VEDU_REG_VEDU_VCPI_SWPTRADDR_L,
		       smmu_bypass ? ctx->ptr_buf.dma : ctx->ptr_buf.map.iova);
	hivenc_write64(venc, VEDU_REG_VEDU_VCPI_SRPTRADDR_L,
		       (smmu_bypass ? ctx->ptr_buf.dma : ctx->ptr_buf.map.iova) + 64);

	/* linear 8-bit stream format, single slice */
	vedu_write(venc, VEDU_REG_VEDU_VCPI_STRFMT, strfmt);
	vedu_write(venc, VEDU_REG_VEDU_VCPI_VLC_CONFIG, 0);
	vedu_write(venc, VEDU_REG_VEDU_VLC_SLCHDRPARA, 1);
	vedu_write(venc, VEDU_REG_VEDU_VLC_SLCHDRSTRM0, 0);
	vedu_write(venc, VEDU_REG_VEDU_VLC_SLCHDRSTRM1, 0);
	vedu_write(venc, VEDU_REG_VEDU_VCPI_MULTISLC, 0);
	vedu_write(venc, VEDU_REG_VEDU_VCPI_TIMEOUT, 0x00ffffff);
	vedu_write(venc, VEDU_REG_VEDU_VCPI_INTCLR, 0xffffffff);

	if (reg_shift) {
		u32 sh = reg_shift;
		static const u32 internal[] = {
			VEDU_REG_VEDU_VCPI_LLILD_ADDR_L,
			VEDU_REG_VEDU_VCPI_TUNLCELL_ADDR_L,
			VEDU_REG_VEDU_VCPI_YH_ADDR_L,
			VEDU_REG_VEDU_VCPI_CH_ADDR_L,
			VEDU_REG_VEDU_VCPI_PMELD_L0_ADDR_L,
			VEDU_REG_VEDU_VCPI_PMEST_ADDR_L,
			VEDU_REG_VEDU_VCPI_NBI_MVST_ADDR_L,
			VEDU_REG_VEDU_VCPI_NBI_MVLD_ADDR_L,
			VEDU_REG_VEDU_VCPI_PMEINFO_ST_ADDR_L,
			VEDU_REG_VEDU_VCPI_QPGLD_INF_ADDR_L,
		};
		int i;

		vedu_write(venc, VEDU_REG_VEDU_VCPI_MODE + sh,
			   hivenc_vcpu_mode(ctx, is_idr));
		vedu_write(venc, VEDU_REG_VEDU_VCPI_PICSIZE_PIX + sh,
			   ((width - 1) & 0xffff) | (((height - 1) & 0xffff) << 16));
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_SRC_YADDR_L + sh, src_y_iova);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_SRC_CADDR_L + sh, src_c_iova);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_STRIDE + sh,
			   (y_stride & 0xffff) | ((y_stride & 0xffff) << 16));
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REC_YADDR_L + sh, rec_y_iova);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REC_CADDR_L + sh, rec_c_iova);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REC_YH_ADDR_L + sh, rec_y_iova);
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_REC_CH_ADDR_L + sh, rec_c_iova);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_REC_STRIDE + sh,
			   (rec_stride & 0xffff) | ((rec_stride & 0xffff) << 16));
		hivenc_write64(venc, VEDU_REG_VEDU_VCPI_STRMADDR_L + sh, strm_iova);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_QPCFG + sh, (ctx->qp & 0x3f) << 10);
		vedu_write(venc, VEDU_REG_VEDU_QPG_MAX_MIN_QP + sh,
			   (10 & 0x3f) | ((51 & 0x3f) << 8) | BIT(16));
		vedu_write(venc, VEDU_REG_VEDU_VCPI_STRFMT + sh, 0);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_TIMEOUT + sh, 0x00ffffff);
		for (i = 0; i < (int)ARRAY_SIZE(internal); i++)
			hivenc_write64(venc, internal[i] + sh, rec_y_iova);
		dev_info(venc->dev, "reg_shift %#x applied\n", sh);
	}

	if (use_template) {
		int tpl_len = (ctx->proto == HIVENC_PROTO_HEVC) ?
			ARRAY_SIZE(hivenc_hevc_template) : ARRAY_SIZE(hivenc_idr_template);

		for (i = 0; i < tpl_len; i++) {
			u32 reg = (ctx->proto == HIVENC_PROTO_HEVC) ?
				hivenc_hevc_template[i].reg : hivenc_idr_template[i].reg;
			u32 val = (ctx->proto == HIVENC_PROTO_HEVC) ?
				hivenc_hevc_template[i].val : hivenc_idr_template[i].val;

			if (reg == VEDU_REG_VEDU_VCPI_MODE) {
				if (fix_mode) {
					val &= ~(BIT(2) | BIT(3) | BIT(6) | BIT(7) |
						 BIT(8) | BIT(10) | BIT(11) | BIT(12) |
						 BIT(16) | BIT(30));
					val |= BIT(28);
					if (ctx->proto == HIVENC_PROTO_HEVC) {
						/* H.265: protocol=0, CABAC (bit12=0), SAO on */
						val |= BIT(6) | BIT(7);
					} else {
						/* H.264: protocol=1, CAVLC (bit12=1) */
						val |= BIT(2) | BIT(12);
					}
					if (is_idr)
						val |= BIT(16);
					else
						val |= BIT(10);
				}
				val |= mode_extra;
			}
			vedu_write(venc, reg + reg_shift, val);
		}
		vedu_write(venc, VEDU_REG_VEDU_VCPI_PICSIZE_PIX,
			   ((width - 1) & 0xffff) | (((height - 1) & 0xffff) << 16));
		vedu_write(venc, VEDU_REG_VEDU_VCPI_QPCFG,
			   ((ctx->rc_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ ?
			     (is_idr ? ctx->qp : ctx->p_qp) : ctx->rc_qp) & 0x3f) << 10);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_PMEST_STRIDE,
			   ALIGN(ALIGN(width, 64) / 4, 64));
		vedu_write(venc, VEDU_REG_VEDU_VCPI_PMELD_STRIDE,
			   ALIGN(ALIGN(width, 64) / 4, 64));
	} else {
		vedu_write(venc, VEDU_REG_VEDU_VCPI_MODE,
			   hivenc_vcpu_mode(ctx, is_idr) | mode_extra);
	}
	vedu_write(venc, VEDU_REG_VEDU_VCPI_STRFMT, strfmt);
	vedu_write(venc, VEDU_REG_VEDU_BUS_IDLE_REQ, 0);
	vedu_write(venc, VEDU_REG_VEDU_VLCST_DESCRIPTOR, is_idr ? 1 : 0);
	if (ctx->proto == HIVENC_PROTO_H264)
		hivenc_h264_setup_frame(ctx, is_idr);
	else
		hivenc_hevc_setup_frame(ctx, is_idr);

	if (no_start) {
		dev_warn(venc->dev, "no_start: VEDU programmed but not started\n");
		schedule_delayed_work(&venc->watchdog_work, msecs_to_jiffies(500));
		mutex_unlock(&venc->hw_lock);
		return;
	}

	dev_dbg(venc->dev,
		"start: mode %#x size %ux%u picsize %#x src %#llx rec %#llx strm %#llx stride %#x fmt %#x mstr40 %#x intstat %#x\n",
		vedu_read(venc, VEDU_REG_VEDU_VCPI_MODE), width, height,
		vedu_read(venc, VEDU_REG_VEDU_VCPI_PICSIZE_PIX),
		src_y_iova, rec_y_iova, strm_iova,
		vedu_read(venc, VEDU_REG_VEDU_VCPI_STRIDE),
		vedu_read(venc, VEDU_REG_VEDU_VCPI_STRFMT),
		vedu_read(venc, SMMU_MSTR_DEBUG(0x40)),
		vedu_read(venc, VEDU_REG_FUNC_VCPI_INTSTAT));
	schedule_delayed_work(&venc->watchdog_work, msecs_to_jiffies(500));
	switch (start_mode) {
	case 1:
		vedu_write(venc, VEDU_REG_VEDU_VCPI_START, 1);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_START, 0);
		break;
	case 2:
		vedu_write(venc, VEDU_REG_VEDU_VCPI_INTMASK, 0);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_START, 0);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_START, 1);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_INTMASK, 0xcf);
		break;
	case 3:
		vedu_write(venc, VEDU_REG_VEDU_BUS_IDLE_REQ, 1);
		udelay(10);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_STRFMT, strfmt);
	vedu_write(venc, VEDU_REG_VEDU_BUS_IDLE_REQ, 0);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_START, 0);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_START, 1);
		break;
	case 4:
		vedu_write(venc, VEDU_REG_VEDU_VCPI_START, 1);
		(void)vedu_read(venc, VEDU_REG_VEDU_VCPI_START);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_START, 0);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_START, 1);
		break;
	default:
		vedu_write(venc, VEDU_REG_VEDU_VCPI_START + reg_shift, 0);
		vedu_write(venc, VEDU_REG_VEDU_VCPI_START + reg_shift, 1);
		break;
	}
	mutex_unlock(&venc->hw_lock);
	return;

err_pm:
	pm_runtime_put_autosuspend(venc->dev);
	v4l2_m2m_job_finish(venc->m2m_dev, ctx->fh.m2m_ctx);
	mutex_unlock(&venc->hw_lock);
}

/* ------------------------------------------------------------------ vb2 */

static int hivenc_buf_map(struct vb2_buffer *vb)
{
	struct hivenc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct sg_table *sgt = vb2_dma_sg_plane_desc(vb, 0);
	struct hivenc_mapping *map;
	bool *mapped;
	int ret;

	if (!sgt)
		return -EINVAL;

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type)) {
		map = &vb2_to_hivenc_src(vb)->map;
		mapped = &vb2_to_hivenc_src(vb)->mapped;
	} else {
		map = &vb2_to_hivenc_dst(vb)->map;
		mapped = &vb2_to_hivenc_dst(vb)->mapped;
	}
	if (*mapped)
		return 0;

	ret = hivenc_mmu_map_sgt(ctx->dev, sgt, vb2_plane_size(vb, 0), map);
	if (ret)
		return ret;
	*mapped = true;
	return 0;
}

static void hivenc_buf_unmap(struct vb2_buffer *vb)
{
	struct hivenc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type)) {
		struct hivenc_src_buffer *b = vb2_to_hivenc_src(vb);

		if (b->mapped)
			hivenc_mmu_unmap(ctx->dev, &b->map);
		b->mapped = false;
	} else {
		struct hivenc_dst_buffer *b = vb2_to_hivenc_dst(vb);

		if (b->mapped)
			hivenc_mmu_unmap(ctx->dev, &b->map);
		b->mapped = false;
	}
}

static int hivenc_buf_init(struct vb2_buffer *vb)
{
	if (vb->memory == VB2_MEMORY_DMABUF)
		return 0;
	return hivenc_buf_map(vb);
}

static void hivenc_buf_cleanup(struct vb2_buffer *vb)
{
	hivenc_buf_unmap(vb);
}

static int hivenc_queue_setup(struct vb2_queue *vq,
			      unsigned int *nbuffers, unsigned int *nplanes,
			      unsigned int sizes[], struct device *alloc_devs[])
{
	struct hivenc_ctx *ctx = vb2_get_drv_priv(vq);
	struct hivenc_q_data *q_data = hivenc_get_q_data(ctx, vq->type);

	if (*nplanes)
		return sizes[0] < q_data->sizeimage ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = q_data->sizeimage;
	return 0;
}

static int hivenc_buf_prepare(struct vb2_buffer *vb)
{
	struct hivenc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct hivenc_q_data *q_data = hivenc_get_q_data(ctx, vb->vb2_queue->type);

	if (vb2_plane_size(vb, 0) < q_data->sizeimage)
		return -EINVAL;

	if (vb->memory == VB2_MEMORY_DMABUF)
		return hivenc_buf_map(vb);

	return 0;
}

static void hivenc_buf_finish(struct vb2_buffer *vb)
{
	if (vb->memory == VB2_MEMORY_DMABUF)
		hivenc_buf_unmap(vb);
}

static void hivenc_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct hivenc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static int hivenc_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct hivenc_ctx *ctx = vb2_get_drv_priv(vq);

	if (!bringup) {
		dev_warn_once(ctx->dev->dev,
			      "hisi-venc is bring-up only, refusing to stream (bringup=1 to override)\n");
		return -EIO;
	}

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ctx->frame_count = 0;
		ctx->gop_frame_num = 0;
		ctx->has_ref = false;
		ctx->rc_qp = clamp_t(u32, ctx->qp, 12, 48);
	}
	return 0;
}

static void hivenc_stop_streaming(struct vb2_queue *vq)
{
	struct hivenc_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	while (true) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops hivenc_qops = {
	.queue_setup = hivenc_queue_setup,
	.buf_init = hivenc_buf_init,
	.buf_cleanup = hivenc_buf_cleanup,
	.buf_prepare = hivenc_buf_prepare,
	.buf_finish = hivenc_buf_finish,
	.buf_queue = hivenc_buf_queue,
	.start_streaming = hivenc_start_streaming,
	.stop_streaming = hivenc_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int hivenc_queue_init(void *priv, struct vb2_queue *src_vq,
			     struct vb2_queue *dst_vq)
{
	struct hivenc_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct hivenc_src_buffer);
	src_vq->ops = &hivenc_qops;
	src_vq->mem_ops = &vb2_dma_sg_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->vdev_lock;
	src_vq->dev = ctx->dev->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct hivenc_dst_buffer);
	dst_vq->ops = &hivenc_qops;
	dst_vq->mem_ops = &vb2_dma_sg_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->vdev_lock;
	dst_vq->dev = ctx->dev->dev;

	return vb2_queue_init(dst_vq);
}

/* ------------------------------------------------------------------ ioctls */

static int hivenc_querycap(struct file *file, void *priv,
			   struct v4l2_capability *cap)
{
	strscpy(cap->driver, HIVENC_NAME, sizeof(cap->driver));
	strscpy(cap->card, "HiSilicon Kirin 990 VENC", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:" HIVENC_NAME, sizeof(cap->bus_info));
	return 0;
}

static int hivenc_enum_fmt_vid_cap(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(hivenc_coded_fmts))
		return -EINVAL;

	f->pixelformat = hivenc_coded_fmts[f->index];
	f->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int hivenc_enum_fmt_vid_out(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(hivenc_raw_fmts))
		return -EINVAL;

	f->pixelformat = hivenc_raw_fmts[f->index];
	return 0;
}

static int hivenc_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct hivenc_ctx *ctx = file_to_ctx(file);
	struct hivenc_q_data *q_data = hivenc_get_q_data(ctx, f->type);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	pix->width = q_data->width;
	pix->height = q_data->height;
	pix->pixelformat = q_data->fourcc;
	pix->num_planes = 1;
	pix->plane_fmt[0].bytesperline = q_data->bytesperline;
	pix->plane_fmt[0].sizeimage = q_data->sizeimage;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_REC709;
	return 0;
}

static int hivenc_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	u32 width = clamp_t(u32, pix->width, HIVENC_MIN_WIDTH, HIVENC_MAX_WIDTH);
	u32 height = clamp_t(u32, pix->height, HIVENC_MIN_HEIGHT, HIVENC_MAX_HEIGHT);

	width &= ~1U;
	height &= ~1U;

	pix->width = width;
	pix->height = height;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (pix->pixelformat != V4L2_PIX_FMT_NV12 &&
		    pix->pixelformat != V4L2_PIX_FMT_NV21 &&
		    pix->pixelformat != V4L2_PIX_FMT_YUV420)
			pix->pixelformat = V4L2_PIX_FMT_NV12;
		pix->plane_fmt[0].bytesperline = ALIGN(width, 64);
		pix->plane_fmt[0].sizeimage = pix->plane_fmt[0].bytesperline * height * 3 / 2;
	} else {
		if (pix->pixelformat != V4L2_PIX_FMT_HEVC)
			pix->pixelformat = V4L2_PIX_FMT_H264;
		pix->plane_fmt[0].bytesperline = 0;
		pix->plane_fmt[0].sizeimage = clamp_t(u32, width * height,
						      512 * 1024, 8 * 1024 * 1024);
	}
	return 0;
}

static int hivenc_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct hivenc_ctx *ctx = file_to_ctx(file);
	struct hivenc_q_data *q_data = hivenc_get_q_data(ctx, f->type);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	int ret;

	if (vb2_is_busy(vq))
		return -EBUSY;

	ret = hivenc_try_fmt(file, priv, f);
	if (ret)
		return ret;

	q_data->fourcc = f->fmt.pix_mp.pixelformat;
	q_data->width = f->fmt.pix_mp.width;
	q_data->height = f->fmt.pix_mp.height;
	q_data->bytesperline = f->fmt.pix_mp.plane_fmt[0].bytesperline;
	q_data->sizeimage = f->fmt.pix_mp.plane_fmt[0].sizeimage;

	if (!V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (q_data->fourcc == V4L2_PIX_FMT_HEVC)
			ctx->proto = HIVENC_PROTO_HEVC;
		else
			ctx->proto = HIVENC_PROTO_H264;
	}

	return 0;
}

static int hivenc_g_parm(struct file *file, void *priv,
			 struct v4l2_streamparm *parm)
{
	struct hivenc_ctx *ctx = file_to_ctx(file);

	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;

	parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	parm->parm.output.timeperframe.numerator = ctx->fps_num;
	parm->parm.output.timeperframe.denominator = ctx->fps_den;
	return 0;
}

static int hivenc_s_parm(struct file *file, void *priv,
			 struct v4l2_streamparm *parm)
{
	struct hivenc_ctx *ctx = file_to_ctx(file);
	struct v4l2_fract *tpf = &parm->parm.output.timeperframe;

	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;

	if (tpf->numerator && tpf->denominator) {
		ctx->fps_num = tpf->numerator;
		ctx->fps_den = tpf->denominator;
	}
	parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	tpf->numerator = ctx->fps_num;
	tpf->denominator = ctx->fps_den;
	return 0;
}

static int hivenc_subscribe_event(struct v4l2_fh *fh,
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

static int hivenc_encoder_cmd(struct file *file, void *fh,
			      struct v4l2_encoder_cmd *ec)
{
	struct hivenc_ctx *ctx = file_to_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_encoder_cmd(file, fh, ec);
	if (ret)
		return ret;

	if (ec->cmd == V4L2_ENC_CMD_STOP &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx)) {
		static const struct v4l2_event eos_ev = {
			.type = V4L2_EVENT_EOS,
		};

		v4l2_event_queue_fh(&ctx->fh, &eos_ev);
	}
	return 0;
}

static int hivenc_enum_framesizes(struct file *file, void *priv,
				  struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;

	switch (fsize->pixel_format) {
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV21:
	case V4L2_PIX_FMT_YUV420:
	case V4L2_PIX_FMT_H264:
	case V4L2_PIX_FMT_HEVC:
		break;
	default:
		return -EINVAL;
	}

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = HIVENC_MIN_WIDTH;
	fsize->stepwise.max_width = HIVENC_MAX_WIDTH;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = HIVENC_MIN_HEIGHT;
	fsize->stepwise.max_height = HIVENC_MAX_HEIGHT;
	fsize->stepwise.step_height = 2;
	return 0;
}

static const struct v4l2_ioctl_ops hivenc_ioctl_ops = {
	.vidioc_querycap = hivenc_querycap,
	.vidioc_enum_fmt_vid_cap = hivenc_enum_fmt_vid_cap,
	.vidioc_enum_fmt_vid_out = hivenc_enum_fmt_vid_out,
	.vidioc_enum_framesizes = hivenc_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = hivenc_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = hivenc_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = hivenc_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = hivenc_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = hivenc_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = hivenc_s_fmt,
	.vidioc_g_parm = hivenc_g_parm,
	.vidioc_s_parm = hivenc_s_parm,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = hivenc_encoder_cmd,
	.vidioc_subscribe_event = hivenc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ------------------------------------------------------------------ controls */

static int hivenc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct hivenc_ctx *ctx = container_of(ctrl->handler, struct hivenc_ctx,
					      ctrls.handler);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		ctx->bitrate = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
		ctx->rc_mode = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		ctx->gop_size = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		ctx->force_key_frame = true;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
	case V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP:
		ctx->qp = ctrl->val;
		ctx->rc_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP:
	case V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP:
		ctx->p_qp = ctrl->val;
		break;
	default:
		break;
	}
	return 0;
}

static const struct v4l2_ctrl_ops hivenc_ctrl_ops = {
	.s_ctrl = hivenc_s_ctrl,
};

static int hivenc_ctrls_init(struct hivenc_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->ctrls.handler;

	v4l2_ctrl_handler_init(hdl, 16);

	ctx->ctrls.bitrate = v4l2_ctrl_new_std(hdl, &hivenc_ctrl_ops,
					       V4L2_CID_MPEG_VIDEO_BITRATE,
					       100000, 100000000, 10000, 4000000);
	ctx->ctrls.bitrate_mode = v4l2_ctrl_new_std_menu(hdl, &hivenc_ctrl_ops,
							 V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
							 V4L2_MPEG_VIDEO_BITRATE_MODE_CQ,
							 0, V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	ctx->ctrls.gop_size = v4l2_ctrl_new_std(hdl, &hivenc_ctrl_ops,
						V4L2_CID_MPEG_VIDEO_GOP_SIZE,
						1, 300, 1, 30);
	ctx->ctrls.force_key_frame = v4l2_ctrl_new_std(hdl, &hivenc_ctrl_ops,
						       V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME,
						       0, 0, 0, 0);
	ctx->ctrls.qp = v4l2_ctrl_new_std(hdl, &hivenc_ctrl_ops,
					  V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP,
					  10, 51, 1, 26);
	ctx->ctrls.p_qp = v4l2_ctrl_new_std(hdl, &hivenc_ctrl_ops,
					    V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP,
					    10, 51, 1, 28);
	ctx->ctrls.hevc_qp = v4l2_ctrl_new_std(hdl, &hivenc_ctrl_ops,
					       V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP,
					       10, 51, 1, 26);
	ctx->ctrls.hevc_p_qp = v4l2_ctrl_new_std(hdl, &hivenc_ctrl_ops,
						 V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP,
						 10, 51, 1, 28);
	ctx->ctrls.h264_profile = v4l2_ctrl_new_std_menu(hdl, &hivenc_ctrl_ops,
							 V4L2_CID_MPEG_VIDEO_H264_PROFILE,
							 V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
							 0, V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
	ctx->ctrls.h264_level = v4l2_ctrl_new_std_menu(hdl, &hivenc_ctrl_ops,
						       V4L2_CID_MPEG_VIDEO_H264_LEVEL,
						       V4L2_MPEG_VIDEO_H264_LEVEL_5_1,
						       0, V4L2_MPEG_VIDEO_H264_LEVEL_4_1);
	ctx->ctrls.hevc_profile = v4l2_ctrl_new_std_menu(hdl, &hivenc_ctrl_ops,
							 V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
							 V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
							 0, V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	ctx->ctrls.hevc_level = v4l2_ctrl_new_std_menu(hdl, &hivenc_ctrl_ops,
						       V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
						       V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1,
						       0, V4L2_MPEG_VIDEO_HEVC_LEVEL_4);

	if (hdl->error) {
		int err = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return err;
	}

	ctx->fh.ctrl_handler = hdl;
	v4l2_ctrl_handler_setup(hdl);

	ctx->bitrate = 4000000;
	ctx->rc_mode = V4L2_MPEG_VIDEO_BITRATE_MODE_CBR;
	ctx->gop_size = 30;
	ctx->qp = 26;
	ctx->p_qp = 28;
	ctx->rc_qp = 26;
	ctx->fps_num = 1;
	ctx->fps_den = 30;
	ctx->force_key_frame = false;
	return 0;
}

/* ------------------------------------------------------------------ file ops */

static int hivenc_open(struct file *file)
{
	struct hivenc_dev *venc = video_drvdata(file);
	struct hivenc_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;
	ctx->dev = venc;

	/* Default queue settings */
	ctx->out_q.fourcc = V4L2_PIX_FMT_NV12;
	ctx->out_q.width = HIVENC_DEFAULT_WIDTH;
	ctx->out_q.height = HIVENC_DEFAULT_HEIGHT;
	ctx->out_q.bytesperline = ALIGN(ctx->out_q.width, 64);
	ctx->out_q.sizeimage = ctx->out_q.bytesperline * ctx->out_q.height * 3 / 2;

	ctx->cap_q.fourcc = V4L2_PIX_FMT_H264;
	ctx->cap_q.width = HIVENC_DEFAULT_WIDTH;
	ctx->cap_q.height = HIVENC_DEFAULT_HEIGHT;
	ctx->cap_q.bytesperline = 0;
	ctx->cap_q.sizeimage = 2 * 1024 * 1024;
	ctx->proto = HIVENC_PROTO_H264;

	ret = hivenc_ctrls_init(ctx);
	if (ret)
		goto err_free_ctx;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(venc->m2m_dev, ctx, hivenc_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_free_ctrls;
	}

	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_free_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrls.handler);
err_free_ctx:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int hivenc_release(struct file *file)
{
	struct hivenc_ctx *ctx = file->private_data ?
		container_of(file->private_data, struct hivenc_ctx, fh) : NULL;
	struct hivenc_dev *venc = video_drvdata(file);

	if (ctx) {
		v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
		v4l2_ctrl_handler_free(&ctx->ctrls.handler);
		v4l2_fh_del(&ctx->fh, file);
		v4l2_fh_exit(&ctx->fh);

		hivenc_aux_free(venc, &ctx->rec_buf[0]);
		hivenc_aux_free(venc, &ctx->rec_buf[1]);
		hivenc_aux_free(venc, &ctx->ptr_buf);
		hivenc_aux_free(venc, &ctx->work_buf);
		kfree(ctx);
	}
	return 0;
}

static const struct v4l2_file_operations hivenc_fops = {
	.owner = THIS_MODULE,
	.open = hivenc_open,
	.release = hivenc_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/*
 * SError from the VEDU/SMMU is asynchronous, so the faulting address and the
 * stream ID are only in the SMMU registers by the time the kernel panics.
 * Dump them so the next bring-up step has something to work with.
 */
static int hivenc_panic_notify(struct notifier_block *nb, unsigned long action,
			       void *data)
{
	struct hivenc_dev *venc = container_of(nb, struct hivenc_dev, panic_nb);

	if (!venc->powered)
		return NOTIFY_DONE;

	pr_emerg("hisi-venc: RAWINT %#x SMMU INTSTAT %#x RD %#x/%#x WR %#x/%#x\n",
		 vedu_read(venc, VEDU_REG_FUNC_VCPI_RAWINT),
		 vedu_read(venc, SMMU_INTSTAT_NS),
		 vedu_read(venc, SMMU_ERR_RDADDR_NS),
		 vedu_read(venc, SMMU_ERR_ADDR_MSB_NS),
		 vedu_read(venc, SMMU_ERR_WRADDR_NS),
		 vedu_read(venc, SMMU_ERR_ADDR_MSB_NS));
	pr_emerg("hisi-venc: MSTR SID/ADDR %#x %#x %#x %#x\n",
		 vedu_read(venc, SMMU_MSTR_DEBUG(0x44)),
		 vedu_read(venc, SMMU_MSTR_DEBUG(0x50)),
		 vedu_read(venc, SMMU_MSTR_DEBUG(0x54)),
		 vedu_read(venc, SMMU_MSTR_DEBUG(0x58)));
	return NOTIFY_DONE;
}

static const struct v4l2_m2m_ops hivenc_m2m_ops = {
	.device_run = hivenc_device_run,
};

/* ------------------------------------------------------------------ probe */

static int hivenc_runtime_resume(struct device *dev)
{
	return hivenc_power_on(dev_get_drvdata(dev));
}

static int hivenc_runtime_suspend(struct device *dev)
{
	hivenc_power_off(dev_get_drvdata(dev));
	return 0;
}

static const struct dev_pm_ops hivenc_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	SET_RUNTIME_PM_OPS(hivenc_runtime_suspend, hivenc_runtime_resume, NULL)
};

static int hivenc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hivenc_dev *venc;
	int ret;

	venc = devm_kzalloc(dev, sizeof(*venc), GFP_KERNEL);
	if (!venc)
		return -ENOMEM;

	platform_set_drvdata(pdev, venc);
	venc->dev = dev;
	mutex_init(&venc->vdev_lock);
	mutex_init(&venc->hw_lock);
	init_completion(&venc->job_done);
	INIT_DELAYED_WORK(&venc->watchdog_work, hivenc_watchdog_func);

	venc->regs0 = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(venc->regs0))
		return PTR_ERR(venc->regs0);
	venc->regs1 = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(venc->regs1))
		venc->regs1 = NULL;
	venc->regs = venc->regs0;

	venc->crg = devm_ioremap(dev, VENC_CRG_BASE, 0x1000);
	if (!venc->crg)
		dev_warn(dev, "cannot map CRG at %#x, no power/isolation diagnostics\n",
			 VENC_CRG_BASE);
	venc->m2crg = devm_ioremap(dev, VENC_MEDIA2_CRG_BASE, 0x1000);
	if (!venc->m2crg)
		dev_warn(dev, "cannot map media2 CRG at %#x\n",
			 VENC_MEDIA2_CRG_BASE);

	venc->clk = devm_clk_get(dev, "clk_venc");
	if (IS_ERR(venc->clk))
		return dev_err_probe(dev, PTR_ERR(venc->clk), "Failed to get clk_venc\n");

	venc->media_supply = devm_regulator_get(dev, "ldo_media");
	if (IS_ERR(venc->media_supply))
		return dev_err_probe(dev, PTR_ERR(venc->media_supply), "Failed to get ldo_media\n");

	venc->venc_supply = devm_regulator_get(dev, "ldo_venc");
	if (IS_ERR(venc->venc_supply))
		return dev_err_probe(dev, PTR_ERR(venc->venc_supply), "Failed to get ldo_venc\n");

	venc->clk_atdiv = devm_clk_get_optional(dev, "clk_atdiv_venc");
	if (IS_ERR(venc->clk_atdiv))
		return dev_err_probe(dev, PTR_ERR(venc->clk_atdiv),
				     "Failed to get clk_atdiv_venc\n");

	venc->clk_gate = devm_clk_get_optional(dev, "clkgt_venc");
	if (IS_ERR(venc->clk_gate))
		venc->clk_gate = NULL;
	venc->aclk = devm_clk_get_optional(dev, "aclk_venc");
	if (IS_ERR(venc->aclk))
		venc->aclk = NULL;
	venc->pclk = devm_clk_get_optional(dev, "pclk_venc");
	if (IS_ERR(venc->pclk))
		venc->pclk = NULL;
	venc->clkfreq = devm_clk_get_optional(dev, "clk_vencfreq");
	if (IS_ERR(venc->clkfreq))
		venc->clkfreq = NULL;
	venc->qos_mode = 2;
	of_property_read_u32(dev->of_node, "venc_qos_mode", &venc->qos_mode);

	venc->clk1 = devm_clk_get_optional(dev, "clk_venc1");
	if (IS_ERR(venc->clk1))
		venc->clk1 = NULL;
	venc->venc1_supply = devm_regulator_get_optional(dev, "ldo_venc1");
	if (IS_ERR(venc->venc1_supply))
		venc->venc1_supply = NULL;

	if (of_property_read_u32_array(dev->of_node, "enc_clk_rate",
				       venc->clk_rate, 4)) {
		venc->clk_rate[0] = 640000000;
		venc->clk_rate[1] = 480000000;
		venc->clk_rate[2] = 332000000;
		venc->clk_rate[3] = 207500000;
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
	if (ret)
		return ret;

	venc->irq = platform_get_irq(pdev, 0);
	if (venc->irq < 0)
		return venc->irq;

	ret = devm_request_threaded_irq(dev, venc->irq, hivenc_irq, hivenc_irq_thread,
					IRQF_ONESHOT, dev_name(dev), venc);
	if (ret)
		return ret;

	ret = hivenc_mmu_init(venc);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, 200);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	/* Initialize V4L2 and M2M devices */
	ret = v4l2_device_register(dev, &venc->v4l2_dev);
	if (ret)
		goto err_mmu;

	venc->m2m_dev = v4l2_m2m_init(&hivenc_m2m_ops);
	if (IS_ERR(venc->m2m_dev)) {
		ret = PTR_ERR(venc->m2m_dev);
		goto err_v4l2;
	}

	venc->vdev.lock = &venc->vdev_lock;
	venc->vdev.v4l2_dev = &venc->v4l2_dev;
	venc->vdev.fops = &hivenc_fops;
	venc->vdev.ioctl_ops = &hivenc_ioctl_ops;
	venc->vdev.release = video_device_release_empty;
	venc->vdev.vfl_dir = VFL_DIR_M2M;
	venc->vdev.device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M_MPLANE;
	strscpy(venc->vdev.name, HIVENC_NAME, sizeof(venc->vdev.name));
	video_set_drvdata(&venc->vdev, venc);

	ret = video_register_device(&venc->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	venc->panic_nb.notifier_call = hivenc_panic_notify;
	atomic_notifier_chain_register(&panic_notifier_list, &venc->panic_nb);

	dev_info(dev, "HiSilicon Kirin 990 VENC initialized (IRQ %d, clock %u Hz)\n",
		 venc->irq, venc->clk_rate[clk_level < 4 ? clk_level : 1]);
	return 0;

err_m2m:
	v4l2_m2m_release(venc->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&venc->v4l2_dev);
err_mmu:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	hivenc_mmu_fini(venc);
	return ret;
}

static void hivenc_remove(struct platform_device *pdev)
{
	struct hivenc_dev *venc = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&venc->watchdog_work);
	atomic_notifier_chain_unregister(&panic_notifier_list, &venc->panic_nb);
	video_unregister_device(&venc->vdev);
	v4l2_m2m_release(venc->m2m_dev);
	v4l2_device_unregister(&venc->v4l2_dev);

	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
	if (venc->irq > 0)
		disable_irq(venc->irq);
	if (venc->powered)
		hivenc_power_off(venc);
	hivenc_mmu_fini(venc);
}

static const struct of_device_id hivenc_of_match[] = {
	{ .compatible = "hisilicon,kirin990-venc" },
	{ .compatible = "hisilicon,HiVCodecV500-venc" },
	{ }
};
MODULE_DEVICE_TABLE(of, hivenc_of_match);

static struct platform_driver hivenc_driver = {
	.probe = hivenc_probe,
	.remove = hivenc_remove,
	.driver = {
		.name = KBUILD_MODNAME,
		.of_match_table = hivenc_of_match,
		.pm = &hivenc_pm_ops,
	},
};
module_platform_driver(hivenc_driver);

MODULE_DESCRIPTION("HiSilicon Kirin 990 stateful video encoder (H.264/HEVC)");
MODULE_AUTHOR("misaka-imouto");
MODULE_LICENSE("GPL");
