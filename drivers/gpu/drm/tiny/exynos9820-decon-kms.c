// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 9820 DECON0 "handover" KMS driver (adapted from pulpoff/linux-beyond0lte).
 *
 * Performs zero-copy page flips on the DECON0 + GF0 IDMA + DSIM0 pipeline that
 * S-Boot leaves running in MIPI command mode with HW TE trigger unmasked.
 * Supports hardware pixel formats XRGB8888, ARGB8888, XBGR8888, ABGR8888 and
 * 60 Hz hardware TE vblank interrupts (DECON_INT_FRAME_START).
 */

#include <linux/aperture.h>
#include <linux/backlight.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/exynos-pmu.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

/* DECON0 registers */
#define DECON_GLOBAL_CONTROL		0x0000
#define DECON_GLOBAL_RUN		(BIT(8) | BIT(4) | BIT(1) | BIT(0))
#define DECON_GC_IDLE_STATUS		BIT(5)
#define DECON_INTERRUPT_PENDING		0x004c
#define DECON_INT_FRAME_DONE		BIT(13)
#define DECON_INT_FRAME_START		BIT(12)
#define DECON_SHADOW_REG_UPDATE_REQ	0x0060
#define DECON_SHADOW_GLOBAL		BIT(31)
#define DECON_HW_SW_TRIG_CONTROL	0x0070
#define DECON_HW_TRIG_EN		BIT(0)
#define DECON_HW_TRIG_MASK_DECON	BIT(4)
#define DECON_BLENDER_BG_IMAGE_SIZE_0	0x0200
#define DECON_DATA_PATH_CONTROL_0	0x0214
#define DECON_DATA_PATH_CONTROL_1	0x0218
#define DECON_WIN_CONTROL_0(w)		(0x1000 + (w) * 0x30)
#define DECON_WIN_CONTROL_1(w)		(0x1004 + (w) * 0x30)
#define DECON_WIN_START_POS(w)		(0x1008 + (w) * 0x30)
#define DECON_WIN_END_POS(w)		(0x100c + (w) * 0x30)
#define DECON_WIN_START_TIME_CTRL(w)	(0x1018 + (w) * 0x30)
#define DECON_NR_WINDOWS		6
#define DECON_SHADOW_ALL_WINS		0x3f

/* IDMA registers (per channel: GF0, VGRFS, GF1, VGF, VG, VGS) */
#define IDMA_ENABLE			0x0000
#define IDMA_SRAM_CLOCK_GATE_EN		BIT(9)
#define IDMA_IRQ			0x0004
#define IDMA_ALL_IRQ_CLEAR		(0x3fb << 16)
#define IDMA_ALL_IRQ_MASK		(0x3fb << 1)
#define IDMA_IRQ_AFBC_CONFLICT		BIT(25)
#define IDMA_IRQ_AFBC_TIMEOUT		BIT(23)
#define IDMA_IRQ_RECOVERY_START		BIT(22)
#define IDMA_IN_CON			0x0008
#define IDMA_IMG_FORMAT			GENMASK(16, 11)
#define IDMA_ROTATION_MASK		GENMASK(10, 8)
#define IDMA_AFBC_EN			BIT(7)
#define IDMA_BLOCK_EN			BIT(3)
#define IDMA_OUT_CON			0x000c
#define IDMA_OUT_FRAME_ALPHA_MAX	(0xff << 24)
#define IDMA_FMT_ARGB8888		0
#define IDMA_FMT_ABGR8888		1
#define IDMA_FMT_XRGB8888		4
#define IDMA_FMT_XBGR8888		5
#define IDMA_FMT_YUV420_2P		24
#define IDMA_FMT_YVU420_2P		25
#define IDMA_SRC_SIZE			0x0010
#define IDMA_SRC_OFFSET			0x0014
#define IDMA_IMG_SIZE			0x0018
#define IDMA_IN_BASE_ADDR_Y		0x0040
#define IDMA_IN_BASE_ADDR_C		0x0044
#define IDMA_DYNAMIC_GATING_EN		0x0058
#define IDMA_RECOVERY_CTRL		0x005c
#define IDMA_RECOVERY_EN		BIT(0)
#define IDMA_CFG_ERR_STATE		0x0870

/* DPP registers (per channel) */
#define DPP_ENABLE			0x0000
#define DPP_ALL_CLOCK_GATE_MASK		(0x7 << 8)
#define DPP_IRQ				0x0004
#define DPP_ALL_IRQ_CLEAR		(0x21 << 16)
#define DPP_ALL_IRQ_MASK		(0x21 << 1)
#define DPP_IN_CON			0x0008
#define DPP_ALPHA_SEL			BIT(3)
#define DPP_IMG_FORMAT_YUV420_8P	2
#define DPP_IMG_SIZE			0x0018
#define DPP_SCALED_IMG_SIZE		0x002c
#define DPP_MAIN_H_RATIO		0x0044
#define DPP_MAIN_V_RATIO		0x0048
#define DPP_RATIO_1TO1			0x100000
#define DPP_V_COEF(n, s, x)		(0x200 + (n) * 4 + (s) * 0x24 + (x) * 0x200)
#define DPP_H_COEF(n, s, x)		(0x290 + (n) * 4 + (s) * 0x24 + (x) * 0x200)
#define DPP_DYNAMIC_GATING_EN		0x0a54
#define DPP_LINECNT_CON			0x0d00

/* DPU_DMA common registers (idma_com = 0x19070000) */
#define DPU_DMA_QOS_LUT07_00		0x0070
#define DPU_DMA_QOS_LUT15_08		0x0074
#define DPU_DMA_QOS_DEFAULT		0x44444444
#define DPU_DMA_RECOVERY_NUM_CTRL	0x0080
#define DPU_DMA_INIT_RCV_NUM		630000

#define DECON_AFBC_MODIFIER \
	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 | \
				AFBC_FORMAT_MOD_SPARSE)

/* DSIM0 registers */
#define DSIM_SWRST			0x0004
#define DSIM_SWRST_RESET		BIT(0)
#define DSIM_CLK_CTRL			0x0020
#define DSIM_CLK_CTRL_CLOCK_SEL		BIT(26)
#define DSIM_CLK_CTRL_TX_REQUEST_HSCLK	BIT(20)
#define DSIM_CLK_CTRL_WORDCLK_EN	BIT(17)
#define DSIM_CONFIG			0x004c
#define DSIM_INTSRC			0x0050
#define DSIM_PKTHDR			0x0058
#define DSIM_PAYLOAD			0x005c
#define DSIM_RXFIFO			0x0060
#define DSIM_FIFOCTRL			0x0068
#define DSIM_FULL_PH_SFR		BIT(11)
#define DSIM_EMPTY_PH_SFR		BIT(10)
#define DSIM_FULL_PL_SFR		BIT(9)

/* PMU & SYSREG_DPU MIPI D-PHY control */
#define PMU_MIPI_PHY_M4S4_TOP_CTRL	0x070c
#define PMU_MIPI_PHY_M4S0_CTRL		0x0710
#define DISP_DPU_MIPI_PHY_CON		0x0008
#define DISP_SEL_RESET_DPHY_M4S0	BIT(5)
#define DISP_M_RESETN_M4S4_MODULE	BIT(1)

/* D-PHY M4S0 registers (0x19161000) */
#define DSIM_PHY_PLL_CON0		0x0100
#define DSIM_PHY_PLL_EN			BIT(12)
#define DSIM_PHY_PLL_STAT0		0x0140
#define DSIM_PHY_PLL_LOCK		BIT(0)
#define DSIM_PHY_MC_GNR_CON0		0x0300
#define DSIM_PHY_MD_GNR_CON0(n)		(0x0400 + 0x100 * (n))
#define DSIM_PHY_PHY_READY		BIT(1)
#define DSIM_PHY_PHY_ENABLE		BIT(0)

struct decon_reg_val {
	u32 off;
	u32 val;
};

#define DECON_MAX_SAVED_REGS		512
#define DPHY_TOP_SAVED_WORDS		8
#define DPHY_MAX_SAVED_REGS		96
#define DSIM_MAX_SAVED_REGS		96
#define IDMA_MAX_SAVED_REGS		128

/* S6E3HA9 (beyond2lte) AOR brightness range from Samsung panel table */
#define S6E3HA9_AOR_DIMMEST		0x0bc1
#define S6E3HA9_AOR_BRIGHTEST		0x0014
#define S6E3HA9_MAX_BRIGHTNESS		255

struct decon_ch_desc {
	const char *idma_name;
	const char *dpp_name;
	bool has_afbc;
	bool has_scaler;
	bool has_yuv;
	bool has_rot;
};

static const struct decon_ch_desc decon_ch_descs[DECON_NR_WINDOWS] = {
	[0] = { "idma-gf0",   "dpp-gf0",   true,  false, false, false },
	[1] = { "idma-vgrfs", "dpp-vgrfs", true,  true,  true,  true  },
	[2] = { "idma-gf1",   "dpp-gf1",   true,  false, false, false },
	[3] = { "idma-vgf",   "dpp-vgf",   true,  false, true,  false },
	[4] = { "idma-vg",    "dpp-vg",    false, false, true,  false },
	[5] = { "idma-vgs",   "dpp-vgs",   false, true,  true,  false },
};

struct decon_plane {
	struct drm_plane base;
	unsigned int ch_id;
	void __iomem *idma;
	void __iomem *dpp;
	bool has_afbc;
	bool has_scaler;
	bool has_yuv;
	bool has_rot;
	bool present;
	u32 default_in_con;
};

struct decon_win_cfg {
	bool enabled;
	unsigned int ch_id;
	u32 base;
	u32 base_c;
	u32 in_con;
	u32 src_size;
	u32 src_offset;
	u32 img_size;
	u32 dpp_img_size;
	u32 scaled_size;
	u32 h_ratio;
	u32 v_ratio;
	u32 dpp_in_con;
	u32 win_ctrl0;
	u32 win_ctrl1;
	u32 win_start;
	u32 win_end;
	bool afbc;
};

struct decon_kms {
	struct drm_device drm;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct decon_plane planes[DECON_NR_WINDOWS];

	void __iomem *decon;
	void __iomem *idma;
	void __iomem *dsim;
	void __iomem *disp_ss;
	void __iomem *dphy_top;
	void __iomem *dphy;
	void __iomem *idma_com;
	void __iomem *dpp_gf0;
	struct regmap *pmu;
	unsigned int win;
	int irq;

	struct mutex dsi_lock;
	struct backlight_device *bl;
	bool display_on;

	u32 width;
	u32 height;
	u32 width_mm;
	u32 height_mm;

	spinlock_t trig_lock;
	unsigned int trig_frames;
	bool trig_vblank;
	bool trig_masked;
	bool sleeping;
	bool registered;

	void *boot_fb;
	u32 boot_base;
	u32 boot_in_con;
	u32 boot_src_size;
	struct decon_win_cfg cur_wins[DECON_NR_WINDOWS];
	u32 cur_path0;
	u32 cur_path1;

	/* S-Boot register snapshots for SYS_SLEEP (BLK_DPU power-cycle) restore */
	bool has_snapshot;
	u32 saved_decon_gctl;
	u32 saved_decon_trig;
	u32 saved_dsim_clk;
	u32 saved_dsim_cfg;
	u32 saved_dphy_top[DPHY_TOP_SAVED_WORDS];
	struct decon_reg_val saved_dphy[DPHY_MAX_SAVED_REGS];
	unsigned int nr_saved_dphy;
	struct decon_reg_val saved_dsim[DSIM_MAX_SAVED_REGS];
	unsigned int nr_saved_dsim;
	struct decon_reg_val saved_idma_com[IDMA_MAX_SAVED_REGS];
	unsigned int nr_saved_idma_com;
	struct decon_reg_val saved_dpp_gf0[IDMA_MAX_SAVED_REGS];
	unsigned int nr_saved_dpp_gf0;
	struct decon_reg_val saved_idma[IDMA_MAX_SAVED_REGS];
	unsigned int nr_saved_idma;
	struct decon_reg_val saved_decon[DECON_MAX_SAVED_REGS];
	unsigned int nr_saved_decon;
};

static bool psr = true;
module_param(psr, bool, 0644);
MODULE_PARM_DESC(psr, "send frames only when the picture changes (default: 1)");

static inline struct decon_kms *to_decon(struct drm_device *drm)
{
	return container_of(drm, struct decon_kms, drm);
}

static void rmw(void __iomem *base, u32 reg, u32 mask, u32 val)
{
	writel((readl(base + reg) & ~mask) | (val & mask), base + reg);
}

static int dsim_wait_clear(struct decon_kms *dk, u32 bits)
{
	u32 val;

	return readl_poll_timeout(dk->dsim + DSIM_FIFOCTRL, val, !(val & bits),
				  10, 100000);
}

static int dsim_dcs_write_locked(struct decon_kms *dk, const u8 *buf, size_t len)
{
	u32 val, hdr;
	size_t i;
	int ret;

	if (!dk->dsim || !len)
		return 0;

	ret = dsim_wait_clear(dk, DSIM_FULL_PH_SFR);
	if (ret)
		return ret;

	if (len == 1) {
		hdr = 0x05 | ((u32)buf[0] << 8);
	} else if (len == 2) {
		hdr = 0x15 | ((u32)buf[0] << 8) | ((u32)buf[1] << 16);
	} else {
		for (i = 0; i < len; i += 4) {
			size_t n = min_t(size_t, 4, len - i);

			val = 0;
			memcpy(&val, buf + i, n);
			ret = dsim_wait_clear(dk, DSIM_FULL_PL_SFR);
			if (ret)
				return ret;
			writel(le32_to_cpu((__force __le32)val),
			       dk->dsim + DSIM_PAYLOAD);
		}
		hdr = 0x39 | ((u32)(len & 0xffff) << 8);
	}

	writel(hdr, dk->dsim + DSIM_PKTHDR);
	return readl_poll_timeout(dk->dsim + DSIM_FIFOCTRL, val,
				  val & DSIM_EMPTY_PH_SFR, 10, 100000);
}

static void s6e3ha9_set_display_locked(struct decon_kms *dk, bool on)
{
	static const u8 key1_on[] = { 0x9f, 0xa5, 0xa5 };
	static const u8 key1_off[] = { 0x9f, 0x5a, 0x5a };
	u8 cmd = on ? 0x29 : 0x28;

	if (!dk->dsim || dk->display_on == on)
		return;

	dsim_dcs_write_locked(dk, key1_on, sizeof(key1_on));
	dsim_dcs_write_locked(dk, &cmd, 1);
	dsim_dcs_write_locked(dk, key1_off, sizeof(key1_off));
	dk->display_on = on;
}

static void s6e3ha9_set_aor_locked(struct decon_kms *dk, int level)
{
	static const u8 key2_on[] = { 0xf0, 0x5a, 0x5a };
	static const u8 key2_off[] = { 0xf0, 0xa5, 0xa5 };
	static const u8 gamma_upd[] = { 0xf7, 0x03 };
	u32 aor;
	u8 b1[3];

	if (!dk->dsim)
		return;

	level = clamp(level, 1, S6E3HA9_MAX_BRIGHTNESS);
	/* Quadratic curve so low slider values reach dark-room dimness */
	aor = S6E3HA9_AOR_DIMMEST -
	      (u32)((u64)(S6E3HA9_AOR_DIMMEST - S6E3HA9_AOR_BRIGHTEST) *
		    level * level / (S6E3HA9_MAX_BRIGHTNESS * S6E3HA9_MAX_BRIGHTNESS));
	b1[0] = 0xb1;
	b1[1] = aor >> 8;
	b1[2] = aor & 0xff;

	dsim_dcs_write_locked(dk, key2_on, sizeof(key2_on));
	dsim_dcs_write_locked(dk, b1, sizeof(b1));
	dsim_dcs_write_locked(dk, gamma_upd, sizeof(gamma_upd));
	dsim_dcs_write_locked(dk, key2_off, sizeof(key2_off));
}

#ifdef CONFIG_TOUCHSCREEN_S6SY761
extern void s6sy761_set_display_power(bool on);
#else
static inline void s6sy761_set_display_power(bool on) {}
#endif

static int decon_bl_update_status(struct backlight_device *bl)
{
	struct decon_kms *dk = bl_get_data(bl);
	int level = backlight_get_brightness(bl);
	bool on = (level != 0);
	bool changed;

	mutex_lock(&dk->dsi_lock);
	changed = (dk->display_on != on);
	if (!on) {
		s6e3ha9_set_display_locked(dk, false);
	} else {
		s6e3ha9_set_display_locked(dk, true);
		s6e3ha9_set_aor_locked(dk, level);
	}
	mutex_unlock(&dk->dsi_lock);

	if (changed)
		s6sy761_set_display_power(on);
	return 0;
}

static const struct backlight_ops decon_bl_ops = {
	.update_status = decon_bl_update_status,
};

static void decon_trig_kick(struct decon_kms *dk, unsigned int frames)
{
	unsigned long flags;

	spin_lock_irqsave(&dk->trig_lock, flags);
	dk->trig_frames = max(dk->trig_frames, frames);
	if (dk->trig_masked && !dk->sleeping) {
		rmw(dk->decon, DECON_HW_SW_TRIG_CONTROL,
		    DECON_HW_TRIG_MASK_DECON, 0);
		dk->trig_masked = false;
	}
	spin_unlock_irqrestore(&dk->trig_lock, flags);
}

static void decon_trig_idle(struct decon_kms *dk)
{
	spin_lock(&dk->trig_lock);
	if (dk->trig_frames)
		dk->trig_frames--;
	if (READ_ONCE(psr) && !dk->trig_frames && !dk->trig_vblank &&
	    !dk->trig_masked &&
	    !readl(dk->decon + DECON_SHADOW_REG_UPDATE_REQ)) {
		rmw(dk->decon, DECON_HW_SW_TRIG_CONTROL,
		    DECON_HW_TRIG_MASK_DECON, DECON_HW_TRIG_MASK_DECON);
		dk->trig_masked = true;
	}
	spin_unlock(&dk->trig_lock);
}

static const s16 decon_h_coef_1to1[9][8] = {
	{  0,   0,   0, 512,   0,   0,   0,   0 },
	{ -2,   8, -25, 509,  30,  -9,   2,  -1 },
	{ -4,  14, -46, 499,  64, -19,   5,  -1 },
	{ -5,  20, -62, 482, 101, -30,   8,  -2 },
	{ -6,  23, -73, 458, 142, -41,  12,  -3 },
	{ -6,  25, -80, 429, 185, -53,  15,  -3 },
	{ -6,  26, -83, 395, 228, -63,  19,  -4 },
	{ -6,  25, -82, 357, 273, -71,  21,  -5 },
	{ -5,  23, -78, 316, 316, -78,  23,  -5 },
};

static const s16 decon_v_coef_1to1[9][4] = {
	{   0, 512,   0,   0 },
	{ -15, 508,  20,  -1 },
	{ -25, 495,  45,  -3 },
	{ -31, 473,  75,  -5 },
	{ -33, 443, 110,  -8 },
	{ -33, 408, 148, -11 },
	{ -31, 367, 190, -14 },
	{ -27, 324, 234, -19 },
	{ -23, 279, 279, -23 },
};

static inline struct decon_plane *to_decon_plane(struct drm_plane *p)
{
	return container_of(p, struct decon_plane, base);
}

static void decon_init_channel(struct decon_kms *dk, struct decon_plane *dp)
{
	int i, j, k;

	if (!dp->present)
		return;

	if (dp->idma) {
		writel(IDMA_ALL_IRQ_CLEAR | IDMA_ALL_IRQ_MASK,
		       dp->idma + IDMA_IRQ);
		rmw(dp->idma, IDMA_ENABLE, IDMA_SRAM_CLOCK_GATE_EN, 0);
		writel(0, dp->idma + IDMA_DYNAMIC_GATING_EN);
		writel(IDMA_OUT_FRAME_ALPHA_MAX, dp->idma + IDMA_OUT_CON);
	}

	if (dp->dpp) {
		writel(DPP_ALL_IRQ_CLEAR | DPP_ALL_IRQ_MASK,
		       dp->dpp + DPP_IRQ);
		rmw(dp->dpp, DPP_ENABLE, DPP_ALL_CLOCK_GATE_MASK, 0);
		writel(0, dp->dpp + DPP_DYNAMIC_GATING_EN);
		writel(1, dp->dpp + DPP_LINECNT_CON);

		if (dp->has_scaler) {
			writel(DPP_RATIO_1TO1, dp->dpp + DPP_MAIN_H_RATIO);
			writel(DPP_RATIO_1TO1, dp->dpp + DPP_MAIN_V_RATIO);
			for (i = 0; i < 9; i++) {
				for (j = 0; j < 8; j++)
					for (k = 0; k < 2; k++)
						writel((u16)decon_h_coef_1to1[i][j],
						       dp->dpp + DPP_H_COEF(i, j, k));
				for (j = 0; j < 4; j++)
					for (k = 0; k < 2; k++)
						writel((u16)decon_v_coef_1to1[i][j],
						       dp->dpp + DPP_V_COEF(i, j, k));
			}
		}
	}
}

static void decon_init_all_channels(struct decon_kms *dk, bool include_ch0)
{
	unsigned int i;

	if (dk->idma_com) {
		writel(DPU_DMA_QOS_DEFAULT, dk->idma_com + DPU_DMA_QOS_LUT07_00);
		writel(DPU_DMA_QOS_DEFAULT, dk->idma_com + DPU_DMA_QOS_LUT15_08);
	}

	for (i = include_ch0 ? 0 : 1; i < DECON_NR_WINDOWS; i++)
		decon_init_channel(dk, &dk->planes[i]);
}

static void decon_apply_win_cfg(struct decon_kms *dk, unsigned int win,
				const struct decon_win_cfg *cfg)
{
	struct decon_plane *dp = &dk->planes[cfg->ch_id];

	if (!dp->present || !dp->idma)
		return;

	if (cfg->afbc) {
		if (dk->idma_com)
			writel(DPU_DMA_INIT_RCV_NUM,
			       dk->idma_com + DPU_DMA_RECOVERY_NUM_CTRL);
		writel(IDMA_RECOVERY_EN, dp->idma + IDMA_RECOVERY_CTRL);
		writel(cfg->base, dp->idma + IDMA_IN_BASE_ADDR_C);
	} else {
		writel(0, dp->idma + IDMA_RECOVERY_CTRL);
		writel(cfg->base_c, dp->idma + IDMA_IN_BASE_ADDR_C);
	}

	writel(cfg->in_con, dp->idma + IDMA_IN_CON);
	writel(cfg->src_offset, dp->idma + IDMA_SRC_OFFSET);
	writel(cfg->src_size, dp->idma + IDMA_SRC_SIZE);
	writel(cfg->img_size, dp->idma + IDMA_IMG_SIZE);
	writel(cfg->base, dp->idma + IDMA_IN_BASE_ADDR_Y);

	if (dp->dpp) {
		writel(cfg->dpp_img_size ? cfg->dpp_img_size : cfg->img_size,
		       dp->dpp + DPP_IMG_SIZE);
		writel(cfg->dpp_in_con, dp->dpp + DPP_IN_CON);
		if (dp->has_scaler) {
			writel(cfg->scaled_size ? cfg->scaled_size : cfg->img_size,
			       dp->dpp + DPP_SCALED_IMG_SIZE);
			writel(cfg->h_ratio ? cfg->h_ratio : DPP_RATIO_1TO1,
			       dp->dpp + DPP_MAIN_H_RATIO);
			writel(cfg->v_ratio ? cfg->v_ratio : DPP_RATIO_1TO1,
			       dp->dpp + DPP_MAIN_V_RATIO);
		}
	}

	writel(cfg->win_ctrl0, dk->decon + DECON_WIN_CONTROL_0(win));
	writel(cfg->win_ctrl1, dk->decon + DECON_WIN_CONTROL_1(win));
	writel(cfg->win_start, dk->decon + DECON_WIN_START_POS(win));
	writel(cfg->win_end, dk->decon + DECON_WIN_END_POS(win));
	writel(0, dk->decon + DECON_WIN_START_TIME_CTRL(win));

	if (cfg->afbc) {
		u32 idma_irq = readl(dp->idma + IDMA_IRQ);

		if (idma_irq & (IDMA_IRQ_AFBC_CONFLICT | IDMA_IRQ_AFBC_TIMEOUT |
				IDMA_IRQ_RECOVERY_START)) {
			drm_warn_once(&dk->drm,
				      "IDMA%u AFBC error irq=0x%08x cfg_err=0x%08x\n",
				      dp->ch_id, idma_irq,
				      readl(dp->idma + IDMA_CFG_ERR_STATE));
			writel(idma_irq, dp->idma + IDMA_IRQ);
		}
	}
}

static void decon_scanout_boot_fb(struct decon_kms *dk)
{
	struct decon_win_cfg cfg = {
		.enabled = true,
		.ch_id = 0,
		.base = dk->boot_base,
		.in_con = dk->boot_in_con & ~IDMA_AFBC_EN,
		.src_size = dk->boot_src_size,
		.src_offset = 0,
		.img_size = (dk->height << 16) | dk->width,
		.dpp_in_con = 0,
		.win_ctrl0 = (0xffU << 24) | (0xffU << 16) | (0x1U << 8) | 0x2U,
		.win_ctrl1 = 0,
		.win_start = 0,
		.win_end = ((dk->height - 1) << 16) | (dk->width - 1),
		.afbc = false,
	};
	u32 val;

	if (readl_poll_timeout(dk->decon + DECON_SHADOW_REG_UPDATE_REQ, val,
			       !val, 100, 50000))
		drm_warn_once(&dk->drm, "shadow update stuck: 0x%08x\n", val);

	memset(dk->cur_wins, 0, sizeof(dk->cur_wins));
	dk->cur_wins[dk->win] = cfg;
	dk->cur_path0 = BIT(4 * dk->win);
	dk->cur_path1 = 0;

	decon_apply_win_cfg(dk, dk->win, &cfg);
	writel(dk->cur_path1, dk->decon + DECON_DATA_PATH_CONTROL_1);
	writel(dk->cur_path0, dk->decon + DECON_DATA_PATH_CONTROL_0);
	writel(DECON_SHADOW_ALL_WINS, dk->decon + DECON_SHADOW_REG_UPDATE_REQ);
	writel(DECON_SHADOW_GLOBAL | DECON_SHADOW_ALL_WINS,
	       dk->decon + DECON_SHADOW_REG_UPDATE_REQ);
}

static u32 decon_idma_format(u32 fourcc)
{
	/*
	 * Android minigbm (gralloc.universal9820.so) labels RGBA_8888/RGBX_8888
	 * buffers as DRM_FORMAT_ARGB8888/XRGB8888; swap R<->B in IDMA
	 * hardware at zero CPU cost.
	 */
	switch (fourcc) {
	case DRM_FORMAT_ARGB8888:
		return IDMA_FMT_ABGR8888;
	case DRM_FORMAT_ABGR8888:
		return IDMA_FMT_ARGB8888;
	case DRM_FORMAT_XBGR8888:
		return IDMA_FMT_XRGB8888;
	case DRM_FORMAT_NV12:
		return IDMA_FMT_YUV420_2P;
	case DRM_FORMAT_NV21:
		return IDMA_FMT_YVU420_2P;
	case DRM_FORMAT_XRGB8888:
	default:
		return IDMA_FMT_XBGR8888;
	}
}

static u32 decon_idma_rotation(unsigned int rot)
{
	switch (rot) {
	case DRM_MODE_ROTATE_0 | DRM_MODE_REFLECT_X:
		return 1;
	case DRM_MODE_ROTATE_0 | DRM_MODE_REFLECT_Y:
		return 2;
	case DRM_MODE_ROTATE_180:
		return 3;
	case DRM_MODE_ROTATE_90:
		return 4;
	case DRM_MODE_ROTATE_90 | DRM_MODE_REFLECT_X:
		return 5;
	case DRM_MODE_ROTATE_90 | DRM_MODE_REFLECT_Y:
		return 6;
	case DRM_MODE_ROTATE_270:
		return 7;
	default:
		return 0;
	}
}

static bool decon_plane_format_mod_supported(struct drm_plane *plane,
					     u32 format, u64 modifier)
{
	struct decon_plane *dp = to_decon_plane(plane);

	if (modifier == DRM_FORMAT_MOD_LINEAR)
		return true;
	if (dp->has_afbc && modifier == DECON_AFBC_MODIFIER &&
	    format != DRM_FORMAT_NV12 && format != DRM_FORMAT_NV21)
		return true;
	return false;
}

static int decon_plane_atomic_check(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	struct drm_plane_state *plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct decon_plane *dp = to_decon_plane(plane);
	struct drm_crtc_state *crtc_state;
	struct drm_framebuffer *fb = plane_state->fb;
	int min_scale = dp->has_scaler ? 0x2000 : DRM_PLANE_NO_SCALING;
	int max_scale = dp->has_scaler ? 0x20000 : DRM_PLANE_NO_SCALING;
	bool is_yuv;
	u32 src_x, src_y, src_w, src_h;
	int ret;

	if (!plane_state->crtc || !fb)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, plane_state->crtc);
	if (!crtc_state)
		return -EINVAL;

	ret = drm_atomic_helper_check_plane_state(plane_state, crtc_state,
						  min_scale, max_scale,
						  true, true);
	if (ret || !plane_state->visible)
		return ret;

	src_x = plane_state->src.x1 >> 16;
	src_y = plane_state->src.y1 >> 16;
	src_w = drm_rect_width(&plane_state->src) >> 16;
	src_h = drm_rect_height(&plane_state->src) >> 16;
	is_yuv = (fb->format->format == DRM_FORMAT_NV12 ||
		  fb->format->format == DRM_FORMAT_NV21);

	if (src_w < 16 || src_h < 16)
		return -EINVAL;

	if (is_yuv) {
		if (!dp->has_yuv || fb->modifier != DRM_FORMAT_MOD_LINEAR ||
		    (src_w & ~1U) < 16 || (src_h & ~1U) < 16 ||
		    fb->pitches[0] > 0xffff)
			return -EINVAL;
		return 0;
	}

	if (fb->pitches[0] % 4 || fb->pitches[0] / 4 > 0xffff)
		return -EINVAL;

	if (fb->modifier == DECON_AFBC_MODIFIER) {
		if (!dp->has_afbc || src_x || src_y ||
		    plane_state->rotation != DRM_MODE_ROTATE_0 ||
		    !IS_ALIGNED(fb->pitches[0] / 4, 16))
			return -EINVAL;
	} else if (fb->modifier != DRM_FORMAT_MOD_LINEAR) {
		return -EINVAL;
	}

	return 0;
}

static void decon_plane_atomic_update(struct drm_plane *plane,
				      struct drm_atomic_commit *state)
{
	/* All active planes are programmed and latched together in crtc atomic_flush */
}

static const struct drm_plane_helper_funcs decon_plane_helper_funcs = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = decon_plane_atomic_check,
	.atomic_update = decon_plane_atomic_update,
};

static const struct drm_plane_funcs decon_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
	.format_mod_supported = decon_plane_format_mod_supported,
};

static void decon_build_win_blend(const struct drm_plane_state *st,
				  unsigned int win, bool has_pixel_alpha,
				  u32 *ctrl0, u32 *ctrl1)
{
	u8 alpha = st->alpha >> 8;
	bool use_plane_alpha = (alpha < 0xff);
	u16 blend = st->pixel_blend_mode;
	u32 func = 0x1; /* PD_FUNC_COPY */
	u32 c1 = 0;
	u8 a0 = 0xff, a1 = 0xff;

	if (win > 0 && (blend != DRM_MODE_BLEND_PIXEL_NONE || use_plane_alpha)) {
		if (blend == DRM_MODE_BLEND_COVERAGE) {
			if (use_plane_alpha) {
				func = 0xd;
				a0 = alpha;
				a1 = 0x00;
				c1 = 0x0a0b0a0b;
			} else if (has_pixel_alpha) {
				func = 0xd;
				c1 = 0x02030203;
			}
		} else {
			/* PREMULTI or PIXEL_NONE with plane alpha */
			if (use_plane_alpha) {
				func = 0xd;
				a0 = alpha;
				a1 = 0x00;
				c1 = 0x060b060b;
			} else if (has_pixel_alpha) {
				func = 0xd;
				c1 = 0x01030103;
			}
		}
	}

	*ctrl0 = ((u32)a1 << 24) | ((u32)a0 << 16) | (func << 8) | 0x2U;
	*ctrl1 = c1;
}

static void decon_crtc_atomic_flush(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct decon_kms *dk = to_decon(crtc->dev);
	struct drm_pending_vblank_event *event;
	u32 path0 = 0, path1 = 0, val;
	unsigned long flags;
	unsigned int i;

	if (readl_poll_timeout(dk->decon + DECON_SHADOW_REG_UPDATE_REQ, val,
			       !val, 100, 50000))
		drm_warn_once(&dk->drm, "shadow update stuck: 0x%08x\n", val);

	memset(dk->cur_wins, 0, sizeof(dk->cur_wins));

	for (i = 0; i < DECON_NR_WINDOWS; i++) {
		struct decon_plane *dp = &dk->planes[i];
		struct drm_plane_state *pst;
		struct drm_framebuffer *fb;
		struct decon_win_cfg cfg = { 0 };
		dma_addr_t addr;
		unsigned int win;
		u32 src_x, src_y, src_w, src_h;
		u32 dst_x, dst_y, dst_w, dst_h;
		u32 fmt, rot_val, dpp_w, dpp_h;
		bool is_yuv;

		if (!dp->present)
			continue;

		pst = dp->base.state;
		if (!pst || pst->crtc != crtc || !pst->fb || !pst->visible)
			continue;

		struct drm_gem_dma_object *obj0, *obj1;

		fb = pst->fb;
		win = min_t(unsigned int, pst->normalized_zpos, DECON_NR_WINDOWS - 1);
		obj0 = drm_fb_dma_get_gem_obj(fb, 0);
		if (!obj0)
			continue;
		addr = obj0->dma_addr + fb->offsets[0];
		fmt = decon_idma_format(fb->format->format);
		is_yuv = (fb->format->format == DRM_FORMAT_NV12 ||
			  fb->format->format == DRM_FORMAT_NV21);
		rot_val = decon_idma_rotation(pst->rotation);
		src_x = pst->src.x1 >> 16;
		src_y = pst->src.y1 >> 16;
		src_w = drm_rect_width(&pst->src) >> 16;
		src_h = drm_rect_height(&pst->src) >> 16;
		if (is_yuv) {
			src_x &= ~1U;
			src_y &= ~1U;
			src_w &= ~1U;
			src_h &= ~1U;
		}
		dst_x = pst->dst.x1;
		dst_y = pst->dst.y1;
		dst_w = drm_rect_width(&pst->dst);
		dst_h = drm_rect_height(&pst->dst);
		dpp_w = (rot_val >= 4) ? src_h : src_w;
		dpp_h = (rot_val >= 4) ? src_w : src_h;

		cfg.enabled = true;
		cfg.ch_id = dp->ch_id;
		cfg.base = lower_32_bits(addr);
		obj1 = is_yuv ? drm_fb_dma_get_gem_obj(fb, 1) : NULL;
		cfg.base_c = obj1 ? lower_32_bits(obj1->dma_addr + fb->offsets[1]) : 0;
		cfg.afbc = (fb->modifier == DECON_AFBC_MODIFIER);
		cfg.in_con = (dp->default_in_con & ~(IDMA_IMG_FORMAT |
			      IDMA_ROTATION_MASK | IDMA_AFBC_EN | IDMA_BLOCK_EN)) |
			     FIELD_PREP(IDMA_IMG_FORMAT, fmt) |
			     FIELD_PREP(IDMA_ROTATION_MASK, rot_val) |
			     (cfg.afbc ? IDMA_AFBC_EN : 0);
		cfg.src_offset = (src_y << 16) | src_x;
		cfg.src_size = ((cfg.afbc ? ALIGN(fb->height, 16) : fb->height) << 16) |
			       (is_yuv ? fb->pitches[0] : (fb->pitches[0] / 4));
		cfg.img_size = (src_h << 16) | src_w;
		cfg.dpp_img_size = (dpp_h << 16) | dpp_w;
		cfg.scaled_size = (dst_h << 16) | dst_w;
		cfg.h_ratio = dp->has_scaler ?
			      (u32)div_u64((u64)dpp_w << 20, dst_w) : DPP_RATIO_1TO1;
		cfg.v_ratio = dp->has_scaler ?
			      (u32)div_u64((u64)dpp_h << 20, dst_h) : DPP_RATIO_1TO1;
		cfg.dpp_in_con = is_yuv ? DPP_IMG_FORMAT_YUV420_8P :
				 (fb->format->has_alpha ? DPP_ALPHA_SEL : 0);
		decon_build_win_blend(pst, win, fb->format->has_alpha,
				      &cfg.win_ctrl0, &cfg.win_ctrl1);
		cfg.win_start = (dst_y << 16) | dst_x;
		cfg.win_end = ((dst_y + dst_h - 1) << 16) | (dst_x + dst_w - 1);

		dk->cur_wins[win] = cfg;
		decon_apply_win_cfg(dk, win, &cfg);
		path0 |= BIT(4 * win);
		path1 |= (dp->ch_id & 0x7U) << (4 * win);
	}

	if (path0 || crtc->state->active) {
		dk->cur_path0 = path0;
		dk->cur_path1 = path1;
		writel(path1, dk->decon + DECON_DATA_PATH_CONTROL_1);
		writel(path0, dk->decon + DECON_DATA_PATH_CONTROL_0);
		writel(DECON_SHADOW_ALL_WINS,
		       dk->decon + DECON_SHADOW_REG_UPDATE_REQ);
		writel(DECON_SHADOW_GLOBAL | DECON_SHADOW_ALL_WINS,
		       dk->decon + DECON_SHADOW_REG_UPDATE_REQ);
		if (path0)
			decon_trig_kick(dk, 2);
	}

	event = crtc->state->event;
	if (!event)
		return;
	crtc->state->event = NULL;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (drm_crtc_vblank_get(crtc) == 0)
		drm_crtc_arm_vblank_event(crtc, event);
	else
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static void decon_crtc_atomic_enable(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct decon_kms *dk = to_decon(crtc->dev);
	const struct drm_vblank_crtc_config config = {
		.offdelay_ms = 5000,
		.disable_immediate = true,
	};

	drm_crtc_vblank_on_config(crtc, &config);
	if (dk->dsim) {
		mutex_lock(&dk->dsi_lock);
		s6e3ha9_set_display_locked(dk, true);
		if (dk->bl)
			s6e3ha9_set_aor_locked(dk, backlight_get_brightness(dk->bl));
		mutex_unlock(&dk->dsi_lock);
	}
	s6sy761_set_display_power(true);
}

static void decon_crtc_atomic_disable(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	struct decon_kms *dk = to_decon(crtc->dev);

	drm_crtc_vblank_off(crtc);
	if (dk->dsim) {
		mutex_lock(&dk->dsi_lock);
		s6e3ha9_set_display_locked(dk, false);
		mutex_unlock(&dk->dsi_lock);
	}
	memset(dk->boot_fb, 0, (size_t)dk->width * dk->height * 4);
	wmb();
	decon_scanout_boot_fb(dk);
	decon_trig_kick(dk, 2);
	s6sy761_set_display_power(false);
	exynos9820_sleep_defer_ms(2500);
}

static int decon_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct decon_kms *dk = to_decon(crtc->dev);
	unsigned long flags;

	spin_lock_irqsave(&dk->trig_lock, flags);
	dk->trig_vblank = true;
	spin_unlock_irqrestore(&dk->trig_lock, flags);
	decon_trig_kick(dk, 1);
	return 0;
}

static void decon_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct decon_kms *dk = to_decon(crtc->dev);
	unsigned long flags;

	spin_lock_irqsave(&dk->trig_lock, flags);
	dk->trig_vblank = false;
	spin_unlock_irqrestore(&dk->trig_lock, flags);
}

static const struct drm_crtc_helper_funcs decon_crtc_helper_funcs = {
	.atomic_flush = decon_crtc_atomic_flush,
	.atomic_enable = decon_crtc_atomic_enable,
	.atomic_disable = decon_crtc_atomic_disable,
};

static const struct drm_crtc_funcs decon_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = decon_crtc_enable_vblank,
	.disable_vblank = decon_crtc_disable_vblank,
};

static const struct drm_encoder_funcs decon_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static const u32 decon_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
};

static const u32 decon_yuv_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
};

static int decon_connector_get_modes(struct drm_connector *connector)
{
	struct decon_kms *dk = to_decon(connector->dev);
	struct drm_display_mode *mode;

	mode = drm_mode_create(connector->dev);
	if (!mode)
		return 0;

	mode->hdisplay = dk->width;
	mode->hsync_start = dk->width + 16;
	mode->hsync_end = dk->width + 32;
	mode->htotal = dk->width + 48;
	mode->vdisplay = dk->height;
	mode->vsync_start = dk->height + 8;
	mode->vsync_end = dk->height + 16;
	mode->vtotal = dk->height + 24;
	mode->clock = DIV_ROUND_CLOSEST((u64)mode->htotal * mode->vtotal * 60, 1000);
	mode->width_mm = dk->width_mm;
	mode->height_mm = dk->height_mm;
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(mode);

	connector->display_info.width_mm = dk->width_mm;
	connector->display_info.height_mm = dk->height_mm;
	drm_mode_probed_add(connector, mode);
	return 1;
}

static const struct drm_connector_helper_funcs decon_connector_helper_funcs = {
	.get_modes = decon_connector_get_modes,
};

static const struct drm_connector_funcs decon_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static irqreturn_t decon_irq(int irq, void *data)
{
	struct decon_kms *dk = data;
	u32 pend = readl(dk->decon + DECON_INTERRUPT_PENDING);

	if (!(pend & DECON_INT_FRAME_START))
		return IRQ_NONE;
	writel(pend, dk->decon + DECON_INTERRUPT_PENDING);

	drm_crtc_handle_vblank(&dk->crtc);
	decon_trig_idle(dk);
	return IRQ_HANDLED;
}

static const struct drm_mode_config_funcs decon_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_DMA_FOPS(decon_fops);

static const struct drm_driver decon_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	/* "simpledrm" matches our Android minigbm gralloc.universal9820.so backend */
	.name = "simpledrm",
	.desc = "Exynos 9820 DECON handover",
	.major = 1,
	.minor = 0,
	.fops = &decon_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static int decon_check_handover(struct decon_kms *dk)
{
	struct device *dev = dk->drm.dev;
	u32 ctrl, trig, path0, path1, size;
	unsigned int w, nwin = 0;

	ctrl = readl(dk->decon + DECON_GLOBAL_CONTROL);
	trig = readl(dk->decon + DECON_HW_SW_TRIG_CONTROL);
	path0 = readl(dk->decon + DECON_DATA_PATH_CONTROL_0);
	path1 = readl(dk->decon + DECON_DATA_PATH_CONTROL_1);

	if ((ctrl & DECON_GLOBAL_RUN) != DECON_GLOBAL_RUN ||
	    (trig & (DECON_HW_TRIG_EN | DECON_HW_TRIG_MASK_DECON)) !=
	    DECON_HW_TRIG_EN) {
		dev_err(dev, "DECON not running continuously (0x%08x 0x%08x)\n",
			ctrl, trig);
		return -ENODEV;
	}

	for (w = 0; w < DECON_NR_WINDOWS; w++) {
		if (path0 & BIT(4 * w)) {
			dk->win = w;
			nwin++;
		}
	}
	if (nwin != 1 || ((path1 >> (4 * dk->win)) & 7) != 0) {
		dev_err(dev, "expected one window on GF0 (0x%08x 0x%08x)\n",
			path0, path1);
		return -ENODEV;
	}

	size = readl(dk->decon + DECON_BLENDER_BG_IMAGE_SIZE_0);
	dk->width = size & 0xffff;
	dk->height = size >> 16;
	dk->boot_in_con = readl(dk->idma + IDMA_IN_CON);
	dk->boot_src_size = readl(dk->idma + IDMA_SRC_SIZE);
	dk->boot_base = readl(dk->idma + IDMA_IN_BASE_ADDR_Y);

	if (dk->width < 640 || dk->height < 480 ||
	    readl(dk->idma + IDMA_IMG_SIZE) != size) {
		dev_err(dev, "unexpected boot scanout (size 0x%08x img 0x%08x IN_CON 0x%08x)\n",
			size, readl(dk->idma + IDMA_IMG_SIZE), dk->boot_in_con);
		return -ENODEV;
	}

	dev_info(dev, "taking over %ux%u window %u, GF0 at 0x%08x (IN_CON 0x%08x)\n",
		 dk->width, dk->height, dk->win, dk->boot_base, dk->boot_in_con);
	return 0;
}

static bool decon_frame_running(struct decon_kms *dk)
{
	return !(readl(dk->decon + DECON_GLOBAL_CONTROL) & DECON_GC_IDLE_STATUS) ||
	       (readl(dk->decon + DECON_INTERRUPT_PENDING) & DECON_INT_FRAME_START);
}

static void decon_save_range(void __iomem *base, u32 start, u32 end,
			     struct decon_reg_val *dst, unsigned int *cnt,
			     unsigned int max_cnt,
			     bool (*skip_fn)(u32 off))
{
	u32 off, val;

	for (off = start; off <= end; off += 4) {
		if (skip_fn && skip_fn(off))
			continue;
		val = readl(base + off);
		if (!val)
			continue;
		if (*cnt < max_cnt) {
			dst[*cnt].off = off;
			dst[*cnt].val = val;
			(*cnt)++;
		}
	}
}

static bool skip_dsim_reg(u32 off)
{
	switch (off) {
	case DSIM_SWRST:
	case DSIM_CLK_CTRL:
	case DSIM_CONFIG:
	case DSIM_INTSRC:
	case DSIM_PKTHDR:
	case DSIM_PAYLOAD:
	case DSIM_RXFIFO:
	case DSIM_FIFOCTRL:
		return true;
	default:
		return false;
	}
}

static bool skip_dphy_reg(u32 off)
{
	return off == DSIM_PHY_PLL_STAT0;
}

static bool skip_idma_reg(u32 off)
{
	/* Skip SW_RESET / IRQ status at 0x0000..0x0004 */
	return off <= 0x0004;
}

static bool skip_decon_reg(u32 off)
{
	if (off == DECON_GLOBAL_CONTROL ||
	    off == DECON_INTERRUPT_PENDING ||
	    off == 0x0050 || /* EXTRA_INTERRUPT_PENDING */
	    off == DECON_SHADOW_REG_UPDATE_REQ ||
	    off == DECON_HW_SW_TRIG_CONTROL ||
	    (off >= 0x0280 && off <= 0x02a4)) /* CRC / FRAME_COUNT */
		return true;
	return false;
}

static void decon_snapshot_boot_state(struct decon_kms *dk)
{
	struct device *dev = dk->drm.dev;
	unsigned int i;

	if (!dk->pmu || !dk->disp_ss || !dk->dphy_top || !dk->dphy ||
	    !dk->dsim || !dk->idma_com || !dk->dpp_gf0) {
		dev_info(dev, "S2R snapshot skipped (missing optional DPU blocks)\n");
		return;
	}

	dk->saved_decon_gctl = readl(dk->decon + DECON_GLOBAL_CONTROL);
	dk->saved_decon_trig = readl(dk->decon + DECON_HW_SW_TRIG_CONTROL);
	dk->saved_dsim_clk = readl(dk->dsim + DSIM_CLK_CTRL);
	dk->saved_dsim_cfg = readl(dk->dsim + DSIM_CONFIG);

	for (i = 0; i < DPHY_TOP_SAVED_WORDS; i++)
		dk->saved_dphy_top[i] = readl(dk->dphy_top + i * 4);

	decon_save_range(dk->dphy, 0x0100, 0x0120, dk->saved_dphy, &dk->nr_saved_dphy,
			 DPHY_MAX_SAVED_REGS, skip_dphy_reg);
	decon_save_range(dk->dphy, 0x0300, 0x0354, dk->saved_dphy, &dk->nr_saved_dphy,
			 DPHY_MAX_SAVED_REGS, skip_dphy_reg);
	for (i = 0; i < 4; i++)
		decon_save_range(dk->dphy, 0x0400 + i * 0x100, 0x0444 + i * 0x100,
				 dk->saved_dphy, &dk->nr_saved_dphy,
				 DPHY_MAX_SAVED_REGS, skip_dphy_reg);

	decon_save_range(dk->dsim, 0x0000, 0x02fc, dk->saved_dsim, &dk->nr_saved_dsim,
			 DSIM_MAX_SAVED_REGS, skip_dsim_reg);
	decon_save_range(dk->idma_com, 0x0000, 0x010c, dk->saved_idma_com,
			 &dk->nr_saved_idma_com, IDMA_MAX_SAVED_REGS, NULL);
	decon_save_range(dk->dpp_gf0, 0x0000, 0x00fc, dk->saved_dpp_gf0,
			 &dk->nr_saved_dpp_gf0, IDMA_MAX_SAVED_REGS, skip_idma_reg);
	decon_save_range(dk->idma, 0x0000, 0x00fc, dk->saved_idma,
			 &dk->nr_saved_idma, IDMA_MAX_SAVED_REGS, skip_idma_reg);

	decon_save_range(dk->decon, 0x0000, 0x027c, dk->saved_decon, &dk->nr_saved_decon,
			 DECON_MAX_SAVED_REGS, skip_decon_reg);
	decon_save_range(dk->decon, 0x1000, 0x15fc, dk->saved_decon, &dk->nr_saved_decon,
			 DECON_MAX_SAVED_REGS, skip_decon_reg);
	decon_save_range(dk->decon, 0x2000, 0x24fc, dk->saved_decon, &dk->nr_saved_decon,
			 DECON_MAX_SAVED_REGS, skip_decon_reg);
	decon_save_range(dk->decon, 0x4000, 0x41fc, dk->saved_decon, &dk->nr_saved_decon,
			 DECON_MAX_SAVED_REGS, skip_decon_reg);
	decon_save_range(dk->decon, 0x5000, 0x51fc, dk->saved_decon, &dk->nr_saved_decon,
			 DECON_MAX_SAVED_REGS, skip_decon_reg);

	dk->has_snapshot = true;
	dev_info(dev, "S2R snapshot saved: dphy=%u dsim=%u idma_com=%u dpp=%u idma=%u decon=%u\n",
		 dk->nr_saved_dphy, dk->nr_saved_dsim, dk->nr_saved_idma_com,
		 dk->nr_saved_dpp_gf0, dk->nr_saved_idma, dk->nr_saved_decon);
}

static void decon_restore_cold(struct decon_kms *dk)
{
	struct device *dev = dk->drm.dev;
	unsigned int i;
	u32 val;

	if (!dk->has_snapshot)
		return;

	dev_info(dev, "BLK_DPU lost state across SYS_SLEEP, replaying S-Boot display pipeline\n");

	/* 1. Release PMU MIPI D-PHY isolation */
	regmap_update_bits(dk->pmu, PMU_MIPI_PHY_M4S0_CTRL, BIT(0), BIT(0));
	regmap_update_bits(dk->pmu, PMU_MIPI_PHY_M4S4_TOP_CTRL, BIT(0), BIT(0));

	/* 2. SYSREG_DPU controls D-PHY reset */
	rmw(dk->disp_ss, DISP_DPU_MIPI_PHY_CON, DISP_SEL_RESET_DPHY_M4S0, 0);

	/* 3. DSIM0 OSC clock + SW reset */
	rmw(dk->dsim, DSIM_CLK_CTRL, DSIM_CLK_CTRL_CLOCK_SEL, 0);
	writel(DSIM_SWRST_RESET, dk->dsim + DSIM_SWRST);
	if (readl_poll_timeout(dk->dsim + DSIM_SWRST, val, !(val & DSIM_SWRST_RESET),
			       10, 10000))
		dev_warn(dev, "DSIM0 SW reset timeout (0x%08x)\n", val);

	writel(dk->saved_dsim_cfg, dk->dsim + DSIM_CONFIG);
	writel(dk->saved_dsim_clk & ~(DSIM_CLK_CTRL_CLOCK_SEL | DSIM_CLK_CTRL_TX_REQUEST_HSCLK),
	       dk->dsim + DSIM_CLK_CTRL);

	/* 4. Assert D-PHY module reset */
	rmw(dk->disp_ss, DISP_DPU_MIPI_PHY_CON, DISP_M_RESETN_M4S4_MODULE, 0);

	/* 5. Restore D-PHY BIAS and M4S0 (with PLL_EN & PHY_ENABLE masked off first) */
	for (i = 0; i < DPHY_TOP_SAVED_WORDS; i++)
		writel(dk->saved_dphy_top[i], dk->dphy_top + i * 4);

	for (i = 0; i < dk->nr_saved_dphy; i++) {
		u32 off = dk->saved_dphy[i].off;
		u32 v = dk->saved_dphy[i].val;

		if (off == DSIM_PHY_PLL_CON0)
			v &= ~DSIM_PHY_PLL_EN;
		else if (off == DSIM_PHY_MC_GNR_CON0 ||
			 off == DSIM_PHY_MD_GNR_CON0(0) ||
			 off == DSIM_PHY_MD_GNR_CON0(1) ||
			 off == DSIM_PHY_MD_GNR_CON0(2) ||
			 off == DSIM_PHY_MD_GNR_CON0(3))
			v &= ~(DSIM_PHY_PHY_ENABLE | DSIM_PHY_PHY_READY);
		writel(v, dk->dphy + off);
	}

	/* Enable D-PHY PLL and wait for lock */
	rmw(dk->dphy, DSIM_PHY_PLL_CON0, DSIM_PHY_PLL_EN, DSIM_PHY_PLL_EN);
	if (readl_poll_timeout(dk->dphy + DSIM_PHY_PLL_STAT0, val,
			       val & DSIM_PHY_PLL_LOCK, 10, 10000))
		dev_warn(dev, "D-PHY PLL lock timeout (0x%08x)\n", val);

	/* Enable clock + 4 data lanes and wait for PHY_READY */
	rmw(dk->dphy, DSIM_PHY_MC_GNR_CON0, DSIM_PHY_PHY_ENABLE, DSIM_PHY_PHY_ENABLE);
	if (readl_poll_timeout(dk->dphy + DSIM_PHY_MC_GNR_CON0, val,
			       val & DSIM_PHY_PHY_READY, 10, 10000))
		dev_warn(dev, "D-PHY MC ready timeout (0x%08x)\n", val);
	for (i = 0; i < 4; i++) {
		u32 reg = DSIM_PHY_MD_GNR_CON0(i);

		rmw(dk->dphy, reg, DSIM_PHY_PHY_ENABLE, DSIM_PHY_PHY_ENABLE);
		if (readl_poll_timeout(dk->dphy + reg, val,
				       val & DSIM_PHY_PHY_READY, 10, 10000))
			dev_warn(dev, "D-PHY MD%u ready timeout (0x%08x)\n", i, val);
	}

	/* 6. Release D-PHY module reset */
	rmw(dk->disp_ss, DISP_DPU_MIPI_PHY_CON, DISP_M_RESETN_M4S4_MODULE,
	    DISP_M_RESETN_M4S4_MODULE);

	/* 7. Switch DSIM0 to word clock, replay remaining DSIM0 regs, enable HSCLK */
	rmw(dk->dsim, DSIM_CLK_CTRL, DSIM_CLK_CTRL_CLOCK_SEL, DSIM_CLK_CTRL_CLOCK_SEL);
	for (i = 0; i < dk->nr_saved_dsim; i++)
		writel(dk->saved_dsim[i].val, dk->dsim + dk->saved_dsim[i].off);
	writel(0xffffffff, dk->dsim + DSIM_INTSRC);
	writel(dk->saved_dsim_clk, dk->dsim + DSIM_CLK_CTRL);

	/* 8. Restore IDMA_COMMON, all IDMA/DPP channels, and active windows */
	for (i = 0; i < dk->nr_saved_idma_com; i++)
		writel(dk->saved_idma_com[i].val, dk->idma_com + dk->saved_idma_com[i].off);
	for (i = 0; i < dk->nr_saved_dpp_gf0; i++)
		writel(dk->saved_dpp_gf0[i].val, dk->dpp_gf0 + dk->saved_dpp_gf0[i].off);
	for (i = 0; i < dk->nr_saved_idma; i++)
		writel(dk->saved_idma[i].val, dk->idma + dk->saved_idma[i].off);
	decon_init_all_channels(dk, false);

	/* 9. Restore DECON0, active windows, clear stale IRQs, start DECON0 and latch */
	for (i = 0; i < dk->nr_saved_decon; i++)
		writel(dk->saved_decon[i].val, dk->decon + dk->saved_decon[i].off);
	for (i = 0; i < DECON_NR_WINDOWS; i++) {
		if (dk->cur_wins[i].enabled)
			decon_apply_win_cfg(dk, i, &dk->cur_wins[i]);
	}
	if (dk->cur_path0) {
		writel(dk->cur_path1, dk->decon + DECON_DATA_PATH_CONTROL_1);
		writel(dk->cur_path0, dk->decon + DECON_DATA_PATH_CONTROL_0);
	}
	writel(0xffffffff, dk->decon + DECON_INTERRUPT_PENDING);
	writel(dk->saved_decon_gctl & ~BIT(28), dk->decon + DECON_GLOBAL_CONTROL);
	writel(DECON_SHADOW_ALL_WINS, dk->decon + DECON_SHADOW_REG_UPDATE_REQ);
	writel(DECON_SHADOW_GLOBAL | DECON_SHADOW_ALL_WINS,
	       dk->decon + DECON_SHADOW_REG_UPDATE_REQ);
	if (readl_poll_timeout(dk->decon + DECON_GLOBAL_CONTROL, val,
			       val & BIT(4), 10, 20000))
		dev_warn(dev, "DECON0 run timeout (0x%08x)\n", val);

	/* Keep TE trigger masked until decon_pm_resume() unmasks it */
	writel(dk->saved_decon_trig | DECON_HW_TRIG_MASK_DECON,
	       dk->decon + DECON_HW_SW_TRIG_CONTROL);
	dk->trig_masked = true;
}

static int decon_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct decon_kms *dk;
	struct drm_device *drm;
	void __iomem *decon, *idma;
	u32 boot_base, size;
	int ret;

	decon = devm_platform_ioremap_resource_byname(pdev, "decon");
	if (IS_ERR(decon))
		return PTR_ERR(decon);
	idma = devm_platform_ioremap_resource_byname(pdev, "idma-gf0");
	if (IS_ERR(idma))
		return PTR_ERR(idma);

	/* Evict simpledrm BEFORE allocating our DRM minor so DECON gets card0. */
	size = readl(decon + DECON_BLENDER_BG_IMAGE_SIZE_0);
	boot_base = readl(idma + IDMA_IN_BASE_ADDR_Y);
	if ((size & 0xffff) >= 640 && (size >> 16) >= 480) {
		ret = aperture_remove_conflicting_devices(boot_base,
							  (size_t)(size & 0xffff) * (size >> 16) * 4,
							  decon_driver.name);
		if (ret)
			return ret;
	}

	dk = devm_drm_dev_alloc(dev, &decon_driver, struct decon_kms, drm);
	if (IS_ERR(dk))
		return PTR_ERR(dk);
	platform_set_drvdata(pdev, dk);
	spin_lock_init(&dk->trig_lock);
	mutex_init(&dk->dsi_lock);
	drm = &dk->drm;
	dk->decon = decon;
	dk->idma = idma;
	dk->dsim = devm_platform_ioremap_resource_byname(pdev, "dsim");
	if (IS_ERR(dk->dsim))
		dk->dsim = NULL;
	dk->disp_ss = devm_platform_ioremap_resource_byname(pdev, "disp-ss");
	if (IS_ERR(dk->disp_ss))
		dk->disp_ss = NULL;
	dk->dphy_top = devm_platform_ioremap_resource_byname(pdev, "dphy-top");
	if (IS_ERR(dk->dphy_top))
		dk->dphy_top = NULL;
	dk->dphy = devm_platform_ioremap_resource_byname(pdev, "dphy");
	if (IS_ERR(dk->dphy))
		dk->dphy = NULL;
	dk->idma_com = devm_platform_ioremap_resource_byname(pdev, "idma-com");
	if (IS_ERR(dk->idma_com))
		dk->idma_com = NULL;
	dk->dpp_gf0 = devm_platform_ioremap_resource_byname(pdev, "dpp-gf0");
	if (IS_ERR(dk->dpp_gf0))
		dk->dpp_gf0 = NULL;
	dk->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(dk->pmu))
		dk->pmu = NULL;
	dk->display_on = true;

	ret = decon_check_handover(dk);
	if (ret)
		return ret;
	decon_snapshot_boot_state(dk);

	/* Map all 6 IDMA/DPP hardware channels */
	for (unsigned int ch = 0; ch < DECON_NR_WINDOWS; ch++) {
		struct decon_plane *dp = &dk->planes[ch];

		dp->ch_id = ch;
		dp->has_afbc = decon_ch_descs[ch].has_afbc;
		dp->has_scaler = decon_ch_descs[ch].has_scaler;
		dp->has_yuv = decon_ch_descs[ch].has_yuv;
		dp->has_rot = decon_ch_descs[ch].has_rot;
		if (ch == 0) {
			dp->idma = dk->idma;
			dp->dpp = dk->dpp_gf0;
			dp->present = true;
			dp->default_in_con = dk->boot_in_con;
		} else {
			void __iomem *ch_idma = devm_platform_ioremap_resource_byname(
				pdev, decon_ch_descs[ch].idma_name);
			void __iomem *ch_dpp = devm_platform_ioremap_resource_byname(
				pdev, decon_ch_descs[ch].dpp_name);

			if (!IS_ERR(ch_idma) && !IS_ERR(ch_dpp)) {
				dp->idma = ch_idma;
				dp->dpp = ch_dpp;
				dp->present = true;
				dp->default_in_con = readl(ch_idma + IDMA_IN_CON);
			}
		}
	}
	decon_init_all_channels(dk, false);

	dk->cur_wins[dk->win] = (struct decon_win_cfg){
		.enabled = true,
		.ch_id = 0,
		.base = dk->boot_base,
		.in_con = dk->boot_in_con,
		.src_size = dk->boot_src_size,
		.img_size = (dk->height << 16) | dk->width,
		.win_ctrl0 = (0xffU << 24) | (0xffU << 16) | (0x1U << 8) | 0x2U,
		.win_end = ((dk->height - 1) << 16) | (dk->width - 1),
	};
	dk->cur_path0 = BIT(4 * dk->win);
	dk->cur_path1 = 0;

	dk->width_mm = 70;
	dk->height_mm = 147;
	of_property_read_u32(dev->of_node, "width-mm", &dk->width_mm);
	of_property_read_u32(dev->of_node, "height-mm", &dk->height_mm);

	dk->boot_fb = devm_memremap(dev, dk->boot_base,
				    (size_t)dk->width * dk->height * 4,
				    MEMREMAP_WC);
	if (IS_ERR(dk->boot_fb))
		return PTR_ERR(dk->boot_fb);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	if (device_iommu_mapped(dev)) {
		ret = devm_pm_runtime_enable(dev);
		if (ret)
			return ret;
		ret = pm_runtime_resume_and_get(dev);
		if (ret)
			return ret;
	}

	dk->irq = platform_get_irq(pdev, 0);
	if (dk->irq < 0)
		return dk->irq;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = 16;
	drm->mode_config.max_width = 4096;
	drm->mode_config.min_height = 16;
	drm->mode_config.max_height = 4096;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.normalize_zpos = true;
	drm->mode_config.funcs = &decon_mode_config_funcs;

	static const u64 afbc_modifiers[] = {
		DECON_AFBC_MODIFIER,
		DRM_FORMAT_MOD_LINEAR,
		DRM_FORMAT_MOD_INVALID,
	};
	static const u64 linear_modifiers[] = {
		DRM_FORMAT_MOD_LINEAR,
		DRM_FORMAT_MOD_INVALID,
	};
	/*
	 * Register planes in capability order so Plane 0 (PRIMARY) is VGRFS
	 * (AFBC + YUV + SCALER + ROT). drm_hwcomposer assigns the bottom-most
	 * layer (video SurfaceView or scaled Wallpaper) to Plane 0 first.
	 */
	static const unsigned int plane_order[DECON_NR_WINDOWS] = {
		1, 0, 2, 3, 5, 4
	};
	struct drm_plane *primary_plane = NULL;
	unsigned int nr_planes = 0;

	for (unsigned int idx = 0; idx < DECON_NR_WINDOWS; idx++) {
		unsigned int ch = plane_order[idx];
		struct decon_plane *dp = &dk->planes[ch];
		enum drm_plane_type ptype;

		if (!dp->present)
			continue;

		ptype = primary_plane ? DRM_PLANE_TYPE_OVERLAY :
					DRM_PLANE_TYPE_PRIMARY;

		drm_plane_helper_add(&dp->base, &decon_plane_helper_funcs);
		ret = drm_universal_plane_init(drm, &dp->base, BIT(0),
					       &decon_plane_funcs,
					       dp->has_yuv ? decon_yuv_formats :
							     decon_formats,
					       dp->has_yuv ? ARRAY_SIZE(decon_yuv_formats) :
							     ARRAY_SIZE(decon_formats),
					       dp->has_afbc ? afbc_modifiers :
							      linear_modifiers,
					       ptype, NULL);
		if (ret)
			return ret;

		drm_plane_create_zpos_property(&dp->base, idx, 0,
					       DECON_NR_WINDOWS - 1);
		drm_plane_create_alpha_property(&dp->base);
		drm_plane_create_blend_mode_property(&dp->base,
			BIT(DRM_MODE_BLEND_PIXEL_NONE) |
			BIT(DRM_MODE_BLEND_PREMULTI) |
			BIT(DRM_MODE_BLEND_COVERAGE));
		drm_plane_create_rotation_property(&dp->base, DRM_MODE_ROTATE_0,
			DRM_MODE_ROTATE_0 | DRM_MODE_REFLECT_X | DRM_MODE_REFLECT_Y |
			(dp->has_rot ? (DRM_MODE_ROTATE_90 | DRM_MODE_ROTATE_180 |
					DRM_MODE_ROTATE_270) : 0));
		if (!primary_plane) {
			primary_plane = &dp->base;
			drm_plane_enable_fb_damage_clips(&dp->base);
		}
		nr_planes++;
	}

	drm_crtc_helper_add(&dk->crtc, &decon_crtc_helper_funcs);
	ret = drm_crtc_init_with_planes(drm, &dk->crtc, primary_plane,
					NULL, &decon_crtc_funcs, NULL);
	if (ret)
		return ret;

	dk->encoder.possible_crtcs = drm_crtc_mask(&dk->crtc);
	ret = drm_encoder_init(drm, &dk->encoder, &decon_encoder_funcs,
			       DRM_MODE_ENCODER_DSI, NULL);
	if (ret)
		return ret;

	drm_connector_helper_add(&dk->connector, &decon_connector_helper_funcs);
	ret = drm_connector_init(drm, &dk->connector, &decon_connector_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;

	ret = drm_connector_attach_encoder(&dk->connector, &dk->encoder);
	if (ret)
		return ret;

	dev_info(dev, "initialized %u hardware DECON0 planes (4 AFBC, 2 linear)\n",
		 nr_planes);

	ret = drm_vblank_init(drm, drm->mode_config.num_crtc);
	if (ret)
		return ret;

	ret = devm_request_irq(dev, dk->irq, decon_irq, 0, dev_name(dev), dk);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;
	dk->registered = true;

	if (dk->dsim) {
		struct backlight_properties props = {
			.type = BACKLIGHT_RAW,
			.max_brightness = S6E3HA9_MAX_BRIGHTNESS,
			.brightness = 128,
		};

		dk->bl = devm_backlight_device_register(dev, "panel", dev, dk,
							&decon_bl_ops, &props);
		if (IS_ERR(dk->bl)) {
			dev_warn(dev, "failed to register panel backlight: %ld\n",
				 PTR_ERR(dk->bl));
			dk->bl = NULL;
		}
	}

	drm_client_setup(drm, NULL);
	return 0;
}

static void decon_remove(struct platform_device *pdev)
{
	struct decon_kms *dk = platform_get_drvdata(pdev);

	if (dk->registered) {
		drm_dev_unplug(&dk->drm);
		drm_atomic_helper_shutdown(&dk->drm);
	}
}

static void decon_shutdown(struct platform_device *pdev)
{
	struct decon_kms *dk = platform_get_drvdata(pdev);

	if (dk->registered)
		drm_atomic_helper_shutdown(&dk->drm);
}

static int decon_pm_suspend(struct device *dev)
{
	struct decon_kms *dk = dev_get_drvdata(dev);
	unsigned long flags;
	bool running;
	u32 val;

	if (readl_poll_timeout(dk->decon + DECON_SHADOW_REG_UPDATE_REQ, val,
			       !val, 100, 50000))
		dev_warn(dev, "shadow reg update still pending before sleep (0x%x)\n", val);

	spin_lock_irqsave(&dk->trig_lock, flags);
	dk->sleeping = true;
	if (!dk->trig_masked) {
		rmw(dk->decon, DECON_HW_SW_TRIG_CONTROL,
		    DECON_HW_TRIG_MASK_DECON, DECON_HW_TRIG_MASK_DECON);
		dk->trig_masked = true;
	}
	spin_unlock_irqrestore(&dk->trig_lock, flags);

	if (read_poll_timeout(decon_frame_running, running, !running, 100, 50000, false, dk))
		dev_warn(dev, "a frame did not end in 50 ms before sleep\n");
	if (dk->dsim)
		writel(0xffffffff, dk->dsim + DSIM_INTSRC);
	return 0;
}

static int decon_pm_resume(struct device *dev)
{
	struct decon_kms *dk = dev_get_drvdata(dev);
	unsigned long flags;
	bool cold = false;

	if ((readl(dk->decon + DECON_GLOBAL_CONTROL) & DECON_GLOBAL_RUN) !=
	    DECON_GLOBAL_RUN) {
		decon_restore_cold(dk);
		cold = true;
	}

	spin_lock_irqsave(&dk->trig_lock, flags);
	dk->sleeping = false;
	if (dk->trig_masked &&
	    (cold || dk->trig_frames || dk->trig_vblank || !READ_ONCE(psr))) {
		rmw(dk->decon, DECON_HW_SW_TRIG_CONTROL,
		    DECON_HW_TRIG_MASK_DECON, 0);
		dk->trig_masked = false;
	}
	spin_unlock_irqrestore(&dk->trig_lock, flags);

	if (cold && dk->dsim && dk->display_on) {
		mutex_lock(&dk->dsi_lock);
		dk->display_on = false;
		s6e3ha9_set_display_locked(dk, true);
		if (dk->bl)
			s6e3ha9_set_aor_locked(dk, backlight_get_brightness(dk->bl));
		mutex_unlock(&dk->dsi_lock);
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(decon_pm_ops, decon_pm_suspend, decon_pm_resume);

static const struct of_device_id decon_of_match[] = {
	{ .compatible = "samsung,exynos9820-decon-handover" },
	{ }
};
MODULE_DEVICE_TABLE(of, decon_of_match);

static struct platform_driver decon_platform_driver = {
	.driver = {
		.name = "exynos9820-decon-kms",
		.of_match_table = decon_of_match,
		.pm = pm_sleep_ptr(&decon_pm_ops),
	},
	.probe = decon_probe,
	.remove = decon_remove,
	.shutdown = decon_shutdown,
};
module_platform_driver(decon_platform_driver);

MODULE_DESCRIPTION("Exynos 9820 DECON0 handover KMS");
MODULE_LICENSE("GPL");
