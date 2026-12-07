// SPDX-License-Identifier: GPL-2.0
/*
 * Sony Walkman (MT8590) display bring-up: HX8379C 480x800 panel on 2-lane
 * MIPI DSI, sync-event video mode.
 *
 * Pipeline as the vendor 3.10 kernel sets it up for a DSI panel:
 *   OVL -> RDMA0 (direct link) -> COLOR -> BLS -> DSI
 * with display mutex 0 started by DSI. Stage 2 shows the OVL background
 * colour only (no memory reads); a framebuffer layer comes later.
 *
 * Register layouts and sequences follow the vendor drivers
 * (drivers/misc/mediatek/video/mt8590/dsi_drv.c, dispsys/mt8590/ddp_*.c,
 * lcm/hx8379c_dsi_xxx.c) and mainline Linux mtk_dsi/mtk_mipi_tx (mt2701).
 */

#include <command.h>
#include <cpu_func.h>
#include <dm.h>
#include <video.h>
#include <asm/global_data.h>
#include "../../../arch/arm/mach-mediatek/mt7623/preloader.h"
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/types.h>
#include <time.h>
#include <vsprintf.h>

#include "walkman.h"

DECLARE_GLOBAL_DATA_PTR;

/* Clocks and power */
#define TOPCKGEN_CLK_CFG0	0x10000040	/* mm_sel [26:24], pdn bit 31 */
#define INFRA_TOPAXI_PROT_EN	0x10001220
#define INFRA_TOPAXI_PROT_STA1	0x10001228
#define  DISP_PROT_MASK		BIT(1)
#define SPM_BASE		0x10006000
#define SPM_POWERON_CONFIG_SET	(SPM_BASE + 0x000)
#define  SPM_PROJECT_KEY	(0xb16 << 16)
#define SPM_DIS_PWR_CON		(SPM_BASE + 0x23c)
#define SPM_PWR_STATUS		(SPM_BASE + 0x60c)
#define SPM_PWR_STATUS_S	(SPM_BASE + 0x610)
#define  DIS_PWR_STA		BIT(3)
#define  PWR_RST_B		BIT(0)
#define  PWR_ISO		BIT(1)
#define  PWR_ON			BIT(2)
#define  PWR_ON_S		BIT(3)
#define  PWR_CLK_DIS		BIT(4)
#define  SRAM_PDN		(0xf << 8)

/* MMSYS config */
#define MMSYS_BASE		0x14000000
#define MMSYS_OVL_MOUT_EN	(MMSYS_BASE + 0x030)
#define MMSYS_OUT_SEL		(MMSYS_BASE + 0x04c)
#define MMSYS_CG_CON0		(MMSYS_BASE + 0x100)
#define MMSYS_CG_CLR0		(MMSYS_BASE + 0x108)
#define MMSYS_CG_CON1		(MMSYS_BASE + 0x110)
#define MMSYS_CG_CLR1		(MMSYS_BASE + 0x118)
#define MMSYS_SW_RST_B		(MMSYS_BASE + 0x138)
#define MMSYS_LCM_RST_B		(MMSYS_BASE + 0x13c)

/* Display engines */
#define OVL_BASE		0x14007000
#define OVL_STA			(OVL_BASE + 0x000)
#define OVL_INTEN		(OVL_BASE + 0x004)
#define OVL_EN			(OVL_BASE + 0x00c)
#define OVL_RST			(OVL_BASE + 0x014)
#define OVL_ROI_SIZE		(OVL_BASE + 0x020)
#define OVL_ROI_BGCLR		(OVL_BASE + 0x028)
#define OVL_SRC_CON		(OVL_BASE + 0x02c)
#define OVL_RDMA_CTRL(n)	(OVL_BASE + 0x0c0 + 0x20 * (n))
#define OVL_RDMA_GMC(n)		(OVL_BASE + 0x0c8 + 0x20 * (n))
#define OVL_RDMA_FIFO_CTRL(n)	(OVL_BASE + 0x0d0 + 0x20 * (n))
/* Layer n registers (mainline DISP_REG_OVL_*, mt2701 address at 0x40) */
#define OVL_L_CON(n)		(OVL_BASE + 0x030 + 0x20 * (n))
#define  OVL_CLRFMT_RGB565	(1 << 12)
#define OVL_L_SRCKEY(n)		(OVL_BASE + 0x034 + 0x20 * (n))
#define OVL_L_SRC_SIZE(n)	(OVL_BASE + 0x038 + 0x20 * (n))
#define OVL_L_OFFSET(n)		(OVL_BASE + 0x03c + 0x20 * (n))
#define OVL_L_ADDR(n)		(OVL_BASE + 0x040 + 0x20 * (n))
#define OVL_L_PITCH(n)		(OVL_BASE + 0x044 + 0x20 * (n))
#define FB_LAYER		3
#define OVL_FLOW_CTRL_DBG	(OVL_BASE + 0x240)

#define RDMA0_BASE		0x14008000
#define RDMA_INT_STATUS		(RDMA0_BASE + 0x004)
#define RDMA_GLOBAL_CON		(RDMA0_BASE + 0x010)
#define RDMA_SIZE_CON_0		(RDMA0_BASE + 0x014)
#define RDMA_SIZE_CON_1		(RDMA0_BASE + 0x018)
#define RDMA_TARGET_LINE	(RDMA0_BASE + 0x01c)
#define RDMA_FIFO_CON		(RDMA0_BASE + 0x040)

#define BLS_BASE		0x1400a000
#define BLS_EN			(BLS_BASE + 0x000)
#define BLS_RST			(BLS_BASE + 0x004)
#define BLS_SETTING		(BLS_BASE + 0x010)
#define BLS_SRC_SIZE		(BLS_BASE + 0x018)
#define BLS_GAMMA_SETTING	(BLS_BASE + 0x030)
#define BLS_GAMMA_BOUNDARY	(BLS_BASE + 0x034)
#define BLS_LUT_UPDATE		(BLS_BASE + 0x038)
#define BLS_GAMMA_LUT(i)	(BLS_BASE + 0x400 + 4 * (i))
#define BLS_INTEN		(BLS_BASE + 0x008)
#define BLS_PWM_DUTY		(BLS_BASE + 0x0a0)
#define BLS_PWM_CON		(BLS_BASE + 0x0a8)
#define  BLS_PWM_EN		BIT(16)
#define BLS_LUMINANCE(i)	(BLS_BASE + 0x300 + 4 * (i))
#define BLS_LUMINANCE_255	(BLS_BASE + 0x384)
#define BLS_DITHER(i)		(BLS_BASE + 0xe00 + 4 * (i))
#define  BLS_LUT(v)		((v) << 20 | (v) << 10 | (v))

#define COLOR_BASE		0x1400b000
#define COLOR_CFG_MAIN		(COLOR_BASE + 0x400)
#define  COLOR_BYPASS_ALL	BIT(7)
#define  COLOR_SEQ_SEL		BIT(13)
#define COLOR_START		(COLOR_BASE + 0xf00)
#define COLOR_WIDTH		(COLOR_BASE + 0xf50)
#define COLOR_HEIGHT		(COLOR_BASE + 0xf54)

#define MUTEX_BASE		0x1400e000
#define MUTEX_INTSTA		(MUTEX_BASE + 0x004)
#define MUTEX_EN(n)		(MUTEX_BASE + 0x20 + 0x20 * (n))
#define MUTEX_LOCK(n)		(MUTEX_BASE + 0x24 + 0x20 * (n))
#define  MUTEX_ACQUIRED		BIT(1)
#define MUTEX_RST(n)		(MUTEX_BASE + 0x28 + 0x20 * (n))
#define MUTEX_MOD(n)		(MUTEX_BASE + 0x2c + 0x20 * (n))
#define MUTEX_SOF(n)		(MUTEX_BASE + 0x30 + 0x20 * (n))
#define  MOD_OVL		BIT(3)
#define  MOD_COLOR		BIT(7)
#define  MOD_BLS		BIT(9)
#define  MOD_RDMA0		BIT(10)
#define  SOF_DSI		1

/* DSI controller */
#define DSI_BASE		0x1400c000
#define DSI_START		(DSI_BASE + 0x000)
#define  DSI_START_BIT		BIT(0)
#define  SLEEPOUT_START		BIT(2)
#define DSI_INTSTA		(DSI_BASE + 0x00c)
#define  CMD_DONE		BIT(1)
#define  DSI_BUSY		BIT(31)
#define DSI_COM_CTRL		(DSI_BASE + 0x010)
#define  DSI_RESET		BIT(0)
#define  DSI_EN			BIT(1)
#define DSI_MODE_CTRL		(DSI_BASE + 0x014)
#define  MODE_MASK		0x3
#define  MODE_CMD		0
#define  MODE_SYNC_EVENT	2
#define  SLEEP_MODE		BIT(20)
#define DSI_TXRX_CTRL		(DSI_BASE + 0x018)
#define DSI_PSCTRL		(DSI_BASE + 0x01c)
#define DSI_VSA_NL		(DSI_BASE + 0x020)
#define DSI_VBP_NL		(DSI_BASE + 0x024)
#define DSI_VFP_NL		(DSI_BASE + 0x028)
#define DSI_VACT_NL		(DSI_BASE + 0x02c)
#define DSI_HSA_WC		(DSI_BASE + 0x050)
#define DSI_HBP_WC		(DSI_BASE + 0x054)
#define DSI_HFP_WC		(DSI_BASE + 0x058)
#define DSI_BLLP_WC		(DSI_BASE + 0x05c)
#define DSI_CMDQ_SIZE		(DSI_BASE + 0x060)
#define DSI_HSTX_CKL_WC		(DSI_BASE + 0x064)
#define DSI_MEM_CONTI		(DSI_BASE + 0x090)
#define DSI_PHY_LCCON		(DSI_BASE + 0x104)
#define  LC_HS_TX_EN		BIT(0)
#define DSI_PHY_LD0CON		(DSI_BASE + 0x108)
#define DSI_PHY_TIMCON0		(DSI_BASE + 0x110)
#define DSI_PHY_TIMCON1		(DSI_BASE + 0x114)
#define DSI_PHY_TIMCON2		(DSI_BASE + 0x118)
#define DSI_PHY_TIMCON3		(DSI_BASE + 0x11c)
#define DSI_PHY_TIMCON4		(DSI_BASE + 0x120)
#define DSI_VM_CMD_CON		(DSI_BASE + 0x130)
#define  VM_CMD_EN		BIT(0)
#define  TS_VFP_EN		BIT(5)
#define DSI_STATE_DBG(n)	(DSI_BASE + 0x148 + 4 * (n))
#define DSI_CMDQ(n)		(DSI_BASE + 0x180 + 4 * (n))

/* MIPI TX D-PHY */
#define MIPITX_BASE		0x10010000
#define MIPITX_DSI0_CON		(MIPITX_BASE + 0x00)
#define  LDOCORE_EN		BIT(0)
#define  CKG_LDOOUT_EN		BIT(1)
#define MIPITX_CLOCK_LANE	(MIPITX_BASE + 0x04)
#define MIPITX_DATA_LANE(n)	(MIPITX_BASE + 0x08 + 4 * (n))
#define  LN_LDOOUT_EN		BIT(0)
#define MIPITX_TOP_CON		(MIPITX_BASE + 0x40)
#define  HS_BIAS_EN		BIT(1)
#define  IMP_CAL_CODE_SHIFT	4
#define  PAD_TIE_LOW_EN		BIT(11)
#define MIPITX_BG_CON		(MIPITX_BASE + 0x44)
#define  BG_CORE_EN		BIT(0)
#define  BG_CKEN		BIT(1)
#define MIPITX_PLL_CON0		(MIPITX_BASE + 0x50)
#define  PLL_EN			BIT(0)
#define MIPITX_PLL_CON1		(MIPITX_BASE + 0x54)
#define  SDM_FRA_EN		BIT(0)
#define  SDM_SSC_PH_INIT	BIT(1)
#define  SDM_SSC_EN		BIT(2)
#define  SDM_SSC_PRD(x)		((x) << 16)
#define MIPITX_PLL_CON2		(MIPITX_BASE + 0x58)
#define MIPITX_PLL_CON3		(MIPITX_BASE + 0x5c)
#define SSC_RANGE		5	/* vendor default, ssc_range 0 */
#define MIPITX_PLL_TOP		(MIPITX_BASE + 0x64)
#define MIPITX_PLL_PWR		(MIPITX_BASE + 0x68)
#define  SDM_PWR_ON		BIT(0)
#define  SDM_ISO_EN		BIT(1)

/* Panel: hx8379c_dsi_xxx.c lcm_get_params() */
#define LCD_W			480
#define LCD_H			800
#define DSI_LANES		2
#define DSI_PLL_MHZ		187	/* data rate 374 Mb/s per lane */
#define VSA			2
#define VBP			10
#define VFP			5
#define HSA			37
#define HBP			35
#define HFP			35
#define HS_TRAIL		3
#define CLK_TRAIL		14

#define LCM_RST_GPIO		83	/* mode 1: driven by MMSYS_LCM_RST_B */

static void rmw(ulong addr, u32 clr, u32 set)
{
	writel((readl(addr) & ~clr) | set, addr);
}

static int wait_bits(ulong addr, u32 mask, u32 val, unsigned int ms)
{
	ulong start = get_timer(0);

	while ((readl(addr) & mask) != val) {
		if (get_timer(start) > ms)
			return -ETIMEDOUT;
		udelay(10);
	}
	return 0;
}

/* Show progress and keep it, so a hang still leaves the last step */
static void step(const char *what)
{
	printf("disp: %s\n", what);
}

/* ------------------------------------------------------------------ */
/* Power domain and clocks                                            */
/* ------------------------------------------------------------------ */

static int disp_power_on(void)
{
	u32 sta = readl(SPM_PWR_STATUS), sta2 = readl(SPM_PWR_STATUS_S);

	printf("disp: CLK_CFG_0 %08x PWR_STATUS %08x/%08x DIS_PWR_CON %08x PROT %08x/%08x\n",
	       readl(TOPCKGEN_CLK_CFG0), sta, sta2, readl(SPM_DIS_PWR_CON),
	       readl(INFRA_TOPAXI_PROT_EN), readl(INFRA_TOPAXI_PROT_STA1));

	/* mm_sel gated off: ungate, keep the parent the preloader chose */
	if (readl(TOPCKGEN_CLK_CFG0) & BIT(31)) {
		rmw(TOPCKGEN_CLK_CFG0, BIT(31), 0);
		printf("disp: mm clock ungated, CLK_CFG_0 %08x\n",
		       readl(TOPCKGEN_CLK_CFG0));
	}

	if (!(sta & DIS_PWR_STA) || !(sta2 & DIS_PWR_STA) ||
	    (readl(SPM_DIS_PWR_CON) & (PWR_ISO | PWR_CLK_DIS | SRAM_PDN))) {
		/* Mainline scpsys power-on order */
		writel(SPM_PROJECT_KEY | 1, SPM_POWERON_CONFIG_SET);
		rmw(SPM_DIS_PWR_CON, 0, PWR_ON);
		rmw(SPM_DIS_PWR_CON, 0, PWR_ON_S);
		if (wait_bits(SPM_PWR_STATUS, DIS_PWR_STA, DIS_PWR_STA, 10) ||
		    wait_bits(SPM_PWR_STATUS_S, DIS_PWR_STA, DIS_PWR_STA, 10)) {
			printf("disp: DISP power domain did not come up\n");
			return -ETIMEDOUT;
		}
		rmw(SPM_DIS_PWR_CON, PWR_CLK_DIS, 0);
		rmw(SPM_DIS_PWR_CON, PWR_ISO, 0);
		rmw(SPM_DIS_PWR_CON, 0, PWR_RST_B);
		rmw(SPM_DIS_PWR_CON, SRAM_PDN, 0);
		udelay(10);
		printf("disp: DISP power domain on, DIS_PWR_CON %08x\n",
		       readl(SPM_DIS_PWR_CON));
	}

	if (readl(INFRA_TOPAXI_PROT_EN) & DISP_PROT_MASK) {
		rmw(INFRA_TOPAXI_PROT_EN, DISP_PROT_MASK, 0);
		if (wait_bits(INFRA_TOPAXI_PROT_STA1, DISP_PROT_MASK, 0, 10))
			printf("disp: bus protection still set\n");
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* MIPI TX PLL and lanes: DSI_PHY_clk_setting() with its SSC          */
/* ------------------------------------------------------------------ */

static void mipitx_on(void)
{
	unsigned int rate = DSI_PLL_MHZ * 2;	/* Mb/s */
	unsigned int txdiv, txdiv0, txdiv1, rem, delta;
	u32 pcw;

	if (rate >= 500) {
		txdiv = 1; txdiv0 = 0; txdiv1 = 0;
	} else if (rate >= 250) {
		txdiv = 2; txdiv0 = 1; txdiv1 = 0;
	} else if (rate >= 125) {
		txdiv = 4; txdiv0 = 2; txdiv1 = 0;
	} else {
		txdiv = 8; txdiv0 = 2; txdiv1 = 1;
	}

	rmw(MIPITX_TOP_CON, 0xf << IMP_CAL_CODE_SHIFT,
		   8 << IMP_CAL_CODE_SHIFT | HS_BIAS_EN);
	/* V12/V10/V072/V04/V032 select = 4, bandgap on */
	rmw(MIPITX_BG_CON, 0x7fff << 5,
		   4 << 5 | 4 << 8 | 4 << 11 | 4 << 14 | 4 << 17 |
		   BG_CKEN | BG_CORE_EN);
	mdelay(10);

	rmw(MIPITX_DSI0_CON, 0, CKG_LDOOUT_EN | LDOCORE_EN);
	rmw(MIPITX_PLL_PWR, 0, SDM_PWR_ON | SDM_ISO_EN);
	mdelay(10);
	rmw(MIPITX_PLL_PWR, SDM_ISO_EN, 0);

	/* PREDIV [2:1] = 0, TXDIV0 [4:3], TXDIV1 [6:5], POSDIV [9:7] = 0 */
	rmw(MIPITX_PLL_CON0, 0x3fe, txdiv0 << 3 | txdiv1 << 5);

	/* PCW = rate * txdiv / 13 (26 MHz ref, /2), 7.24 fixed point */
	rem = rate * txdiv % 13;
	pcw = (rate * txdiv / 13) << 24;
	pcw |= (256 * rem / 13) << 16;
	rem = 256 * rem % 13;
	pcw |= (256 * rem / 13) << 8;
	rem = 256 * rem % 13;
	pcw |= 256 * rem / 13;
	writel(pcw, MIPITX_PLL_CON2);

	/*
	 * Spread spectrum as the vendor driver sets it (ssc_disable is 0
	 * for this panel). The kernel reprograms the PLL in place at boot
	 * even when it takes the panel over as initialised: it has to find
	 * the same settings, or the link changes under the running panel.
	 */
	delta = (SSC_RANGE * rate * txdiv * 262144 + 281664) / 563329;
	rmw(MIPITX_PLL_CON1, 0xffff << 16 | SDM_SSC_EN,
	    SDM_SSC_PRD(0x1b1) | SDM_SSC_PH_INIT);
	writel(delta << 16 | delta, MIPITX_PLL_CON3);
	rmw(MIPITX_PLL_CON1, 0, SDM_FRA_EN);

	/* Clock lane: RT_CODE [11:8] = 8, PHI_SEL bit 5, LDO out */
	rmw(MIPITX_CLOCK_LANE, 0xf << 8, 8 << 8 | BIT(5) | LN_LDOOUT_EN);
	/* Data lane 0 RT_CODE is [10:7], lane 1 [8:5] */
	rmw(MIPITX_DATA_LANE(0), 0xf << 7, 8 << 7 | LN_LDOOUT_EN);
	rmw(MIPITX_DATA_LANE(1), 0xf << 5, 8 << 5 | LN_LDOOUT_EN);

	printf("disp: MIPITX set up, BG %08x DSI0_CON %08x PWR %08x, enabling PLL\n",
	       readl(MIPITX_BG_CON), readl(MIPITX_DSI0_CON),
	       readl(MIPITX_PLL_PWR));
	step("mipitx pll");
	rmw(MIPITX_PLL_CON0, 0, PLL_EN);
	mdelay(1);
	rmw(MIPITX_PLL_CON1, 0, SDM_SSC_EN);
	/* RG_MPPLL_PRESERVE_L [9:8] = 3 (post divider) */
	rmw(MIPITX_PLL_TOP, 0x3 << 8, 0x3 << 8);
	rmw(MIPITX_TOP_CON, PAD_TIE_LOW_EN, 0);

	printf("disp: MIPITX %d Mb/s txdiv %u PCW %08x CON0 %08x CON1 %08x CON3 %08x PWR %08x\n",
	       rate, txdiv, readl(MIPITX_PLL_CON2), readl(MIPITX_PLL_CON0),
	       readl(MIPITX_PLL_CON1), readl(MIPITX_PLL_CON3),
	       readl(MIPITX_PLL_PWR));
}

/* ------------------------------------------------------------------ */
/* DSI controller                                                     */
/* ------------------------------------------------------------------ */

#define NS_TO_CYCLE(n, c)	((n) / (c))

static void dsi_phy_timing(void)
{
	unsigned int ui = 1000 / (DSI_PLL_MHZ * 2) + 1;
	unsigned int cycle = 8000 / (DSI_PLL_MHZ * 2) + 1;
	unsigned int lpx, hs_prpr, hs_zero, ta_get, ta_sure, ta_go, da_hs_exit;
	unsigned int clk_zero, clk_hs_prpr, clk_hs_exit, clk_hs_post;

	hs_prpr = NS_TO_CYCLE(0x40 + 5 * ui, cycle) ?: 1;
	hs_zero = NS_TO_CYCLE(0xc8 + 0x0a * ui, cycle);
	if (hs_zero > hs_prpr)
		hs_zero -= hs_prpr;
	lpx = NS_TO_CYCLE(0x50, cycle) ?: 1;
	ta_get = 5 * lpx;
	ta_sure = 3 * lpx / 2;
	ta_go = 4 * lpx;
	da_hs_exit = NS_TO_CYCLE(0x3c + 0x80 * ui, cycle);
	clk_zero = NS_TO_CYCLE(0x190, cycle);
	clk_hs_prpr = NS_TO_CYCLE(0x40, cycle) ?: 1;
	clk_hs_exit = 2 * lpx;
	clk_hs_post = NS_TO_CYCLE(0x3c + 0x80 * ui, cycle);

	writel(lpx | hs_prpr << 8 | hs_zero << 16 | HS_TRAIL << 24,
	       DSI_PHY_TIMCON0);
	writel(ta_go | ta_sure << 8 | ta_get << 16 | da_hs_exit << 24,
	       DSI_PHY_TIMCON1);
	writel(clk_zero << 16 | CLK_TRAIL << 24, DSI_PHY_TIMCON2);
	writel(clk_hs_prpr | clk_hs_post << 8 | clk_hs_exit << 16,
	       DSI_PHY_TIMCON3);
}

static void dsi_config(void)
{
	const unsigned int bpp = 3;

	writel(0, MMSYS_OUT_SEL);		/* BLS -> DSI */

	/*
	 * The DSI digital clock comes from the MIPI TX PLL: start the PHY
	 * before touching any DSI register (mainline mtk_dsi_poweron order).
	 */
	step("mipitx");
	mipitx_on();

	step("dsi read");
	printf("disp: DSI COM_CTRL %08x MODE %08x INTSTA %08x\n",
	       readl(DSI_COM_CTRL), readl(DSI_MODE_CTRL), readl(DSI_INTSTA));

	step("dsi write");
	rmw(DSI_COM_CTRL, 0, DSI_RESET);
	rmw(DSI_COM_CTRL, DSI_RESET, 0);

	writel(0x3c, DSI_MEM_CONTI);		/* DCS write_memory_continue */
	/* LANE_NUM [5:2] = 0b11 (2 lanes), continuous HS clock as LK */
	writel(0x3 << 2, DSI_TXRX_CTRL);

	dsi_phy_timing();

	/* Packed RGB888: PS_SEL 3, word count = width * 3 */
	writel(LCD_W * bpp | 3 << 16, DSI_PSCTRL);
	writel(LCD_W * bpp, DSI_HSTX_CKL_WC);
	writel(VSA, DSI_VSA_NL);
	writel(VBP, DSI_VBP_NL);
	writel(VFP, DSI_VFP_NL);
	writel(LCD_H, DSI_VACT_NL);
	/* Sync-event mode: HSA folded into HBP */
	writel(0, DSI_HSA_WC);
	writel(ALIGN((HBP + HSA) * bpp - 10, 4), DSI_HBP_WC);
	writel(ALIGN(HFP * bpp - 12, 4), DSI_HFP_WC);
	writel(0, DSI_BLLP_WC);
	rmw(DSI_VM_CMD_CON, 0, TS_VFP_EN | VM_CMD_EN);

	rmw(DSI_MODE_CTRL, MODE_MASK, MODE_CMD);
	rmw(DSI_COM_CTRL, 0, DSI_EN);
	rmw(DSI_PHY_LCCON, LC_HS_TX_EN, 0);

	printf("disp: DSI TXRX %08x PS %08x TIMCON %08x %08x %08x %08x\n",
	       readl(DSI_TXRX_CTRL), readl(DSI_PSCTRL), readl(DSI_PHY_TIMCON0),
	       readl(DSI_PHY_TIMCON1), readl(DSI_PHY_TIMCON2),
	       readl(DSI_PHY_TIMCON3));
}

static void dsi_dump(const char *when)
{
	printf("disp: [%s] DSI INTSTA %08x MODE %08x COM %08x LCCON %08x DBG %08x %08x %08x %08x %08x\n",
	       when, readl(DSI_INTSTA), readl(DSI_MODE_CTRL),
	       readl(DSI_COM_CTRL), readl(DSI_PHY_LCCON),
	       readl(DSI_STATE_DBG(0)), readl(DSI_STATE_DBG(1)),
	       readl(DSI_STATE_DBG(6)), readl(DSI_STATE_DBG(7)),
	       readl(DSI_STATE_DBG(9)));
}

static int dsi_wait_idle(void)
{
	return wait_bits(DSI_INTSTA, DSI_BUSY, 0, 100);
}

/* One packet through the command queue, as DSI_set_cmdq_V2() */
static int dsi_send(u8 cmd, u8 count, const u8 *para)
{
	u32 words[32] = { 0 };
	unsigned int n, i;
	u8 id;
	int ret;

	if (count > 1) {
		u8 *payload = (u8 *)&words[1];

		id = cmd < 0xb0 ? 0x39 : 0x29;	/* DCS / generic long */
		words[0] = 2 | id << 8 | (count + 1) << 16;
		payload[0] = cmd;
		memcpy(payload + 1, para, count);
		n = 1 + DIV_ROUND_UP(count + 1, 4);
	} else {
		if (cmd < 0xb0)
			id = count ? 0x15 : 0x05;	/* DCS short */
		else
			id = count ? 0x23 : 0x13;	/* generic short */
		words[0] = id << 8 | cmd << 16 | (count ? para[0] << 24 : 0);
		n = 1;
	}

	ret = dsi_wait_idle();
	if (ret) {
		printf("disp: DSI busy before cmd %02x\n", cmd);
		return ret;
	}
	writel(0, DSI_INTSTA);
	for (i = 0; i < n; i++)
		writel(words[i], DSI_CMDQ(i));
	writel(n, DSI_CMDQ_SIZE);

	rmw(DSI_START, DSI_START_BIT, 0);
	rmw(DSI_START, 0, DSI_START_BIT);

	ret = wait_bits(DSI_INTSTA, CMD_DONE, CMD_DONE, 100);
	if (ret) {
		printf("disp: cmd %02x (%u bytes) no CMD_DONE, INTSTA %08x\n",
		       cmd, count, readl(DSI_INTSTA));
		return ret;
	}
	writel(0, DSI_INTSTA);
	return dsi_wait_idle();
}

/* ------------------------------------------------------------------ */
/* HX8379C panel                                                      */
/* ------------------------------------------------------------------ */

#define DELAY	0xfffe

struct panel_cmd {
	u16 cmd;
	u8 count;
	u8 para[43];
};

static const struct panel_cmd hx8379c_init[] = {
	{ 0xb9, 3, { 0xff, 0x83, 0x79 } },
	{ DELAY, 10 },
	{ 0xb1, 16, { 0x44, 0x18, 0x18, 0x31, 0x51, 0x50, 0xd0, 0xd8,
		      0x58, 0x80, 0x38, 0x38, 0xf8, 0x33, 0x32, 0x22 } },
	{ 0xb2, 9, { 0x80, 0x3c, 0x0a, 0x03, 0x70, 0x50, 0x11, 0x42,
		     0x1d } },
	{ 0xb4, 10, { 0x02, 0x7c, 0x02, 0x7c, 0x02, 0x7c, 0x22, 0x86,
		      0x23, 0x86 } },
	{ 0xc7, 4, { 0x00, 0x00, 0x00, 0xc0 } },
	{ 0xcc, 1, { 0x02 } },
	{ 0xd2, 1, { 0x77 } },
	{ 0xd3, 37, { 0x00, 0x07, 0x00, 0x00, 0x00, 0x08, 0x08, 0x32,
		      0x10, 0x01, 0x00, 0x01, 0x03, 0x72, 0x03, 0x72,
		      0x00, 0x08, 0x00, 0x08, 0x33, 0x33, 0x05, 0x05,
		      0x37, 0x05, 0x05, 0x37, 0x08, 0x00, 0x00, 0x00,
		      0x0a, 0x00, 0x01, 0x01, 0x0f } },
	{ 0xd5, 34, { 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x07, 0x06,
		      0x05, 0x04, 0x03, 0x02, 0x01, 0x00, 0x18, 0x18,
		      0x21, 0x20, 0x18, 0x18, 0x19, 0x19, 0x23, 0x22,
		      0x38, 0x38, 0x78, 0x78, 0x18, 0x18, 0x18, 0x18,
		      0x00, 0x00 } },
	{ 0xd6, 32, { 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00, 0x01,
		      0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x18, 0x18,
		      0x22, 0x23, 0x19, 0x19, 0x18, 0x18, 0x20, 0x21,
		      0x38, 0x38, 0x38, 0x38, 0x18, 0x18, 0x18, 0x18 } },
	{ 0xe0, 42, { 0x00, 0x01, 0x04, 0x20, 0x24, 0x3f, 0x11, 0x33,
		      0x09, 0x0a, 0x0c, 0x17, 0x0f, 0x12, 0x15, 0x13,
		      0x14, 0x0a, 0x15, 0x16, 0x18, 0x00, 0x01, 0x04,
		      0x20, 0x24, 0x3f, 0x11, 0x33, 0x09, 0x0b, 0x0c,
		      0x17, 0x0e, 0x11, 0x14, 0x13, 0x14, 0x0a, 0x15,
		      0x16, 0x18 } },
	/*
	 * No E4 (colour enhancement 00 01, in the kernel's table): the stock
	 * LK does not send it, and the kernel takes the panel over as LK
	 * leaves it.
	 */
	{ 0xb6, 2, { 0x5e, 0x5e } },
	{ 0x11, 0 },			/* sleep out */
	{ DELAY, 120 },
	{ 0x29, 0 },			/* display on */
	{ DELAY, 10 },
};

static int panel_init(void)
{
	unsigned int i, fails = 0;

	/* Reset through MMSYS_LCM_RST_B on the LCM_RST pin */
	walkman_gpio_mode(LCM_RST_GPIO, 1);
	writel(1, MMSYS_LCM_RST_B);
	mdelay(20);
	writel(0, MMSYS_LCM_RST_B);
	udelay(100);
	writel(1, MMSYS_LCM_RST_B);
	mdelay(20);

	for (i = 0; i < ARRAY_SIZE(hx8379c_init); i++) {
		const struct panel_cmd *c = &hx8379c_init[i];

		if (c->cmd == DELAY) {
			mdelay(c->count);
			continue;
		}
		if (dsi_send(c->cmd, c->count, c->para))
			fails++;
	}
	printf("disp: panel init sent, %u failed\n", fails);
	return fails ? -EIO : 0;
}

/* ------------------------------------------------------------------ */
/* Display path: OVL -> RDMA0 -> COLOR -> BLS -> DSI                  */
/* ------------------------------------------------------------------ */

/*
 * BLS (backlight scaler, gamma and dither) set up as the vendor kernel's
 * disp_bls_init() + disp_bls_config_full() leave it, with the panel's
 * 24-bit dither. The kernel's probe rewrites these registers while the
 * path runs and turns gamma on; with white coming out black afterwards
 * (until a display off/on, which resets BLS first), U-Boot now does the
 * same set-up except the gamma table and BLS_EN bit 0, which stay off
 * as the stock LK leaves them, so the kernel writes its own table.
 */
static const u16 bls_luminance[33] = {
	0x000, 0x004, 0x010, 0x024, 0x040, 0x064, 0x090, 0x0c4, 0x100,
	0x144, 0x190, 0x1e4, 0x240, 0x244, 0x310, 0x384, 0x400, 0x484,
	0x510, 0x5a4, 0x640, 0x6e4, 0x790, 0x843, 0x8ff, 0x9c3, 0xa8f,
	0xb63, 0xc3f, 0xd23, 0xe0f, 0xf03, 0xfff,
};

static void color_dump(const char *when)
{
	int i;

	printf("disp: [%s] COLOR 400:", when);
	for (i = 0x400; i <= 0x440; i += 4)
		printf(" %08x", readl(COLOR_BASE + i));
	printf("\ndisp: [%s] COLOR f00:", when);
	for (i = 0xf00; i <= 0xfb0; i += 4)
		printf(" %08x", readl(COLOR_BASE + i));
	printf("\n");
}

static void bls_dump(const char *when)
{
	printf("disp: [%s] BLS EN %08x SETTING %08x GAMMA %08x BOUND %08x LUT %08x %08x %08x LUM %08x %08x DITHER %08x\n",
	       when, readl(BLS_EN), readl(BLS_SETTING), readl(BLS_GAMMA_SETTING),
	       readl(BLS_GAMMA_BOUNDARY), readl(BLS_GAMMA_LUT(0)),
	       readl(BLS_GAMMA_LUT(128)), readl(BLS_GAMMA_LUT(255)),
	       readl(BLS_LUMINANCE(16)), readl(BLS_LUMINANCE_255),
	       readl(BLS_DITHER(0)));
}

static void bls_config(void)
{
	int i;

	writel(LCD_H << 16 | LCD_W, BLS_SRC_SIZE);
	writel(0x00100007, BLS_SETTING);
	writel(1, BLS_GAMMA_SETTING);
	writel(BLS_LUT(1023), BLS_GAMMA_BOUNDARY);
	for (i = 0; i < ARRAY_SIZE(bls_luminance); i++)
		writel(bls_luminance[i], BLS_LUMINANCE(i));
	writel(0xfdf, BLS_LUMINANCE_255);
	for (i = 5; i <= 14; i++)
		writel(0, BLS_DITHER(i));
	writel(0x3004, BLS_DITHER(6));
	writel(0x11, BLS_DITHER(12));
	writel(0x20200001, BLS_DITHER(15));	/* RGB888 out */
	writel(0x20202020, BLS_DITHER(16));
	writel(1, BLS_DITHER(0));
	writel(0xf, BLS_INTEN);
	/*
	 * BLS_EN bit 0 (the scaler, with gamma) stays off, as the stock LK
	 * leaves it: the kernel writes its gamma table only while it finds
	 * the engine off, and a table written over a running engine turned
	 * white black until a display off/on.
	 */
}

static void ddp_path(u32 bgcolor, ulong fb)
{
	int ret;

	bls_dump("before");
	writel(1, BLS_RST);
	writel(0, BLS_RST);

	writel(1, MMSYS_OVL_MOUT_EN);		/* OVL -> RDMA0 */
	writel(0, MMSYS_OUT_SEL);		/* BLS -> DSI */

	/* Mutex 0: these engines, frames started by DSI */
	writel(1, MUTEX_RST(0));
	writel(0, MUTEX_RST(0));
	writel(MOD_OVL | MOD_RDMA0 | MOD_COLOR | MOD_BLS, MUTEX_MOD(0));
	writel(SOF_DSI, MUTEX_SOF(0));
	writel(1, MUTEX_EN(0));

	/*
	 * Engine registers are shadowed: configure them with the mutex held,
	 * the release applies them at the next start of frame (as the vendor
	 * disp_path_get_mutex()/disp_path_release_mutex()).
	 */
	writel(1, MUTEX_LOCK(0));
	ret = wait_bits(MUTEX_LOCK(0), MUTEX_ACQUIRED, MUTEX_ACQUIRED, 10);
	printf("disp: mutex %s, MUTEX0 %08x\n", ret ? "NOT acquired" : "acquired",
	       readl(MUTEX_LOCK(0)));

	/* OVL: background only, every layer off */
	writel(1, OVL_RST);
	writel(0, OVL_RST);
	writel(LCD_H << 16 | LCD_W, OVL_ROI_SIZE);
	writel(bgcolor, OVL_ROI_BGCLR);
	writel(0, OVL_SRC_CON);
	for (int i = 0; i < 4; i++) {
		writel(0, OVL_RDMA_CTRL(i));
		writel(0x400000, OVL_RDMA_FIFO_CTRL(i));
	}
	if (fb) {
		/* Top layer: RGB565 framebuffer, opaque, full screen */
		writel(OVL_CLRFMT_RGB565, OVL_L_CON(FB_LAYER));
		writel(0, OVL_L_SRCKEY(FB_LAYER));
		writel(LCD_H << 16 | LCD_W, OVL_L_SRC_SIZE(FB_LAYER));
		writel(0, OVL_L_OFFSET(FB_LAYER));
		writel(fb, OVL_L_ADDR(FB_LAYER));
		writel(LCD_W * 2, OVL_L_PITCH(FB_LAYER));
		writel(0x40402020, OVL_RDMA_GMC(FB_LAYER));
		writel(1, OVL_RDMA_CTRL(FB_LAYER));
		writel(BIT(FB_LAYER), OVL_SRC_CON);
	}
	writel(1, OVL_EN);

	/* COLOR: bypass */
	writel(LCD_W, COLOR_WIDTH);
	writel(LCD_H, COLOR_HEIGHT);
	/* COLOR as the stock LK leaves it (enabled, no adjustment) */
	writel(0x2000203c, COLOR_CFG_MAIN);
	writel(1, COLOR_START);

	/* BLS: gamma, dither; PWM untouched (backlight is a GPIO here) */
	bls_config();

	/* RDMA0: direct link from OVL, ARGB out */
	writel(0, RDMA_GLOBAL_CON);
	writel(LCD_W, RDMA_SIZE_CON_0);
	writel(LCD_H, RDMA_SIZE_CON_1);
	writel(BIT(31) | 256 << 16 | ((LCD_W + 120) * 3 / 16), RDMA_FIFO_CON);
	writel(LCD_H * 4 / 5, RDMA_TARGET_LINE);
	writel(BIT(0), RDMA_GLOBAL_CON);	/* engine enable */

	writel(0, MUTEX_LOCK(0));		/* release: apply at SOF */
}

static void ddp_dump(const char *when)
{
	printf("disp: [%s] OVL SRC_CON %08x L3 CON %08x ADDR %08x RDMA3 CTRL %08x\n",
	       when, readl(OVL_SRC_CON), readl(OVL_L_CON(FB_LAYER)),
	       readl(OVL_L_ADDR(FB_LAYER)), readl(OVL_RDMA_CTRL(FB_LAYER)));
	printf("disp: [%s] OVL STA %08x FLOW %08x ROI %08x RDMA INT %08x SIZE %08x %08x MUTEX INT %08x LOCK %08x COMMIT %08x\n",
	       when, readl(OVL_STA), readl(OVL_FLOW_CTRL_DBG),
	       readl(OVL_ROI_SIZE), readl(RDMA_INT_STATUS),
	       readl(RDMA_SIZE_CON_0), readl(RDMA_SIZE_CON_1),
	       readl(MUTEX_INTSTA), readl(MUTEX_LOCK(0)),
	       readl(MUTEX_BASE + 0xc));
}

/* ------------------------------------------------------------------ */

/*
 * After a warm reset from the kernel the display may still hold the
 * kernel's state: dump it before touching anything, to compare a broken
 * hand-over with one fixed by a display off/on. Only when the MIPI TX PLL
 * still runs (DSI registers hang without it), i.e. not after power-on.
 */
static const struct {
	const char *name;
	ulong base;
	u32 size;
} dump_regions[] = {
	{ "MMSYS", MMSYS_BASE, 0x200 },
	{ "MUTEX", MUTEX_BASE, 0x200 },
	{ "OVL", OVL_BASE, 0x400 },
	{ "RDMA0", RDMA0_BASE, 0x100 },
	{ "COLOR", COLOR_BASE + 0x400, 0xc00 },
	{ "BLS", BLS_BASE, 0x400 },
	{ "BLSDITH", BLS_BASE + 0xe00, 0x48 },
	{ "DSI", DSI_BASE, 0x200 },
	{ "MIPITX", MIPITX_BASE, 0x100 },
	{ "GPIO", 0x10005000, 0x630 },		/* dir..dout; din skipped */
	{ "GPIOMOD", 0x10005760, 0x8a0 },	/* mode..tm */
	{ "MSDC3", 0x112c0000, 0x200 },
	{ "TOPCK", 0x10000000, 0x200 },
	{ "INFRA", 0x10001000, 0x100 },
	{ "PERI", 0x10003000, 0x100 },
	{ "SPM", 0x10006000, 0x400 },
	{ "SPMPCM", 0x10006600, 0x200 },
	{ "TOPRGU", 0x10007000, 0x80 },
	{ "APMIX", 0x10209000, 0x300 },
};

/* Print the regions from the registers (src 0) or from a saved copy */
static void dump_print(const char *tag, const u32 *src)
{
	int r;
	u32 off;

	for (r = 0; r < ARRAY_SIZE(dump_regions); r++) {
		for (off = 0; off < dump_regions[r].size; off += 32) {
			int i;

			printf("%s: %-7s %03x:", tag, dump_regions[r].name, off);
			for (i = 0; i < 32 && off + i < dump_regions[r].size;
			     i += 4)
				printf(" %08x", src ? *src++ :
				       readl(dump_regions[r].base + off + i));
			printf("\n");
		}
	}
}

static void ddp_dump_all(void)
{
	if (!(readl(MIPITX_PLL_CON0) & PLL_EN)) {
		printf("dump: display was off, nothing to dump\n");
		return;
	}
	dump_print("dump", NULL);
}

/*
 * "lkdump": the display state the stock LK hands to the kernel. LK (raw,
 * or as an LK partition image) is taken from the fastboot buffer
 * ("fastboot stage 06_UBOOT.img", then "fastboot oem run:lkdump"), its
 * jump to the kernel is patched to lkhook.S, which saves the registers at
 * LKDUMP_ADDR and resets. The next start logs them (walkman_lkdump_report).
 */
#define LK_LOAD_ADDR		0x81e00000
#define LK_PART_MAGIC		0x58881688
#define LK_MAX_SIZE		0x60000
#define LK_JUMP			0x81e1f65a	/* ldr r3,[sp,#12]; blx r3 */
#define LK_JUMP_LIT		0x81e1f660	/* dead epilogue after it */
#define LKHOOK_ADDR		0x80007000
#define LKDUMP_ADDR		0x8e000000
#define LKDUMP_MAGIC		0x4c4b4455

extern struct boot_argument *preloader_param;
extern const u8 lkhook_start[], lkhook_table[], lkhook_end[];

#define LKDUMP_TAGS_WORDS	1024

/* LK's kernel tags, as saved by the hook */
static void lkdump_tags(const u32 *t)
{
	const u32 *end = t + LKDUMP_TAGS_WORDS;
	u32 i, n;

	while (t + 2 <= end && t[0] >= 2 && t + t[0] <= end) {
		n = t[0];
		printf("lktag: %08x size %u:", t[1], n);
		if (t[1] == 0x54410009) {	/* ATAG_CMDLINE */
			printf(" \"%.*s\"\n", (int)(n - 2) * 4,
			       (const char *)(t + 2));
		} else {
			for (i = 2; i < n && i < 2 + 24; i++)
				printf(" %08x", t[i]);
			printf("%s\n", n > 2 + 24 ? " ..." : "");
		}
		t += n;
	}
	if (t + 2 <= end)
		printf("lktag: end %08x %08x\n", t[0], t[1]);
}

static bool lkdump_pending;

/* An LK dump came in on this start: the menu stays, for fetching the log */
bool walkman_lkdump_pending(void)
{
	return lkdump_pending;
}

/* First pin and eMMC region: compared after U-Boot's eMMC set-up */
#define LKDUMP_LATE_REGION	9

/* Latches the dump on first look and clears the magic for the next start */
static bool lkdump_valid(void)
{
	u32 *d = (u32 *)LKDUMP_ADDR;

	if (!lkdump_pending && d[0] == LKDUMP_MAGIC) {
		lkdump_pending = true;
		d[0] = 0;
		flush_dcache_range(LKDUMP_ADDR, LKDUMP_ADDR + 64);
	}
	return lkdump_pending;
}

static void lkdump_compare(int first, int last);

/* MT6323 registers LK left (saved after the regions) against U-Boot's now */
static void lkdump_pmic(void)
{
	u32 *lk = (u32 *)LKDUMP_ADDR + 4 + LKDUMP_TAGS_WORDS, reg, v;
	int r, n = 0;

	for (r = 0; r < ARRAY_SIZE(dump_regions); r++)
		lk += dump_regions[r].size / 4;
	for (reg = 0; reg < 0x800; reg += 2, lk++) {
		if (walkman_pmic_read(reg, &v))
			v = 0xdead;
		if (v == *lk)
			continue;
		printf("lkpmic: %03x  lk %04x  uboot %04x\n", reg, *lk, v);
		n++;
	}
	printf("lkpmic: %d registers differ\n", n);
}

void walkman_lkdump_report(void)
{
	u32 *d = (u32 *)LKDUMP_ADDR;

	if (!lkdump_valid())
		return;
	printf("lkdump: LK state saved, kernel args mach %u tags 0x%08x, LK sp 0x%08x\n",
	       d[1], d[2], d[3]);
	lkdump_tags(d + 4);
	lkdump_compare(LKDUMP_LATE_REGION, ARRAY_SIZE(dump_regions));
	lkdump_pmic();
}

/* After U-Boot's display set-up: every word that differs from LK's */
static void lkdump_compare(int first, int last)
{
	u32 *d = (u32 *)LKDUMP_ADDR, *lk = d + 4 + LKDUMP_TAGS_WORDS, off, v;
	int r, n = 0;

	if (!lkdump_valid())
		return;
	for (r = 0; r < first; r++)
		lk += dump_regions[r].size / 4;
	for (r = first; r < last; r++) {
		for (off = 0; off < dump_regions[r].size; off += 4, lk++) {
			v = readl(dump_regions[r].base + off);
			if (v == *lk)
				continue;
			printf("lkdiff: %-7s %03x  lk %08x  uboot %08x\n",
			       dump_regions[r].name, off, *lk, v);
			n++;
		}
	}
	printf("lkdiff: %d words differ\n", n);
}

static int do_lkdump(struct cmd_tbl *cmdtp, int flag, int argc,
		     char *const argv[])
{
	static const u8 jump[] = { 0x03, 0x9b, 0x98, 0x47 };
	static const u8 lit[] = { 0xbd, 0xe8, 0xf0, 0x8f };
	static const u8 ldr_pc[] = { 0xdf, 0xf8, 0x04, 0xf0 };	/* ldr.w pc,[pc,#4] */
	const struct boot_argument *ba = walkman_bootarg();
	u32 *src = (u32 *)CONFIG_FASTBOOT_BUF_ADDR;
	u32 size = LK_MAX_SIZE, *table;
	bool boot = !strcmp(argv[0], "lkboot");
	int r;

	if (!ba) {
		printf("lkdump: no preloader arguments\n");
		return CMD_RET_FAILURE;
	}
	if (src[0] == LK_PART_MAGIC) {
		size = src[1];
		src += 512 / 4;
	}
	if (size > LK_MAX_SIZE || (src[0] & 0xff000000) != 0xea000000) {
		printf("lkdump: no LK in the fastboot buffer (%08x)\n", src[0]);
		return CMD_RET_FAILURE;
	}
	memcpy((void *)LK_LOAD_ADDR, src, size);
	if (memcmp((void *)LK_JUMP, jump, 4) || memcmp((void *)LK_JUMP_LIT, lit, 4)) {
		printf("lkdump: not the expected LK build\n");
		return CMD_RET_FAILURE;
	}
	if (boot)
		goto start;
	memcpy((void *)LK_JUMP, ldr_pc, 4);
	*(u32 *)LK_JUMP_LIT = LKHOOK_ADDR;

	memcpy((void *)LKHOOK_ADDR, lkhook_start, lkhook_end - lkhook_start);
	table = (u32 *)(LKHOOK_ADDR + (lkhook_table - lkhook_start));
	for (r = 0; r < ARRAY_SIZE(dump_regions); r++) {
		*table++ = dump_regions[r].base;
		*table++ = dump_regions[r].size;
	}
	*table = 0;
	*(u32 *)LKDUMP_ADDR = 0;
start:
	printf("%s: LK %u bytes, starting it\n", argv[0], size);
	walkman_display_off();

	walkman_emmc_reset();
	memcpy(preloader_param, ba, 0x100);
	cleanup_before_linux();
	asm volatile("mov r4, %0\n"
		     "bx %1\n"
		     : : "r"(preloader_param), "r"(LK_LOAD_ADDR) : "r4", "memory");
	return CMD_RET_FAILURE;
}

U_BOOT_CMD(lkdump, 1, 0, do_lkdump,
	   "start the stock LK from the fastboot buffer, save its display state",
	   "");

/* The stock LK, unchanged, boots the kernel itself (for comparisons) */
U_BOOT_CMD(lkboot, 1, 0, do_lkdump,
	   "start the stock LK from the fastboot buffer, let it boot", "");

static bool display_on;
static ulong display_fb;	/* RGB565 frame buffer on the screen */

int walkman_display_init(u32 bgcolor, ulong fb)
{
	int ret;

	ddp_dump_all();
	step("power");
	ret = disp_power_on();
	if (ret)
		return ret;

	step("mmsys clocks");
	writel(0xffffffff, MMSYS_CG_CLR0);
	writel(0xffffffff, MMSYS_CG_CLR1);
	printf("disp: CG %08x %08x SW_RST_B %08x LCM_RST_B %08x\n",
	       readl(MMSYS_CG_CON0), readl(MMSYS_CG_CON1),
	       readl(MMSYS_SW_RST_B), readl(MMSYS_LCM_RST_B));

	step("dsi + mipitx");
	dsi_config();
	dsi_dump("cmd mode");

	step("panel");
	ret = panel_init();
	dsi_dump("after panel");

	step("path");
	ddp_path(bgcolor, fb);

	step("video mode");
	rmw(DSI_MODE_CTRL, MODE_MASK, MODE_SYNC_EVENT);
	rmw(DSI_PHY_LCCON, 0, LC_HS_TX_EN);
	rmw(DSI_START, DSI_START_BIT, 0);
	rmw(DSI_START, 0, DSI_START_BIT);
	mdelay(50);
	dsi_dump("running");
	ddp_dump("running");
	bls_dump("running");
	color_dump("running");

	walkman_backlight_gpio_on();
	display_on = true;
	display_fb = fb;
	step("done");
	lkdump_compare(0, LKDUMP_LATE_REGION);
	return ret;
}

/*
 * Before the kernel, which takes the display over as set up: BLS as the
 * stock LK leaves it (lkdump), PWM on at full duty and the scaler engine
 * off, the backlight pin on the BLS PWM. With PWM off the kernel's
 * disp_bls_init() sets the duty to 0 and then enables BLS, whose backlight
 * compensation turns white black (until a display off/on).
 */
bool walkman_display_is_on(void)
{
	return display_on;
}

void walkman_display_handover(ulong kernel_fb, ulong kernel_fb_size,
			      ulong logo)
{
	const ulong page = LCD_W * LCD_H * 2;
	ulong sp, limit;

	if (!display_on)
		return;

	/*
	 * The kernel's first frame is RGB565 at the start of its frame
	 * buffer reservation, where the stock LK keeps its logo, and it does
	 * not clear it: put the current screen there and show that copy,
	 * then clear the rest of the reservation (it holds U-Boot's own
	 * frame buffer and stale memory the kernel would show while it
	 * switches layers).
	 */
	/*
	 * U-Boot itself (code, heap, stack, its frame buffer) sits below the
	 * reservation (board_get_usable_ram_top). Should it overlap (a larger
	 * walkman_fb_size), only memory below the stack, minus a margin, is
	 * free to write.
	 */
	asm volatile("mov %0, sp" : "=r"(sp));
	limit = kernel_fb + kernel_fb_size;
	if (gd->ram_top > kernel_fb)
		limit = min(limit, (sp - SZ_64K) & ~0xfffUL);
	if (display_fb && kernel_fb && kernel_fb + page <= limit) {
		/* the boot logo if given (its first LCD_H rows), else the screen */
		memmove((void *)kernel_fb, (void *)(logo ?: display_fb), page);
		flush_dcache_range(kernel_fb, kernel_fb + page);
		writel(1, MUTEX_LOCK(0));
		wait_bits(MUTEX_LOCK(0), MUTEX_ACQUIRED, MUTEX_ACQUIRED, 10);
		writel(kernel_fb, OVL_L_ADDR(FB_LAYER));
		writel(0, MUTEX_LOCK(0));
		mdelay(40);
		memset((void *)(kernel_fb + page), 0, limit - kernel_fb - page);
		flush_dcache_range(kernel_fb + page, limit);
		printf("disp: screen copied to 0x%lx, cleared to 0x%lx (fb 0x%lx sp 0x%lx)\n",
		       kernel_fb, limit, display_fb, sp);
	} else {
		printf("disp: no room for the kernel frame buffer copy (0x%lx, sp 0x%lx)\n",
		       kernel_fb, sp);
	}
	writel(0x10000, BLS_PWM_CON);
	writel(0x400, BLS_PWM_DUTY);
	writel(BLS_PWM_EN, BLS_EN);
	/* Interrupt enables LK leaves on, which the kernel may wait on */
	writel(0x3f, RDMA0_BASE + 0x000);	/* RDMA INT_ENABLE */
	writel(0xffff, MUTEX_BASE + 0x000);	/* MUTEX INTEN */
	mdelay(40);
	walkman_backlight_pwm();
	bls_dump("handover");
}

/*
 * Before the kernel: backlight off, panel display off and sleep in, the
 * display path stopped and BLS reset, as the vendor suspend leaves it.
 * The PLL and the DSI controller stay as they are.
 */
void walkman_display_off(void)
{
	if (!display_on)
		return;
	walkman_backlight_off();
	rmw(DSI_MODE_CTRL, MODE_MASK, MODE_CMD);
	mdelay(20);
	rmw(DSI_PHY_LCCON, LC_HS_TX_EN, 0);
	dsi_send(0x28, 0, NULL);		/* display off */
	mdelay(20);
	dsi_send(0x10, 0, NULL);		/* sleep in */
	mdelay(120);

	writel(0, MUTEX_EN(0));
	writel(0, RDMA_GLOBAL_CON);
	writel(0, OVL_EN);
	writel(1, BLS_RST);
	writel(0, BLS_RST);
	display_on = false;
	printf("disp: off for the kernel, DSI MODE %08x\n",
	       readl(DSI_MODE_CTRL));
}

/*
 * Test: the COLOR set-up the vendor kernel's DpEngine_COLORonInit() and
 * DpEngine_COLORonConfig() write at probe (without the tuning tables),
 * applied to the running path, or back to bypass.
 */
static int do_dispcolor(struct cmd_tbl *cmdtp, int flag, int argc,
			char *const argv[])
{
	bool on = argc > 1 && !strcmp(argv[1], "on");

	color_dump("before");
	writel(1, MUTEX_LOCK(0));
	wait_bits(MUTEX_LOCK(0), MUTEX_ACQUIRED, MUTEX_ACQUIRED, 10);
	if (on) {
		writel(BIT(29), COLOR_CFG_MAIN);
		writel(0, COLOR_BASE + 0x420);
		writel(1, COLOR_START);
		writel(7, COLOR_BASE + 0xf04);
		writel(0x333, COLOR_BASE + 0xf0c);
		writel(LCD_W, COLOR_WIDTH);
		writel(LCD_H, COLOR_HEIGHT);
		writel(0xffff << 16, COLOR_BASE + 0x40c);
		writel(1, COLOR_BASE + 0xf60);		/* R2Y */
		writel(1, COLOR_BASE + 0xfa0);		/* Y2R */
	} else {
		writel(0, COLOR_BASE + 0xf60);
		writel(0, COLOR_BASE + 0xfa0);
		writel(COLOR_BYPASS_ALL | COLOR_SEQ_SEL, COLOR_CFG_MAIN);
	}
	writel(0, MUTEX_LOCK(0));
	mdelay(50);
	color_dump(on ? "kernel set-up" : "bypass");
	return 0;
}

U_BOOT_CMD(dispcolor, 2, 0, do_dispcolor,
	   "COLOR engine test: the kernel's set-up or bypass", "on|off");

static int do_disptest(struct cmd_tbl *cmdtp, int flag, int argc,
		       char *const argv[])
{
	u32 color = argc > 1 ? hextoul(argv[1], NULL) : 0x00ff0000;
	unsigned int hold = argc > 2 ? dectoul(argv[2], NULL) : 5;
	int ret;

	ret = walkman_display_init(color, 0);
	printf("disp: init %s, holding %u s\n", ret ? "had errors" : "ok", hold);
	mdelay(hold * 1000);
	dsi_dump("after hold");
	ddp_dump("after hold");
	return ret ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(disptest, 3, 0, do_disptest,
	   "bring up the DSI panel with a solid colour",
	   "[color 0xRRGGBB] [seconds] - default red for 5 s");

#if CONFIG_IS_ENABLED(VIDEO)

/* U-Boot video device on the panel: RGB565 framebuffer on OVL layer 3 */
static int walkman_video_probe(struct udevice *dev)
{
	struct video_uc_plat *plat = dev_get_uclass_plat(dev);
	struct video_priv *uc_priv = dev_get_uclass_priv(dev);
	int ret;

	uc_priv->xsize = LCD_W;
	uc_priv->ysize = LCD_H;
	uc_priv->bpix = VIDEO_BPP16;
	uc_priv->rot = 0;

	/* Start black: the uclass clears and syncs it after probe */
	memset((void *)plat->base, 0, plat->size);
	flush_dcache_range(plat->base, plat->base + plat->size);

	/*
	 * Black background, as the console and the boot logo: hidden behind
	 * the opaque frame buffer layer here, but it shows while the kernel
	 * switches layers
	 */
	ret = walkman_display_init(0x000000, plat->base);
	if (ret)
		printf("disp: init had errors (%d)\n", ret);

	video_set_flush_dcache(dev, true);
	return 0;
}

static int walkman_video_bind(struct udevice *dev)
{
	struct video_uc_plat *plat = dev_get_uclass_plat(dev);

	plat->size = LCD_W * LCD_H * 2;
	return 0;
}

static const struct udevice_id walkman_video_ids[] = {
	{ .compatible = "sony,walkman-hx8379c-dsi" },
	{ }
};

U_BOOT_DRIVER(walkman_video) = {
	.name	= "walkman_video",
	.id	= UCLASS_VIDEO,
	.of_match = walkman_video_ids,
	.bind	= walkman_video_bind,
	.probe	= walkman_video_probe,
	.flags	= DM_FLAG_PRE_RELOC,
};
#endif
