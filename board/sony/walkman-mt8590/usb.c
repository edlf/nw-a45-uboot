// SPDX-License-Identifier: GPL-2.0
/*
 * Sony Walkman (MT8590) USB device port: MUSB at 0x11200000, PHY in
 * USB_SIF at 0x11210800 (drivers/usb/musb-new/mt85xx.c).
 *
 * No clock driver: the clocks the vendor kernel's usb_enable_clock() turns
 * on are enabled here (UNIVPLL for the 48 MHz PHY clock, PERI USB0 gate).
 */

#include <dm.h>
#include <usb.h>
#include <linux/delay.h>
#include <linux/io.h>

#include "walkman.h"

#define APMIXED_UNIVPLL_CON0	0x10209220
#define APMIXED_UNIVPLL_PWR	0x1020922c
#define  UNIVPLL_EN_MASK	0xfc000001
#define  PLL_PWR_ON		BIT(0)
#define  PLL_ISO_EN		BIT(1)
#define PERI_PDN0_CLR		0x10003010
#define PERI_PDN0_STA		0x10003018
#define  PERI_USB0		BIT(10)

static struct udevice *usb_dev;

static void usb_clocks_on(void)
{
	u32 con0 = readl(APMIXED_UNIVPLL_CON0);

	printf("usb: UNIVPLL CON0 %08x PWR %08x, PERI_PDN0 %08x\n", con0,
	       readl(APMIXED_UNIVPLL_PWR), readl(PERI_PDN0_STA));

	if ((con0 & UNIVPLL_EN_MASK) != UNIVPLL_EN_MASK) {
		/* Vendor sdm_pll enable: power, isolation off, enable */
		writel(readl(APMIXED_UNIVPLL_PWR) | PLL_PWR_ON,
		       APMIXED_UNIVPLL_PWR);
		udelay(1);
		writel(readl(APMIXED_UNIVPLL_PWR) & ~PLL_ISO_EN,
		       APMIXED_UNIVPLL_PWR);
		udelay(1);
		writel(con0 | UNIVPLL_EN_MASK, APMIXED_UNIVPLL_CON0);
		udelay(20);
		printf("usb: UNIVPLL enabled, CON0 %08x\n",
		       readl(APMIXED_UNIVPLL_CON0));
	}

	writel(PERI_USB0, PERI_PDN0_CLR);
}

int board_usb_init(int index, enum usb_init_type init)
{
	int ret;

	if (init != USB_INIT_DEVICE || index)
		return -EINVAL;
	if (usb_dev)
		return 0;

	usb_clocks_on();

	/* The legacy gadget path does not probe the controller itself */
	ret = uclass_get_device_by_driver(UCLASS_USB_GADGET_GENERIC,
					  DM_DRIVER_GET(mtk_musb), &usb_dev);
	if (ret) {
		printf("usb: MUSB probe failed (%d)\n", ret);
		usb_dev = NULL;
	}
	return ret;
}

int board_usb_cleanup(int index, enum usb_init_type init)
{
	/* Keep the controller: fastboot can be entered again */
	return 0;
}
