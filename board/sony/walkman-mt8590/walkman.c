// SPDX-License-Identifier: GPL-2.0
/*
 * Sony Walkman (MediaTek MT8590) board support
 *
 * U-Boot sits in the LK ("UBOOT") partition and is started by the stock
 * preloader, which leaves r4 pointing at its boot argument block. It
 * replaces LK: boot menu, fastboot and the vendor kernel hand-off.
 */

#include <command.h>
#include <env.h>
#include <console.h>
#include <cpu_func.h>
#include <init.h>
#include <mmc.h>
#include <blk.h>
#include <asm/global_data.h>
#include <vsprintf.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/types.h>
#include <malloc.h>
#include <asm/cache.h>

#include "../../../arch/arm/mach-mediatek/mt7623/preloader.h"
#include "walkman.h"

DECLARE_GLOBAL_DATA_PTR;

#define BOOT_ARGUMENT_MAGIC	0x504c504c

#define TOPRGU_WDT_MODE		0x10007000
#define  WDT_MODE_KEY		0x22000000
#define  WDT_MODE_EN		BIT(0)
#define TOPRGU_WDT_SWRST	0x10007014
#define  WDT_SWRST_KEY		0x1209

/* The stock LK copies 0x70 bytes of the block; keep a little more */
#define BOOTARG_COPY_SIZE	0x100

extern struct boot_argument *preloader_param;

/*
 * Copy of the preloader block, taken before relocation: U-Boot's relocated
 * image or stack could land on the original. In .data so it is relocated.
 */
static u32 bootarg_copy[BOOTARG_COPY_SIZE / 4] __section(".data");
static bool bootarg_saved __section(".data");

static void wdt_disable(void)
{
	u32 val = readl(TOPRGU_WDT_MODE);

	/* Same write the stock LK makes: key, enable bit cleared */
	writel((val & ~WDT_MODE_EN) | WDT_MODE_KEY, TOPRGU_WDT_MODE);
}

/*
 * A reset from the menu: a marker in RAM (kept over the watchdog reset)
 * tells the next start it was not a kernel crash, so it boots normally.
 */
#define REBOOT_MARK_ADDR	0x8e010000
#define REBOOT_MAGIC		0x52424f4f	/* "RBOO" */

void walkman_reboot(void)
{
	writel(REBOOT_MAGIC, REBOOT_MARK_ADDR);
	flush_dcache_range(REBOOT_MARK_ADDR, REBOOT_MARK_ADDR + 64);
	reset_cpu();
}

bool walkman_rebooted(void)
{
	static int seen = -1;

	if (seen < 0) {
		seen = readl(REBOOT_MARK_ADDR) == REBOOT_MAGIC;
		writel(0, REBOOT_MARK_ADDR);
		flush_dcache_range(REBOOT_MARK_ADDR, REBOOT_MARK_ADDR + 64);
	}
	return seen;
}

void reset_cpu(void)
{
	/* TOPRGU software reset, as the vendor kernel's wdt_arch_reset() */
	writel(WDT_SWRST_KEY, TOPRGU_WDT_SWRST);
	while (1)
		;
}

static bool bootarg_ptr_ok(const void *ba)
{
	return (ulong)ba >= CFG_SYS_SDRAM_BASE && !((ulong)ba & 3);
}

/*
 * The always-on blocks as the preloader leaves them (what the stock LK
 * starts from), saved before any U-Boot driver runs; board_late_init logs
 * what U-Boot has changed since ("ubchg:").
 */
#define EARLY_ADDR		0x8d000000
#define EARLY_MAGIC		0x45524c59	/* "ERLY" */
#define EARLY_PMIC_REGS		0x400

static const struct {
	const char *name;
	ulong base;
	u32 size;
} early_regions[] = {
	{ "GPIO", 0x10005000, 0x630 },		/* dir..dout; din skipped */
	{ "GPIOMOD", 0x10005760, 0x8a0 },	/* mode..pad controls */
	{ "TOPCK", 0x10000000, 0x200 },
	{ "INFRA", 0x10001000, 0x100 },
	{ "PERI", 0x10003000, 0x100 },
	{ "SPM", 0x10006000, 0x400 },
	{ "SPMPCM", 0x10006600, 0x200 },
	{ "TOPRGU", 0x10007000, 0x80 },
	{ "APMIX", 0x10209000, 0x300 },
	/* eMMC host: the kernel keeps some of its timing settings */
	{ "MSDC3", 0x112c0000, 0x260 },
};

#define PWRAP_WACS2_CMD		0x1000d09c
#define PWRAP_WACS2_RDATA	0x1000d0a0
#define PWRAP_WACS2_VLDCLR	0x1000d0a4

/* No timer this early: bounded polling */
static u32 early_pmic_read(u32 reg)
{
	int n;

	if (((readl(PWRAP_WACS2_RDATA) >> 16) & 7) == 6)
		writel(1, PWRAP_WACS2_VLDCLR);
	for (n = 0; ((readl(PWRAP_WACS2_RDATA) >> 16) & 7) != 0; n++)
		if (n > 100000)
			return 0xdead;
	writel((reg >> 1) << 16, PWRAP_WACS2_CMD);
	for (n = 0; ((readl(PWRAP_WACS2_RDATA) >> 16) & 7) != 6; n++)
		if (n > 100000)
			return 0xdead;
	n = readl(PWRAP_WACS2_RDATA) & 0xffff;
	writel(1, PWRAP_WACS2_VLDCLR);
	return n;
}

static void early_snapshot(void)
{
	u32 *d = (u32 *)EARLY_ADDR, off, reg;
	int r;

	*d++ = EARLY_MAGIC;
	for (r = 0; r < ARRAY_SIZE(early_regions); r++)
		for (off = 0; off < early_regions[r].size; off += 4)
			*d++ = readl(early_regions[r].base + off);
	for (reg = 0; reg < EARLY_PMIC_REGS * 2; reg += 2)
		*d++ = early_pmic_read(reg);
}

void walkman_early_compare(void)
{
	u32 *d = (u32 *)EARLY_ADDR, off, reg, v;
	int r, n = 0;

	if (*d++ != EARLY_MAGIC)
		return;
	for (r = 0; r < ARRAY_SIZE(early_regions); r++)
		for (off = 0; off < early_regions[r].size; off += 4, d++) {
			v = readl(early_regions[r].base + off);
			if (v != *d && n++ < 300)
				printf("ubchg: %-7s %03x  early %08x  now %08x\n",
				       early_regions[r].name, off, *d, v);
		}
	for (reg = 0; reg < EARLY_PMIC_REGS * 2; reg += 2, d++) {
		if (walkman_pmic_read(reg, &v))
			v = 0xdead;
		if (v != *d && n++ < 300)
			printf("ubchg: PMIC    %03x  early %04x  now %04x\n",
			       reg, *d, v);
	}
	printf("ubchg: %d words changed by U-Boot\n", n);
}

/*
 * Hardware reset of the eMMC card (RST_n, through the host's EMMC_IOCON
 * BOOTRST, as the vendor kernel pulses it): the card leaves the state U-Boot
 * put it in and starts as after power-on. The card has RST_n enabled.
 * walkman_emmc_reset=0 skips it.
 */
#define MSDC3_CFG		0x112c0000
#define  MSDC_CFG_CKPDN		BIT(1)
#define MSDC3_EMMC_IOCON	0x112c007c
#define  EMMC_IOCON_BOOTRST	BIT(0)

void walkman_emmc_reset(void)
{
	if (env_get_yesno("walkman_emmc_reset") == 0)
		return;
	setbits_le32(MSDC3_CFG, MSDC_CFG_CKPDN);	/* clock on */
	setbits_le32(MSDC3_EMMC_IOCON, EMMC_IOCON_BOOTRST);
	mdelay(1);
	clrbits_le32(MSDC3_EMMC_IOCON, EMMC_IOCON_BOOTRST);
	mdelay(1);
	clrbits_le32(MSDC3_CFG, MSDC_CFG_CKPDN);
	printf("msdc: eMMC card reset through RST_n\n");
}

int board_early_init_f(void)
{
	wdt_disable();
	early_snapshot();

	if (bootarg_ptr_ok(preloader_param) &&
	    preloader_param->magic == BOOT_ARGUMENT_MAGIC) {
		memcpy(bootarg_copy, preloader_param, sizeof(bootarg_copy));
		bootarg_saved = true;
	}

	return 0;
}

/*
 * U-Boot (code, heap, stack, its own frame buffer) goes below the kernel's
 * frame buffer reservation: the boot logo is copied to the start of it
 * before the kernel starts, and a heap big enough for sparse fastboot
 * writes would not fit inside it next to U-Boot.
 */
phys_addr_t board_get_usable_ram_top(phys_size_t total_size)
{
	return gd->ram_base + gd->ram_size - KERNEL_FB_SIZE;
}

int board_init(void)
{
	gd->bd->bi_boot_params = CFG_SYS_SDRAM_BASE + 0x100;

	return 0;
}

static void ramconsole_report(void);

int board_late_init(void)
{
	const struct walkman_part *p;

	/* Partition names for fastboot and the boot menu */
	if (walkman_parts_scan() > 0) {
		p = walkman_part_find("UBOOT");
		if (!p || p->start != CONFIG_WALKMAN_LK_SECTOR)
			printf("parts: unexpected layout, names may be wrong\n");
		run_command("parts", 0);
	}

	/* Display registers saved by a "lkdump" run, if any */
	walkman_lkdump_report();

	/* The last kernel's console tail, left in SRAM */
	ramconsole_report();

	{
		extern u32 boot_cpu_regs[4];

		printf("cpu: at entry SCTLR %08x ACTLR %08x NSACR %08x CPSR %08x\n",
		       boot_cpu_regs[0], boot_cpu_regs[1], boot_cpu_regs[2],
		       boot_cpu_regs[3]);
	}

	return 0;
}

/*
 * The vendor kernel's RAM console (CONFIG_MTK_RAM_CONSOLE_USING_SRAM):
 * header and a ring of the console output in internal SRAM, kept over a
 * watchdog reset. Logged as is: hex header, then the text (ring order:
 * the "start" field in the header is where the oldest text begins).
 */
#define RAMCON_BASE		0x0010dc00
#define RAMCON_SIZE		0x1c00
#define RAMCON_SIG		0x43474244	/* DBGC */
#define RAMCON_HDR		256

static void ramconsole_report(void)
{
	const u8 *b = (const u8 *)RAMCON_BASE;
	const u32 *w = (const u32 *)RAMCON_BASE;
	char line[49];	/* "ramcon| " + 48 fits a fastboot INFO line */
	int i, n = 0;

	if (w[0] != RAMCON_SIG) {
		printf("ramcon: none (%08x)\n", w[0]);
		return;
	}
	printf("ramcon: start %u size %u hw_status %u fiq_step %u reboot_mode %u\n",
	       w[1], w[2], b[12], b[13], b[14]);
	for (i = 0; i < RAMCON_HDR / 4; i += 8)
		printf("ramcon: %03x: %08x %08x %08x %08x %08x %08x %08x %08x\n",
		       i * 4, w[i], w[i + 1], w[i + 2], w[i + 3], w[i + 4],
		       w[i + 5], w[i + 6], w[i + 7]);
	for (i = 0; i < RAMCON_SIZE; i++) {
		u8 c = b[i];

		if (c == '\n' || n == sizeof(line) - 1) {
			line[n] = '\0';
			printf("ramcon| %s\n", line);
			n = 0;
			if (c == '\n')
				continue;
		}
		line[n++] = (c >= 0x20 && c < 0x7f) ? c : '.';
	}
	line[n] = '\0';
	printf("ramcon| %s\n", line);
}

const struct boot_argument *walkman_bootarg(void)
{
	return bootarg_saved ? (struct boot_argument *)bootarg_copy : NULL;
}

static int do_backlight(struct cmd_tbl *cmdtp, int flag, int argc,
			char *const argv[])
{
	if (argc < 2)
		return CMD_RET_USAGE;

	if (!strcmp(argv[1], "off")) {
		walkman_backlight_off();
	} else if (!strcmp(argv[1], "lm3630")) {
		return walkman_backlight_lm3630_on(argc > 2 ?
						   dectoul(argv[2], NULL) :
						   0xff) ?
		       CMD_RET_FAILURE : CMD_RET_SUCCESS;
	} else if (!strcmp(argv[1], "gpio")) {
		walkman_backlight_gpio_on();
	} else if (!strcmp(argv[1], "show")) {
		walkman_backlight_show();
	} else if (!strcmp(argv[1], "test")) {
		/*
		 * Diagnostics, then both variants lit for 2 s each with 1 s
		 * dark between: visible without a working panel.
		 */
		walkman_backlight_show();
		walkman_i2c_scan(0);
		walkman_i2c_scan(1);
		walkman_i2c_scan(2);

		printf("backlight: LM3630 variant\n");
		walkman_backlight_lm3630_on(0xff);
		walkman_backlight_show();
		mdelay(2000);
		walkman_backlight_off();
		mdelay(1000);

		printf("backlight: GPIO variant\n");
		walkman_backlight_gpio_on();
		walkman_backlight_show();
		mdelay(2000);
		walkman_backlight_off();
		walkman_backlight_show();
	} else {
		return CMD_RET_USAGE;
	}
	return CMD_RET_SUCCESS;
}

U_BOOT_CMD(backlight, 3, 0, do_backlight,
	   "backlight control and tests",
	   "lm3630 [0-255] - LM3630 on I2C1 (OTM8018 panel variant)\n"
	   "backlight gpio           - enable + PWM pin high (HX8379 variant)\n"
	   "backlight off            - all off, pins back to preloader state\n"
	   "backlight show           - clocks and pin state\n"
	   "backlight test           - I2C scan, then both variants for 2 s");

static int do_ubchg(struct cmd_tbl *cmdtp, int flag, int argc,
		    char *const argv[])
{
	walkman_early_compare();
	return CMD_RET_SUCCESS;
}

U_BOOT_CMD(ubchg, 1, 0, do_ubchg,
	   "log what U-Boot changed in the always-on blocks since its start", "");
