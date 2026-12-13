// SPDX-License-Identifier: GPL-2.0
/*
 * Sony Walkman (MT8590) boot menu on the video console: Vol+ / Vol- move,
 * Power (or holding a volume key for a second) selects. The menu only
 * shows with Vol- held at power-on (or walkman_menu=1, then the
 * first entry starts after ${menu_timeout} seconds without a key press);
 * otherwise the kernel starts at once, and the menu shows if it fails.
 *
 * Power is the MT6323 PMIC's PWRKEY, read through the PMIC wrapper. The
 * other keys are Sony "ICX" ADC keys on AUXADC channels 0 and 1 (vendor
 * CONFIG_ENABLE_ICX_KEY; the driver is not in the source release). Measured
 * on an NW-A45: channel 1 idles at 4095, Vol- pulls it to ~0 and Vol+ to
 * ~462. A level counts once two samples in a row agree.
 *
 * ${walkman_start} picks what runs without a key held: "kernel" (default),
 * "recovery" or "fastboot". With "fastboot" every start, a watchdog reset
 * included, lands in fastboot, which leaves RAM consoles alone; leaving
 * fastboot shows the menu.
 *
 * The menu writes straight to the video console: stdout stays on the
 * serial port, so messages do not land on top of the menu.
 */

#include <command.h>
#include <fastboot.h>
#include <g_dnl.h>
#include <linux/usb/gadget.h>
#include <u-boot/schedule.h>
#include <dm.h>
#include <env.h>
#include <stdarg.h>
#include <time.h>
#include <vsprintf.h>
#include <video.h>
#include <video_console.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/string.h>

#include "../../../arch/arm/mach-mediatek/mt7623/preloader.h"
#include "walkman.h"

/* PMIC wrapper, WACS2 channel (vendor pwrap_hal.h) */
#define PWRAP_BASE		0x1000d000
#define PWRAP_WACS2_CMD		(PWRAP_BASE + 0x9c)
#define PWRAP_WACS2_RDATA	(PWRAP_BASE + 0xa0)
#define PWRAP_WACS2_VLDCLR	(PWRAP_BASE + 0xa4)
#define  WACS_FSM(x)		(((x) >> 16) & 7)
#define  WACS_FSM_IDLE		0
#define  WACS_FSM_WFVLDCLR	6

/* AUXADC (vendor mt_auxadc_hw.h), immediate mode */
#define AUXADC_BASE		0x11001000
#define AUXADC_CON1		(AUXADC_BASE + 0x004)
#define AUXADC_CON2		(AUXADC_BASE + 0x010)
#define AUXADC_DAT(ch)		(AUXADC_BASE + 0x014 + (ch) * 4)
#define  AUXADC_RDY		BIT(12)
#define AUXADC_MISC		(AUXADC_BASE + 0x094)
#define  AUXADC_PWR_ON		BIT(14)
#define AUXADC_CON_RTP		0x10209404
#define PERI_PDN0_CLR		0x10003010
#define  PERI_AUXADC		BIT(28)
#define KEY_ADC_CHANNELS	2
#define KEY_ADC_VOL		1	/* channel of the volume keys */
#define KEY_ADC_DOWN_MAX	230	/* Vol-: ~0 */
#define KEY_ADC_UP_MAX		800	/* Vol+: ~462 */

/* MT6323 CHRSTATUS: debounced key inputs, 1 = released */
#define MT6323_CHRSTATUS	0x142
#define  PWRKEY_DEB		BIT(1)
#define  FCHRKEY_DEB		BIT(2)

#define HOLD_MS			1000
#define DEFAULT_TIMEOUT		5

/* Screen rows (16x32 font: 30 x 25 characters) */
#define ROW_TITLE		2
#define ROW_FIRST		5
#define ROW_HELP		(ROW_FIRST + ARRAY_SIZE(entries) + 2)
#define ROW_STATUS		(ROW_HELP + 3)

static const struct {
	const char *label;
	const char *cmd;
} entries[] = {
	{ "Boot kernel", "bootwalkman bootimg" },
	{ "Boot recovery", "bootwalkman recovery" },
	{ "Fastboot", "walkfastboot" },
	{ "Reboot", "walkreboot" },
	{ "Power off", "walkpoweroff" },
};

static int wacs2_wait(int state)
{
	ulong start = get_timer(0);

	while (WACS_FSM(readl(PWRAP_WACS2_RDATA)) != state)
		if (get_timer(start) > 10)
			return -ETIMEDOUT;
	return 0;
}

int walkman_pmic_read(u32 reg, u32 *val)
{
	if (WACS_FSM(readl(PWRAP_WACS2_RDATA)) == WACS_FSM_WFVLDCLR)
		writel(1, PWRAP_WACS2_VLDCLR);
	if (wacs2_wait(WACS_FSM_IDLE))
		return -ETIMEDOUT;
	writel((reg >> 1) << 16, PWRAP_WACS2_CMD);
	if (wacs2_wait(WACS_FSM_WFVLDCLR))
		return -ETIMEDOUT;
	*val = readl(PWRAP_WACS2_RDATA) & 0xffff;
	writel(1, PWRAP_WACS2_VLDCLR);
	return 0;
}

static int pmic_write(u32 reg, u32 val)
{
	if (WACS_FSM(readl(PWRAP_WACS2_RDATA)) == WACS_FSM_WFVLDCLR)
		writel(1, PWRAP_WACS2_VLDCLR);
	if (wacs2_wait(WACS_FSM_IDLE))
		return -ETIMEDOUT;
	writel(BIT(31) | (reg >> 1) << 16 | (val & 0xffff), PWRAP_WACS2_CMD);
	return wacs2_wait(WACS_FSM_IDLE);
}

static void adc_init(void)
{
	writel(PERI_AUXADC, PERI_PDN0_CLR);
	setbits_le16(AUXADC_MISC, AUXADC_PWR_ON);
	setbits_le16(AUXADC_CON_RTP, 1);
}

static int adc_wait(ulong reg, u32 mask, u32 val)
{
	ulong start = get_timer(0);

	while ((readw(reg) & mask) != val)
		if (get_timer(start) > 5)
			return -ETIMEDOUT;
	return 0;
}

/* One conversion, 12 bits, or -1 */
static int adc_read(int ch)
{
	if (adc_wait(AUXADC_CON2, 1, 0))
		return -1;
	clrbits_le16(AUXADC_CON1, BIT(ch));
	if (adc_wait(AUXADC_DAT(ch), AUXADC_RDY, 0))
		return -1;
	setbits_le16(AUXADC_CON1, BIT(ch));
	if (adc_wait(AUXADC_DAT(ch), AUXADC_RDY, AUXADC_RDY))
		return -1;
	return readw(AUXADC_DAT(ch)) & 0xfff;
}

static u32 adc_key(int v)
{
	if (v < 0)
		return 0;
	if (v < KEY_ADC_DOWN_MAX)
		return WALKMAN_KEY_DOWN;
	if (v < KEY_ADC_UP_MAX)
		return WALKMAN_KEY_UP;
	return 0;
}

static u32 key_state(u32 *adc, u32 *chr)
{
	static u32 last_vol;
	u32 keys = 0, vol;
	int ch, v;

	*adc = 0;
	for (ch = 0; ch < KEY_ADC_CHANNELS; ch++) {
		v = adc_read(ch);
		if (v >= 0)
			*adc |= v << (16 * ch);
		if (ch != KEY_ADC_VOL)
			continue;
		/* Edges sample in between levels: need two alike */
		vol = adc_key(v);
		if (vol == last_vol)
			keys |= vol;
		last_vol = vol;
	}

	if (walkman_pmic_read(MT6323_CHRSTATUS, chr)) {
		*chr = ~0;
		return keys;
	}
	if (!(*chr & FCHRKEY_DEB))
		keys |= WALKMAN_KEY_DOWN;
	if (!(*chr & PWRKEY_DEB))
		keys |= WALKMAN_KEY_POWER;
	return keys;
}

/* A change worth logging: ADC noise is ignored */
static bool adc_moved(u32 a, u32 b)
{
	return abs((int)(a & 0xffff) - (int)(b & 0xffff)) > 40 ||
	       abs((int)(a >> 16) - (int)(b >> 16)) > 40;
}

u32 walkman_keys(void)
{
	u32 adc, chr;

	return key_state(&adc, &chr);
}

static struct udevice *vcon;

/* printf to the screen only */
static void vprint(const char *fmt, ...)
{
	char buf[128];
	va_list args;

	if (!vcon)
		return;
	va_start(args, fmt);
	vscnprintf(buf, sizeof(buf), fmt, args);
	va_end(args);
	vidconsole_put_string(vcon, buf);
	video_sync(vcon->parent, false);
}

static void at(int row)
{
	vprint("\e[%d;1H\e[K", row);
}

static void draw_entry(int i, bool selected)
{
	at(ROW_FIRST + i);
	vprint(selected ? "  \e[7m %-20s \e[0m" : "   %-20s ", entries[i].label);
}

static void draw(int sel)
{
	int i;

	vprint("\e[2J");
	at(ROW_TITLE);
	vprint("  Sony Walkman  U-Boot");
	for (i = 0; i < ARRAY_SIZE(entries); i++)
		draw_entry(i, i == sel);
	at(ROW_HELP);
	vprint("  Vol+ / Vol-   move");
	at(ROW_HELP + 1);
	vprint("  Power         select");
}

static void status(const char *msg)
{
	at(ROW_STATUS);
	vprint("  %s", msg);
}

/* quiet: nothing on the screen unless it fails (the normal boot) */
/* Index in entries[] for ${walkman_start}: 0 (kernel) if unset or unknown */
static int start_entry(void)
{
	const char *s = env_get("walkman_start");

	if (s && !strcmp(s, "recovery"))
		return 1;
	if (s && !strcmp(s, "fastboot"))
		return 2;
	return 0;
}

static void run_entry(int sel, bool quiet)
{
	int ret;

	printf("menu: %s\n", entries[sel].label);
	if (!quiet)
		vprint("\e[2J\e[H\n  %s\n\n", entries[sel].label);
	if (!strcmp(entries[sel].cmd, "walkfastboot"))
		vprint("  Power or\n  fastboot continue:\n  back to the menu\n");
	ret = run_command(entries[sel].cmd, 0);
	draw(sel);
	if (ret)
		status("failed: see the log");
}

static int do_walkmenu(struct cmd_tbl *cmdtp, int flag, int argc,
		       char *const argv[])
{
	ulong timeout = env_get_ulong("menu_timeout", 10, DEFAULT_TIMEOUT);
	ulong start = get_timer(0), pressed_at = 0;
	u32 keys, prev, kp, chr, last_kp, last_chr;
	bool counting = timeout > 0, held = false;
	const struct boot_argument *ba;
	int sel = 0, left = -1, logged = 0, quiet;

	/* The text console is bound when the display probes: probe it first */
	if (uclass_first_device_err(UCLASS_VIDEO, &vcon) ||
	    uclass_first_device_err(UCLASS_VIDEO_CONSOLE, &vcon)) {
		printf("menu: no video console\n");
		vcon = NULL;
	}

	adc_init();
	key_state(&last_kp, &last_chr);

	/*
	 * A volume key held at power-on stops the countdown; any key held
	 * then (Power, to switch on) is ignored until released.
	 */
	prev = key_state(&last_kp, &last_chr);
	printf("menu: timeout %lu s, keys %x, CHRSTATUS %04x\n", timeout,
	       prev, last_chr & 0xffff);
	ba = walkman_bootarg();
	if (ba)
		printf("menu: boot reason %u, boot mode %u\n", ba->boot_reason,
		       ba->boot_mode);
	/*
	 * After a watchdog reset (a kernel crash) the menu stays: booting
	 * again would overwrite the kernel's RAM console before it is fetched
	 */
	if (prev & WALKMAN_KEY_DOWN || walkman_lkdump_pending()) {
		counting = false;
	} else if (!strcmp(entries[start_entry()].cmd, "walkfastboot")) {
		/* Development: straight to fastboot, menu when it ends */
		run_entry(start_entry(), false);
		counting = false;
	} else if ((ba && !walkman_rebooted() &&
	     (ba->boot_reason == BR_WDT ||
	      ba->boot_reason == BR_WDT_BY_PASS_PWK))) {
		counting = false;
	} else if (env_get_yesno("walkman_menu") != 1) {
		/* No Vol- held: straight to the kernel, menu on failure */
		run_entry(start_entry(), true);
		counting = false;
	}

	draw(sel);

	/*
	 * Keys held at power-on (Vol- for the menu, Power) count only once
	 * released for a while: a held Vol- flickering at the ADC must not
	 * turn into a new press, held long enough to select.
	 */
	for (quiet = 0; quiet < 10; mdelay(10))
		quiet = key_state(&kp, &chr) ? 0 : quiet + 1;
	prev = 0;

	for (;;) {
		keys = key_state(&kp, &chr);

		/* Raw changes go to the log, for finding the keys */
		if ((adc_moved(kp, last_kp) || chr != last_chr) &&
		    logged < 64) {
			printf("menu: ADC0 %4u ADC1 %4u CHRSTATUS %04x\n",
			       kp & 0xffff, kp >> 16, chr & 0xffff);
			last_kp = kp;
			last_chr = chr;
			logged++;
		}

		if (keys & ~prev) {
			/* New press */
			pressed_at = get_timer(0);
			held = false;
			if (counting) {
				counting = false;
				status("");
			}
			if (keys & ~prev & WALKMAN_KEY_POWER) {
				run_entry(sel, false);
				pressed_at = 0;
				keys = walkman_keys();
			}
		} else if (keys && keys == prev && pressed_at && !held &&
			   get_timer(pressed_at) >= HOLD_MS) {
			held = true;
			run_entry(sel, false);
			/* Do not act on the key that selected */
			pressed_at = 0;
			keys = walkman_keys();
		} else if (!keys && prev && pressed_at) {
			if (!held) {
				draw_entry(sel, false);
				if (prev & WALKMAN_KEY_UP)
					sel = sel ? sel - 1 :
					      ARRAY_SIZE(entries) - 1;
				else
					sel = (sel + 1) % ARRAY_SIZE(entries);
				draw_entry(sel, true);
			}
			pressed_at = 0;
		}
		prev = keys;

		if (counting) {
			ulong ms = get_timer(start);
			int n = ms >= timeout * 1000 ? 0 :
				timeout - ms / 1000;

			if (!n) {
				counting = false;
				status("");
				run_entry(0, false);
			} else if (n != left) {
				char msg[32];

				snprintf(msg, sizeof(msg), "%s in %d s",
					 entries[0].label, n);
				status(msg);
				left = n;
			}
		}
		mdelay(10);
	}

	return CMD_RET_SUCCESS;
}

/*
 * USB fastboot as "fastboot usb 0", which only stops on a Ctrl-C from the
 * serial console (there is none): here a Power press stops it too.
 */
static int do_walkfastboot(struct cmd_tbl *cmdtp, int flag, int argc,
			   char *const argv[])
{
	struct udevice *udc;
	bool armed = false;
	ulong polled = 0;
	int ret;

	adc_init();
	ret = udc_device_get_by_index(0, &udc);
	if (ret) {
		printf("fastboot: USB init failed: %d\n", ret);
		return CMD_RET_FAILURE;
	}
	fastboot_init((void *)CONFIG_FASTBOOT_BUF_ADDR, CONFIG_FASTBOOT_BUF_SIZE);
	g_dnl_clear_detach();
	ret = g_dnl_register("usb_dnl_fastboot");
	if (ret)
		goto out_put;

	while (!g_dnl_detach()) {
		/* The Power press that chose this entry has to end first */
		if (get_timer(polled) >= 50) {
			polled = get_timer(0);
			if (!(walkman_keys() & WALKMAN_KEY_POWER)) {
				armed = true;
			} else if (armed) {
				printf("fastboot: stopped by Power\n");
				break;
			}
		}
		schedule();
		dm_usb_gadget_handle_interrupts(udc);
	}

	g_dnl_unregister();
	g_dnl_clear_detach();
out_put:
	udc_device_put(udc);
	/* Wait for the release, so the menu does not select again */
	while (walkman_keys() & WALKMAN_KEY_POWER)
		mdelay(10);
	return ret ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(walkfastboot, 1, 0, do_walkfastboot,
	   "USB fastboot; Power or \"fastboot continue\" ends it", "");

U_BOOT_CMD(walkmenu, 1, 0, do_walkmenu,
	   "boot menu on the screen, driven by the keys", "");

static int do_walkreboot(struct cmd_tbl *cmdtp, int flag, int argc,
			 char *const argv[])
{
	walkman_reboot();
	return CMD_RET_FAILURE;
}

U_BOOT_CMD(walkreboot, 1, 0, do_walkreboot,
	   "reset, then boot normally (not the menu kept after a crash)", "");

/* Sony's charger MCU input (vendor BQ24262_WMPORT_SYS_WAK_STAT_GPIO) */
#define GPIO_DOUT0		0x10005500
#define  SYS_WAK_STAT		BIT(5)	/* GPIO5, high while running */
/* MT6323 RTC (vendor mt_rtc_hw.h) */
#define RTC_BBPU		0x8000
#define  RTC_BBPU_KEY		0x4300
#define  RTC_BBPU_AUTO		BIT(3)
#define RTC_WRTGR		0x803c

/*
 * As the vendor kernel's mt_power_off(): SYS_WAK_STAT low makes the charger
 * MCU push the PMIC power key for about 2 s; once it is released, PWRBB
 * low through the RTC cuts the power. With USB connected the PMIC stays
 * on: then reset, as the kernel does.
 */
static int do_walkpoweroff(struct cmd_tbl *cmdtp, int flag, int argc,
			   char *const argv[])
{
	ulong start;
	u32 chr = 0;

	printf("poweroff: SYS_WAK_STAT low\n");
	clrbits_le32(GPIO_DOUT0, SYS_WAK_STAT);
	mdelay(1000);
	for (start = get_timer(0); get_timer(start) < 3000; mdelay(10))
		if (!walkman_pmic_read(MT6323_CHRSTATUS, &chr) && chr & PWRKEY_DEB)
			break;
	pmic_write(RTC_BBPU, RTC_BBPU_KEY | RTC_BBPU_AUTO);
	pmic_write(RTC_WRTGR, 1);
	mdelay(2000);

	/* Still here: USB power keeps the PMIC on */
	printf("poweroff: still on (CHRSTATUS %04x), resetting\n", chr);
	walkman_reboot();
	return CMD_RET_FAILURE;
}

U_BOOT_CMD(walkpoweroff, 1, 0, do_walkpoweroff, "switch the player off", "");
