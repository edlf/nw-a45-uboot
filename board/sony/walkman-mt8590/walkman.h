/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __WALKMAN_H
#define __WALKMAN_H

#include <linux/types.h>

/* Console log area: the last 64 KiB of the 384 KiB LK partition */

void walkman_gpio_mode(int pin, int mode);
int walkman_gpio_get_mode(int pin);
void walkman_gpio_output(int pin, int value);
void walkman_gpio_input(int pin);

void walkman_i2c_scan(int bus);

void walkman_backlight_show(void);
int walkman_backlight_lm3630_on(u8 brightness);
void walkman_backlight_gpio_on(void);
void walkman_backlight_off(void);
void walkman_backlight_pwm(void);

int walkman_display_init(u32 bgcolor, ulong fb);
void walkman_display_off(void);
int walkman_pmic_read(u32 reg, u32 *val);
void walkman_early_compare(void);
void walkman_reboot(void);
bool walkman_rebooted(void);
void walkman_display_handover(ulong kernel_fb, ulong kernel_fb_size,
			      ulong logo);
bool walkman_display_is_on(void);
void walkman_lkdump_report(void);
bool walkman_lkdump_pending(void);

struct boot_argument;
/* Copy of the preloader's argument block, NULL if there was none */
const struct boot_argument *walkman_bootarg(void);

/* eMMC user-area partitions, named as in the stock firmware */
struct walkman_part {
	char name[16];
	u32 start;		/* sectors */
	u32 size;		/* sectors */
	int num;		/* DOS partition number */
};

int walkman_parts_scan(void);
const struct walkman_part *walkman_part_get(int index);
const struct walkman_part *walkman_part_find(const char *name);

/* Keys: Vol+ (keypad), Vol- and Power (PMIC) */
#define WALKMAN_KEY_UP		BIT(0)
#define WALKMAN_KEY_DOWN	BIT(1)
#define WALKMAN_KEY_POWER	BIT(2)
u32 walkman_keys(void);

int walkman_boot_kernel(const char *part);

void walkman_emmc_reset(void);

/*
 * The kernel's frame buffer reservation at the top of RAM (see boot.c).
 * U-Boot relocates below it, so the whole reservation is free for the
 * boot logo hand-over.
 */
#define KERNEL_FB_SIZE		0x600000

#endif
