// SPDX-License-Identifier: GPL-2.0
/*
 * Sony Walkman (MT8590) backlight.
 *
 * The vendor kernel knows two set-ups, chosen by the panel ID in the
 * board's NVP data:
 *  - OTM8018 panel: TI LM3630 on I2C1 (0x36), enable on GPIO124, PWM input
 *    from the display backlight block (BLS) on GPIO203 (icx_lm3630_bl.c)
 *  - HX8379 panels: no LM3630; brightness is the BLS PWM on GPIO203
 *    (ddp_bls.c), the LCM driver names GPIO124 as backlight enable
 *
 * Polled FIFO-mode driver for the MT65xx-style I2C controller, written from
 * the vendor 3.10 kernel (drivers/misc/mediatek/i2c/mt8590). The preloader
 * muxes SDA0-2/SCL0-2 (GPIO57/58, 75-78) to I2C. GPIO register layout is
 * the MT7623 one (same pin numbering and functions).
 */

#include <errno.h>
#include <time.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/types.h>

#include "walkman.h"

#define PERI_PDN0_CLR		0x10003010
#define PERI_PDN0_STA		0x10003018
#define  PERI_PDN0_I2C(n)	BIT(24 + (n))

#define I2C_BASE(n)		(0x11007000 + 0x1000 * (n))
#define I2C_DATA_PORT		0x00
#define I2C_SLAVE_ADDR		0x04
#define I2C_INTR_MASK		0x08
#define I2C_INTR_STAT		0x0c
#define  I2C_HS_NACKERR		BIT(2)
#define  I2C_ACKERR		BIT(1)
#define  I2C_TRANSAC_COMP	BIT(0)
#define I2C_CONTROL		0x10
#define  I2C_CONTROL_RS		BIT(1)
#define  I2C_CONTROL_CLK_EXT	BIT(3)
#define  I2C_CONTROL_DIR_CHANGE	BIT(4)
#define  I2C_CONTROL_ACKERR_DET	BIT(5)
#define I2C_TRANSFER_LEN	0x14
#define I2C_TRANSAC_LEN		0x18
#define I2C_DELAY_LEN		0x1c
#define I2C_TIMING		0x20
#define I2C_START		0x24
#define I2C_EXT_CONF		0x28
#define I2C_FIFO_STAT		0x30
#define I2C_FIFO_ADDR_CLR	0x38
#define I2C_IO_CONFIG		0x40
#define I2C_HS			0x48
#define I2C_SOFTRESET		0x50
#define I2C_DCM_EN		0x54
#define I2C_DEBUGSTAT		0x64

/*
 * The source is the bus clock / 16 (bus <= 400 MHz, so <= 25 MHz):
 * sample 2, step 63 gives <= 99 kHz, slower if the bus clock is lower.
 */
#define I2C_TIMING_100K		((2 - 1) << 8 | (63 - 1))

#define LM3630_BUS		1
#define LM3630_ADDR		0x36

#define BL_EN_GPIO		124
#define BL_PWM_GPIO		203
#define BL_PWM_MODE		2

#define LM3630_REG_CONTROL	0x00
#define LM3630_REG_CONFIG	0x01
#define LM3630_REG_BOOST	0x02
#define LM3630_REG_BRT_A	0x03
#define LM3630_REG_CURRENT_A	0x05
#define LM3630_REG_REVISION	0x1f
#define LM3630_REG_FILTER	0x50

/* GPIO, MT7623 layout: set/clear registers at +4/+8 */
#define GPIO_BASE		0x10005000

static ulong gpio_dir_reg(int pin)
{
	return GPIO_BASE + (pin < 176 ? 0x10 * (pin / 16) :
			    0xc0 + 0x10 * ((pin - 176) / 16));
}

static int gpio_dir_bit(int pin)
{
	return pin < 176 ? pin % 16 : (pin - 176) % 16;
}

void walkman_gpio_mode(int pin, int mode)
{
	ulong reg = GPIO_BASE + 0x760 + 0x10 * (pin / 5);
	int shift = 3 * (pin % 5);

	clrsetbits_le32(reg, 7 << shift, mode << shift);
}

int walkman_gpio_get_mode(int pin)
{
	return (readl(GPIO_BASE + 0x760 + 0x10 * (pin / 5)) >>
		(3 * (pin % 5))) & 7;
}

void walkman_gpio_output(int pin, int value)
{
	ulong dout = GPIO_BASE + 0x500 + 0x10 * (pin / 16);

	writel(BIT(pin % 16), dout + (value ? 4 : 8));
	writel(BIT(gpio_dir_bit(pin)), gpio_dir_reg(pin) + 4);
}

void walkman_gpio_input(int pin)
{
	writel(BIT(gpio_dir_bit(pin)), gpio_dir_reg(pin) + 8);
}

static void gpio_show(int pin)
{
	printf("  GPIO%d: mode %d, dir %s, out %d, in %d\n", pin,
	       walkman_gpio_get_mode(pin),
	       readl(gpio_dir_reg(pin)) & BIT(gpio_dir_bit(pin)) ? "out" : "in",
	       !!(readl(GPIO_BASE + 0x500 + 0x10 * (pin / 16)) &
		  BIT(pin % 16)),
	       !!(readl(GPIO_BASE + 0x630 + 0x10 * (pin / 16)) &
		  BIT(pin % 16)));
}

static void i2c_reset(ulong base)
{
	writel(1, base + I2C_SOFTRESET);
	writel(I2C_HS_NACKERR | I2C_ACKERR | I2C_TRANSAC_COMP,
	       base + I2C_INTR_STAT);
	writel(1, base + I2C_FIFO_ADDR_CLR);
}

static void i2c_init(int bus)
{
	writel(PERI_PDN0_I2C(bus), PERI_PDN0_CLR);	/* clock on */
	i2c_reset(I2C_BASE(bus));
}

/*
 * One transaction: write @wlen bytes, read @rlen bytes, or both (write,
 * repeated start, read). Each at most 8 (the FIFO size).
 */
static int i2c_xfer(int bus, u8 addr, const u8 *wbuf, int wlen,
		    u8 *rbuf, int rlen)
{
	ulong base = I2C_BASE(bus);
	u32 ctrl = I2C_CONTROL_ACKERR_DET | I2C_CONTROL_CLK_EXT;
	u32 addr_reg = addr << 1;
	ulong start;
	u32 stat;
	int i;

	if (wlen < 0 || wlen > 8 || rlen < 0 || rlen > 8 || !(wlen + rlen))
		return -EINVAL;

	if (wlen && rlen) {
		ctrl |= I2C_CONTROL_RS | I2C_CONTROL_DIR_CHANGE;
		writel(rlen << 8 | wlen, base + I2C_TRANSFER_LEN);
		writel(2, base + I2C_TRANSAC_LEN);
	} else if (rlen) {
		addr_reg |= 1;
		writel(rlen, base + I2C_TRANSFER_LEN);
		writel(1, base + I2C_TRANSAC_LEN);
	} else {
		writel(wlen, base + I2C_TRANSFER_LEN);
		writel(1, base + I2C_TRANSAC_LEN);
	}

	writel(ctrl, base + I2C_CONTROL);
	writel(0x8001, base + I2C_EXT_CONF);		/* <= 100 kHz */
	writel(I2C_TIMING_100K, base + I2C_TIMING);
	writel(readl(base + I2C_HS) & ~1, base + I2C_HS);
	if (!(ctrl & I2C_CONTROL_RS))
		writel(2, base + I2C_DELAY_LEN);
	writel(3, base + I2C_IO_CONFIG);		/* open drain */
	writel(addr_reg, base + I2C_SLAVE_ADDR);
	writel(I2C_HS_NACKERR | I2C_ACKERR | I2C_TRANSAC_COMP,
	       base + I2C_INTR_STAT);
	writel(1, base + I2C_FIFO_ADDR_CLR);
	writel(readl(base + I2C_INTR_MASK) &
	       ~(I2C_HS_NACKERR | I2C_ACKERR | I2C_TRANSAC_COMP),
	       base + I2C_INTR_MASK);
	for (i = 0; i < wlen; i++)
		writel(wbuf[i], base + I2C_DATA_PORT);
	writel(0, base + I2C_DCM_EN);

	writel(1, base + I2C_START);

	start = get_timer(0);
	do {
		stat = readl(base + I2C_INTR_STAT);
		if (stat & (I2C_HS_NACKERR | I2C_ACKERR)) {
			i2c_reset(base);
			return -EREMOTEIO;
		}
		if (stat & I2C_TRANSAC_COMP)
			break;
	} while (get_timer(start) < 50);

	if (!(stat & I2C_TRANSAC_COMP)) {
		printf("  I2C%d %02x: timeout, start %x stat %x fifo %x dbg %x\n",
		       bus, addr, readl(base + I2C_START), stat,
		       readl(base + I2C_FIFO_STAT),
		       readl(base + I2C_DEBUGSTAT));
		i2c_reset(base);
		return -ETIMEDOUT;
	}

	for (i = 0; i < rlen; i++)
		rbuf[i] = readl(base + I2C_DATA_PORT);

	writel(I2C_TRANSAC_COMP, base + I2C_INTR_STAT);
	writel(1, base + I2C_FIFO_ADDR_CLR);

	return 0;
}

/* Read one byte from every address: a read changes nothing on the chip */
void walkman_i2c_scan(int bus)
{
	int addr, found = 0, timeouts = 0;
	u8 val;

	i2c_init(bus);
	printf("I2C%d scan:", bus);
	for (addr = 0x08; addr < 0x78; addr++) {
		int ret = i2c_xfer(bus, addr, NULL, 0, &val, 1);

		if (!ret) {
			printf(" %02x", addr);
			found++;
		} else if (ret == -ETIMEDOUT && ++timeouts > 2) {
			printf(" (stopped: timeouts)");
			break;
		}
	}
	printf("%s\n", found ? "" : " none");
}

static int lm3630_write(u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };

	return i2c_xfer(LM3630_BUS, LM3630_ADDR, buf, 2, NULL, 0);
}

static int lm3630_read(u8 reg, u8 *val)
{
	return i2c_xfer(LM3630_BUS, LM3630_ADDR, &reg, 1, val, 1);
}

void walkman_backlight_show(void)
{
	printf("PERI_PDN0_STA %08x\n", readl(PERI_PDN0_STA));
	gpio_show(57);
	gpio_show(58);
	gpio_show(BL_EN_GPIO);
	gpio_show(BL_PWM_GPIO);
}

/* LM3630 variant (OTM8018 panel) */
int walkman_backlight_lm3630_on(u8 brightness)
{
	u8 rev = 0;
	int ret;

	i2c_init(LM3630_BUS);
	walkman_gpio_output(BL_EN_GPIO, 1);
	mdelay(20);

	ret = lm3630_read(LM3630_REG_REVISION, &rev);
	printf("LM3630: revision %02x (%d)\n", rev, ret);

	ret = lm3630_write(LM3630_REG_FILTER, 0x03);
	ret = ret ?: lm3630_write(LM3630_REG_CONTROL, 0x17);
	/*
	 * Sony uses 0x1b: PWM input on for banks A/B. The PWM comes from the
	 * BLS on GPIO203, which nothing drives yet, so leave PWM off: 0x18
	 * keeps only the feedback enables.
	 */
	ret = ret ?: lm3630_write(LM3630_REG_CONFIG, 0x18);
	ret = ret ?: lm3630_write(LM3630_REG_BOOST, 0x00);
	ret = ret ?: lm3630_write(LM3630_REG_BRT_A, 0x00);
	ret = ret ?: lm3630_write(LM3630_REG_CURRENT_A, 0x17);
	if (!ret) {
		mdelay(20);
		ret = lm3630_write(LM3630_REG_BRT_A, brightness);
	}
	printf("LM3630: init %d\n", ret);

	return ret;
}

/* PWM variant (HX8379 panels): drive the PWM pin high as a GPIO, 100 % */
void walkman_backlight_gpio_on(void)
{
	walkman_gpio_output(BL_EN_GPIO, 1);
	walkman_gpio_mode(BL_PWM_GPIO, 0);
	walkman_gpio_output(BL_PWM_GPIO, 1);
}

/* PWM variant: the pin back to the BLS PWM, as LK hands it to the kernel */
void walkman_backlight_pwm(void)
{
	walkman_gpio_output(BL_EN_GPIO, 1);
	walkman_gpio_mode(BL_PWM_GPIO, BL_PWM_MODE);
}

void walkman_backlight_off(void)
{
	if (!lm3630_write(LM3630_REG_BRT_A, 0x00))
		printf("LM3630: off\n");
	/* Back to the preloader state; LK takes enable high as "set up" */
	walkman_gpio_output(BL_PWM_GPIO, 0);
	walkman_gpio_input(BL_PWM_GPIO);
	walkman_gpio_mode(BL_PWM_GPIO, BL_PWM_MODE);
	walkman_gpio_output(BL_EN_GPIO, 0);
}
