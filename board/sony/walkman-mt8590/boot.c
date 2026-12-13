// SPDX-License-Identifier: GPL-2.0
/*
 * Sony Walkman (MT8590): start the vendor 3.10 kernel the way the stock LK
 * does.
 *
 * BOOTIMG and RECOVERY hold Android v0 boot images whose kernel and
 * ramdisk each start with a 512-byte MediaTek header; a bare zImage (DTB
 * appended or not) written to the partition boots too, without a ramdisk. The kernel is an ATAG
 * kernel (machine 8590): it needs ATAG_MEM (it reserves its frame buffer
 * from the last bank), takes the boot mode from ATAG_BOOT and appends
 * the ATAG_CMDLINE arguments to its built-in command line. The display
 * driver takes over the panel U-Boot set up when "lcm=" names it.
 */

#include <blk.h>
#include <command.h>
#include <cpu_func.h>
#include <env.h>
#include <gzip.h>
#include <image.h>
#include <malloc.h>
#include <android_image.h>
#include <mmc.h>
#include <asm/global_data.h>
#include <asm/setup.h>
#include <memalign.h>
#include <asm/unaligned.h>
#include <linux/ctype.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/string.h>

#include "../../../arch/arm/mach-mediatek/mt7623/preloader.h"
#include "walkman.h"

DECLARE_GLOBAL_DATA_PTR;

#define MACH_TYPE_MT8590	8590

/* The stock LK's kernel address: the image header's, offset to DRAM */
#define KERNEL_ADDR		0x80008000
/*
 * Not LK's 0x81000000: a zImage of a mainline kernel decompresses past
 * that (13 MiB) and moves itself above the result, over the ramdisk. Put
 * it above the first 128 MiB, as Documentation/arch/arm/booting.rst
 * advises, and below the logo and staging areas.
 */
#define RAMDISK_ADDR		0x88000000
#define TAGS_ADDR		0x80000100
/* Where the whole boot image is read first: clear of the fastboot buffer */
#define STAGING_ADDR		0x90000000
/* LOGO partition image 0, unpacked here (below the lkdump area) */
#define LOGO_SRC_ADDR		0x8c000000
#define LOGO_ADDR		0x8c400000
#define LOGO_MAX_SRC		SZ_4M
#define LOGO_W			480
#define LOGO_H			854	/* stock images are taller than the panel */
#define STAGING_MAX		(64 * SZ_1M)

#define MTK_HDR_MAGIC		0x58881688
#define MTK_HDR_SIZE		512

/* ARM zImage header words (arch/arm/boot/compressed/head.S) */
#define ZIMAGE_MAGIC_OFF	0x24
#define ZIMAGE_START_OFF	0x28
#define ZIMAGE_END_OFF		0x2c
#define ZIMAGE_MAGIC		0x016f2818
#define ZIMAGE_FDT_MAGIC	0xd00dfeed

/* MediaTek tags (vendor arch/arm/include/asm/setup.h, mt_devinfo.h) */
#define ATAG_BOOT		0x41000802
#define ATAG_DEVINFO_DATA	0x41000804
#define ATAG_MDINFO_DATA	0x41000806
#define DEVINFO_WORDS		48

/*
 * Device info (efuse words) as the stock LK passes them, which the kernel
 * reads for thermal sensor calibration (41-43), USB PHY tuning (14),
 * NAND, Mali and TV-out (3). Index -> EFUSE (0x10206000) offset, found by
 * matching the LK tag (lkdump) with an efuse dump; the other indices
 * were 0 there and are left 0. Index 20 is the chip code.
 */
#define EFUSE_BASE		0x10206000
static const struct {
	u8 index;
	u16 offset;
} devinfo_map[] = {
	{ 3, 0x040 }, { 4, 0x044 }, { 6, 0x060 }, { 12, 0x140 },
	{ 13, 0x144 }, { 15, 0x174 }, { 26, 0x1c0 }, { 27, 0x1c4 },
	{ 40, 0x420 }, { 41, 0x424 }, { 42, 0x428 }, { 43, 0x42c },
	{ 44, 0x430 }, { 45, 0x434 }, { 46, 0x438 }, { 47, 0x43c },
};
#define DEVINFO_CHIP_INDEX	20

/* Vendor icx_pm_helper values */
#define ICX_BOOT_OPTION_NORMAL		0
#define ICX_BOOT_OPTION_RECOVERY	1
/* Bits 0-2: panel/backlight; 0 = OTM8018 + LM3630, 1-7 = HX8379 + PWM */
#define ICX_SYSINFO_HX8379		0x1

#define LCM_NAME		"hx8379c_vdo_cmd"

/*
 * The kernel's frame buffer reservation at the top of the last memory bank
 * (mt_devs.c FB_START/FB_SIZE, DISP_GetVRamSize() for this panel: three
 * 480x800x4 pages, the assertion layer and a working buffer, rounded up
 * to 1 MiB): 6 MiB below the end of the 483 MiB the preloader reports,
 * where the stock LK's frame buffer starts too (0x9dd00000).
 * walkman_fb_size overrides it. KERNEL_FB_SIZE is in walkman.h.
 */

struct tag_boot {
	u32 bootmode;
};

/*
 * Sony NVP partition, read in 512-byte blocks as the stock LK does: block
 * 16 is a table of u32 block numbers (entry 0: system info), block 17 a
 * table of u16 zone numbers in units of 16 blocks (entry 0: model ID,
 * entry 2: serial number). Each value is at the start of its block.
 */
#define NVP_BLK_MIN		0x40
#define NVP_BLK_MAX		0x7fff

struct nvp_info {
	bool sysinfo_ok, modelid_ok;
	u32 sysinfo, modelid;
	char serial[17];
};

static int nvp_block(struct blk_desc *desc, const struct walkman_part *p,
		     u32 blk, u8 *buf)
{
	if (blk < NVP_BLK_MIN || blk > NVP_BLK_MAX || blk >= p->size)
		return -EINVAL;
	return blk_dread(desc, p->start + blk, 1, buf) == 1 ? 0 : -EIO;
}

static void nvp_read(struct blk_desc *desc, struct nvp_info *nvp)
{
	const struct walkman_part *p = walkman_part_find("NVP");
	ALLOC_CACHE_ALIGN_BUFFER(u8, tbl, 512);
	ALLOC_CACHE_ALIGN_BUFFER(u8, buf, 512);
	int i;

	memset(nvp, 0, sizeof(*nvp));
	if (!p || p->size <= 17) {
		printf("boot: no NVP partition\n");
		return;
	}

	if (blk_dread(desc, p->start + 16, 1, tbl) == 1 &&
	    !nvp_block(desc, p, get_unaligned_le32(tbl), buf)) {
		nvp->sysinfo = get_unaligned_le32(buf);
		nvp->sysinfo_ok = true;
	}
	if (blk_dread(desc, p->start + 17, 1, tbl) == 1) {
		if (!nvp_block(desc, p, get_unaligned_le16(tbl) << 4, buf)) {
			nvp->modelid = get_unaligned_le32(buf);
			nvp->modelid_ok = true;
		}
		if (!nvp_block(desc, p, get_unaligned_le16(tbl + 4) << 4,
			       buf)) {
			for (i = 0; i < 16 && isalnum(buf[i]); i++)
				nvp->serial[i] = buf[i];
			nvp->serial[i] = '\0';
		}
	}
	printf("boot: NVP sysinfo %s0x%08x, modelid %s0x%08x, serial \"%s\"\n",
	       nvp->sysinfo_ok ? "" : "(none) ", nvp->sysinfo,
	       nvp->modelid_ok ? "" : "(none) ", nvp->modelid, nvp->serial);
}

/* Strip the MediaTek header; returns the payload size */
static u32 mtk_payload(const u8 **data, u32 size)
{
	const u32 *hdr = (const u32 *)*data;

	if (size < MTK_HDR_SIZE || hdr[0] != MTK_HDR_MAGIC)
		return size;
	*data += MTK_HDR_SIZE;
	return min(hdr[1], size - MTK_HDR_SIZE);
}

static u32 dram_size(void)
{
	const struct boot_argument *ba = walkman_bootarg();
	u32 size = 0;
	int i;

	if (ba && ba->dram_rank_num <= ARRAY_SIZE(ba->dram_rank_size))
		for (i = 0; i < ba->dram_rank_num; i++)
			size += ba->dram_rank_size[i];
	return size ?: gd->ram_size;
}

static u32 kernel_fb_size(void)
{
	return env_get_hex("walkman_fb_size", KERNEL_FB_SIZE);
}

static u32 kernel_fb_base(void)
{
	return CFG_SYS_SDRAM_BASE + dram_size() - kernel_fb_size();
}

static struct tag *setup_tags(const char *cmdline, u32 initrd, u32 initrd_size,
			      u32 boot_mode, bool display_kept)
{
	struct tag *t = (struct tag *)TAGS_ADDR;

	t->hdr.tag = ATAG_CORE;
	t->hdr.size = tag_size(tag_core);
	t->u.core.flags = 0;
	t->u.core.pagesize = 0;
	t->u.core.rootdev = 0;
	t = tag_next(t);

	t->hdr.tag = ATAG_MEM;
	t->hdr.size = tag_size(tag_mem32);
	t->u.mem.start = CFG_SYS_SDRAM_BASE;
	t->u.mem.size = dram_size();
	t = tag_next(t);

	t->hdr.tag = ATAG_BOOT;
	t->hdr.size = tag_size(tag_boot);
	((struct tag_boot *)&t->u)->bootmode = boot_mode;
	t = tag_next(t);

	/* Device info: 48 words, then their count */
	t->hdr.tag = ATAG_DEVINFO_DATA;
	t->hdr.size = (sizeof(struct tag_header) >> 2) + DEVINFO_WORDS + 1;
	{
		u32 *d = (u32 *)&t->u;
		int i;

		memset(d, 0, (DEVINFO_WORDS + 1) * 4);
		for (i = 0; i < ARRAY_SIZE(devinfo_map); i++)
			d[devinfo_map[i].index] =
				readl(EFUSE_BASE + devinfo_map[i].offset);
		d[DEVINFO_CHIP_INDEX] = 0x8590;
		d[DEVINFO_WORDS] = DEVINFO_WORDS;
		printf("boot: devinfo 3 %08x 12 %08x 26 %08x 41 %08x 42 %08x 43 %08x 47 %08x\n",
		       d[3], d[12], d[26], d[41], d[42], d[43], d[47]);
	}
	t = tag_next(t);

	/* Modem types from the preloader (no modem here, but LK passes it) */
	if (walkman_bootarg()) {
		t->hdr.tag = ATAG_MDINFO_DATA;
		t->hdr.size = (sizeof(struct tag_header) >> 2) + 1;
		memcpy(&t->u, walkman_bootarg()->md_type, 4);
		t = tag_next(t);
	}

	/*
	 * The frame buffer tag is what tells the kernel the panel is already
	 * set up (mt_devs.c: base and size equal to its own reservation =>
	 * mtkfb_set_lcm_inited(1)). Without it the kernel resets the panel and
	 * sends the init table while the video stream still runs, and the
	 * panel ends up showing a negative until a display off/on.
	 */
	if (display_kept) {
		u32 fb_size = kernel_fb_size();

		t->hdr.tag = ATAG_VIDEOLFB;
		t->hdr.size = tag_size(tag_videolfb);
		t->u.videolfb.lfb_width = 480;
		t->u.videolfb.lfb_height = 800;
		t->u.videolfb.lfb_depth = 16;
		t->u.videolfb.lfb_linelength = 480 * 2;
		t->u.videolfb.lfb_base = kernel_fb_base();
		t->u.videolfb.lfb_size = fb_size;
		t = tag_next(t);
	}

	if (initrd_size) {
		t->hdr.tag = ATAG_INITRD2;
		t->hdr.size = tag_size(tag_initrd);
		t->u.initrd.start = initrd;
		t->u.initrd.size = initrd_size;
		t = tag_next(t);
	}

	t->hdr.tag = ATAG_CMDLINE;
	t->hdr.size = (sizeof(struct tag_header) + strlen(cmdline) + 1 + 3) >> 2;
	strcpy(t->u.cmdline.cmdline, cmdline);
	t = tag_next(t);

	t->hdr.tag = ATAG_NONE;
	t->hdr.size = 0;

	return (struct tag *)TAGS_ADDR;
}

/* androidboot.bootreason, by preloader boot_reason (vendor LK) */
static const char *const boot_reasons[] = {
	"power_key", "usb", "rtc", "wdt", "wdt_by_pass_pwk",
	"tool_by_pass_pwk", "2sec_reboot", "unknown",
};

static void make_cmdline(char *buf, size_t len, bool recovery,
			 const char *img_cmdline, const struct nvp_info *nvp)
{
	const struct boot_argument *ba = walkman_bootarg();
	u32 reason = ba ? ba->boot_reason : BR_UNKNOWN;
	const char *extra = env_get("bootargs");
	char serial[48] = "";
	struct mmc *mmc;
	u32 emmc_serial = 0;

	if (nvp->serial[0])
		snprintf(serial, sizeof(serial), " androidboot.serialno=%s",
			 nvp->serial);

	if (reason >= ARRAY_SIZE(boot_reasons))
		reason = BR_UNKNOWN;
	mmc = find_mmc_device(0);
	if (mmc && !mmc_init(mmc))
		emmc_serial = (mmc->cid[2] & 0xffff) << 16 | mmc->cid[3] >> 16;

	/* The kernel drops console=, root=, lk_t= and pl_t= from these */
	snprintf(buf, len,
		 "lcm=1-%s fps=6078 vram=%lu printk.disable_uart=0 "
		 "mmc_core.emmc_boot_serial=0x%08x leds_drv.brightness=255 "
		 "androidboot.bootreason=%s "
		 "boot_reason=%u androidboot.hardware=icx "
		 "icx_pm_helper.icx_boot_option=%d "
		 "icx_pm_helper.icx_boot_reason=0x%x "
		 "icx_pm_helper.icx_sysinfo=0x%08lx "
		 "icx_pm_helper.icx_modelid=0x%08lx%s%s%s%s%s",
		 LCM_NAME, env_get_hex("walkman_fb_size", KERNEL_FB_SIZE),
		 emmc_serial, boot_reasons[reason], reason,
		 recovery ? ICX_BOOT_OPTION_RECOVERY : ICX_BOOT_OPTION_NORMAL,
		 reason,
		 env_get_hex("walkman_sysinfo", nvp->sysinfo_ok ?
			     nvp->sysinfo : ICX_SYSINFO_HX8379),
		 env_get_hex("walkman_modelid", nvp->modelid),
		 serial, *img_cmdline ? " " : "", img_cmdline,
		 extra ? " " : "", extra ?: "");
}

/*
 * Pin and eMMC controller bits that stock LK leaves differently from the
 * preloader, and that the kernel inherits without setting them again:
 * GPIO direction, pulls and output levels (dir 0x000, pullen 0x150,
 * pullsel 0x280, dout 0x500), the MSDC0 pad controls and MSDC3 PATCH_BIT0/1
 * (BLKNUM_SEL, GET_BUSY_MARGIN, single burst off). Taken from an lkdump
 * comparison: { address, bits that differ, LK's value of those bits }.
 * walkman_lk_pins=0 leaves U-Boot's state.
 */
static const struct {
	ulong addr;
	u32 mask, val;
} lk_pins[] = {
	{ 0x10005000, 0x00000040, 0x00000000 },
	{ 0x10005010, 0x000001c0, 0x00000040 },
	{ 0x10005030, 0x0000014d, 0x0000014d },
	{ 0x10005070, 0x00001126, 0x00001126 },
	{ 0x100050c0, 0x00001000, 0x00001000 },
	{ 0x100050d0, 0x00000880, 0x00000880 },
	{ 0x100050e0, 0x00000002, 0x00000002 },
	{ 0x10005150, 0x00002000, 0x00002000 },
	{ 0x10005160, 0x000001c0, 0x00000180 },
	{ 0x10005170, 0x0000ab9a, 0x00000380 },
	{ 0x10005180, 0x0000015d, 0x00000000 },
	{ 0x100051a0, 0x00000002, 0x00000000 },
	{ 0x100051b0, 0x00000100, 0x00000100 },
	{ 0x100051c0, 0x00001126, 0x00000000 },
	{ 0x10005200, 0x00003000, 0x00000000 },
	{ 0x10005210, 0x00000080, 0x00000000 },
	{ 0x10005220, 0x00000002, 0x00000000 },
	{ 0x10005280, 0x00000020, 0x00000000 },
	{ 0x10005290, 0x00000020, 0x00000020 },
	{ 0x100052a0, 0x00000480, 0x00000000 },
	{ 0x100052b0, 0x00000040, 0x00000000 },
	{ 0x100052d0, 0x00000002, 0x00000000 },
	{ 0x10005390, 0x00000040, 0x00000040 },
	{ 0x10005500, 0x00000040, 0x00000000 },
	{ 0x10005510, 0x00000100, 0x00000000 },
	{ 0x10005cc0, 0x00000200, 0x00000000 },
	{ 0x10005cf0, 0x00000020, 0x00000000 },
	{ 0x10005d00, 0x00000022, 0x00000000 },
	{ 0x112c00b0, 0x00010000, 0x00010000 },
	{ 0x112c00b4, 0x00014040, 0x00000040 },
};

static void walkman_lk_pin_state(void)
{
	int i;

	if (env_get_yesno("walkman_lk_pins") == 0)
		return;
	for (i = 0; i < ARRAY_SIZE(lk_pins); i++)
		clrsetbits_le32(lk_pins[i].addr, lk_pins[i].mask, lk_pins[i].val);
}

/*
 * The stock boot splash: image 0 of the MediaTek logo file in LOGO (after a
 * 512-byte header: count, total size, offsets from there; each image a zlib
 * stream of 480x854 RGB565). Returns its unpacked address, 0 if none.
 * walkman_logo=0 keeps U-Boot's own screen.
 */
static ulong walkman_logo_load(struct blk_desc *desc)
{
	const struct walkman_part *p = walkman_part_find("LOGO");
	ALLOC_CACHE_ALIGN_BUFFER(u32, tbl, 512 / 4);
	u32 start, len, first, sectors;
	unsigned long out;
	u8 *src = (u8 *)LOGO_SRC_ADDR;

	if (env_get_yesno("walkman_logo") == 0 || !p || p->size < 2)
		return 0;
	if (blk_dread(desc, p->start + 1, 1, tbl) != 1)
		return 0;
	if (!tbl[0] || tbl[0] > 120 || tbl[2] < 8 + 4 * tbl[0])
		goto bad;
	start = tbl[2];
	len = (tbl[0] > 1 ? tbl[3] : tbl[1]) - start;
	if (len < 16 || len > LOGO_MAX_SRC - 512)
		goto bad;
	first = 1 + start / 512;
	sectors = DIV_ROUND_UP(start % 512 + len, 512);
	if (first + sectors > p->size ||
	    blk_dread(desc, p->start + first, sectors, src) != sectors)
		goto bad;
	src += start % 512;
	if (src[0] != 0x78)	/* zlib, deflate */
		goto bad;
	out = len;
	if (zunzip((void *)LOGO_ADDR, LOGO_W * LOGO_H * 2, src, &out, 1, 2) ||
	    out < LOGO_W * 800 * 2)	/* at least the 480x800 panel */
		goto bad;
	printf("boot: logo image 0, %u bytes unpacked to %lu\n", len, out);
	return LOGO_ADDR;
bad:
	printf("boot: no usable logo (%08x %08x %08x)\n", tbl[0], tbl[1], tbl[2]);
	return 0;
}

/* What a loader found in the partition, still in the staging buffer */
struct boot_payload {
	const u8 *kernel;
	u32 ksize;
	const u8 *ramdisk;
	u32 rsize;
	const char *cmdline;	/* the image's own arguments */
};

static int read_staging(struct blk_desc *desc, const struct walkman_part *p,
			u32 bytes)
{
	u32 sectors = DIV_ROUND_UP(bytes, 512);

	if (bytes > STAGING_MAX || sectors > p->size) {
		printf("boot: image too large (%u bytes)\n", bytes);
		return -EFBIG;
	}
	if (blk_dread(desc, p->start, sectors, (void *)STAGING_ADDR) != sectors) {
		printf("boot: read failed\n");
		return -EIO;
	}
	return 0;
}

/* An Android v0 boot image, kernel and ramdisk maybe behind MediaTek headers */
static int load_android(struct blk_desc *desc, const struct walkman_part *p,
			struct boot_payload *bp)
{
	struct andr_boot_img_hdr_v0 *hdr = (void *)STAGING_ADDR;
	u32 page;
	int ret;

	page = hdr->page_size;
	if (page < 512 || page > SZ_64K || (page & (page - 1))) {
		printf("boot: bad page size %u\n", page);
		return -EINVAL;
	}
	printf("boot: %s kernel %u, ramdisk %u bytes\n", p->name,
	       hdr->kernel_size, hdr->ramdisk_size);
	ret = read_staging(desc, p, page + ALIGN(hdr->kernel_size, page) +
				    ALIGN(hdr->ramdisk_size, page));
	if (ret)
		return ret;

	bp->kernel = (const u8 *)hdr + page;
	bp->ramdisk = bp->kernel + ALIGN(hdr->kernel_size, page);
	bp->ksize = mtk_payload(&bp->kernel, hdr->kernel_size);
	bp->rsize = mtk_payload(&bp->ramdisk, hdr->ramdisk_size);
	hdr->cmdline[ANDR_BOOT_ARGS_SIZE - 1] = '\0';
	bp->cmdline = (const char *)hdr->cmdline;
	return 0;
}

/*
 * A bare zImage written to the partition (maybe behind a MediaTek header),
 * with or without a DTB appended: its size comes from the zImage header,
 * an FDT right after it is taken along. No ramdisk; the command line is
 * the board's plus ${bootargs}, so give root= there.
 */
static int load_zimage(struct blk_desc *desc, const struct walkman_part *p,
		       struct boot_payload *bp)
{
	const u8 *buf = (const u8 *)STAGING_ADDR;
	u32 off = 0, zsize, dtsize = 0;
	const u8 *z;
	int ret;

	if (get_unaligned_le32(buf) == MTK_HDR_MAGIC)
		off = MTK_HDR_SIZE;
	z = buf + off;
	if (get_unaligned_le32(z + ZIMAGE_MAGIC_OFF) != ZIMAGE_MAGIC)
		return -ENOENT;
	zsize = get_unaligned_le32(z + ZIMAGE_END_OFF) -
		get_unaligned_le32(z + ZIMAGE_START_OFF);
	if (zsize < ZIMAGE_END_OFF + 4 || zsize > STAGING_MAX) {
		printf("boot: bad zImage size %u\n", zsize);
		return -EINVAL;
	}

	/* The zImage and the header of a DTB that may follow it */
	ret = read_staging(desc, p, min(off + zsize + 8, p->size * 512));
	if (ret)
		return ret;
	if (off + zsize + 8 <= p->size * 512 &&
	    get_unaligned_be32(z + zsize) == ZIMAGE_FDT_MAGIC) {
		dtsize = get_unaligned_be32(z + zsize + 4);
		if (dtsize < 8 || dtsize > SZ_1M) {
			printf("boot: bad appended DTB size %u\n", dtsize);
			return -EINVAL;
		}
		ret = read_staging(desc, p, off + zsize + dtsize);
		if (ret)
			return ret;
	}
	printf("boot: %s zImage %u bytes, %s\n", p->name, zsize,
	       dtsize ? "DTB appended" : "no DTB appended");

	bp->kernel = z;
	bp->ksize = zsize + dtsize;
	bp->ramdisk = NULL;
	bp->rsize = 0;
	bp->cmdline = "";
	return 0;
}

int walkman_boot_kernel(const char *name)
{
	const struct walkman_part *p = walkman_part_find(name);
	struct boot_payload bp;
	struct blk_desc *desc;
	struct nvp_info nvp;
	bool recovery, display_off;
	char *cmdline;
	struct tag *tags;
	void (*entry)(int zero, int arch, struct tag *params);
	int ret;

	if (!p) {
		printf("boot: no partition %s\n", name);
		return -ENOENT;
	}
	recovery = !strcmp(p->name, "RECOVERY");
	desc = blk_get_dev("mmc", 0);
	if (!desc)
		return -ENODEV;

	if (blk_dread(desc, p->start, 4, (void *)STAGING_ADDR) != 4) {
		printf("boot: read failed\n");
		return -EIO;
	}
	if (!memcmp((void *)STAGING_ADDR, ANDR_BOOT_MAGIC, ANDR_BOOT_MAGIC_SIZE))
		ret = load_android(desc, p, &bp);
	else
		ret = load_zimage(desc, p, &bp);
	if (ret == -ENOENT)
		printf("boot: %s holds neither an Android boot image nor a zImage\n",
		       p->name);
	if (ret)
		return ret;

	/* Copied below U-Boot, which runs at CONFIG_TEXT_BASE */
	if (KERNEL_ADDR + bp.ksize > CONFIG_TEXT_BASE) {
		printf("boot: kernel too large (%u bytes)\n", bp.ksize);
		return -EFBIG;
	}
	memmove((void *)KERNEL_ADDR, bp.kernel, bp.ksize);
	if (bp.rsize)
		memmove((void *)RAMDISK_ADDR, bp.ramdisk, bp.rsize);

	cmdline = malloc(COMMAND_LINE_SIZE);
	if (!cmdline)
		return -ENOMEM;
	nvp_read(desc, &nvp);
	make_cmdline(cmdline, COMMAND_LINE_SIZE, recovery, bp.cmdline, &nvp);
	display_off = env_get_yesno("walkman_display_off") == 1;
	tags = setup_tags(cmdline, RAMDISK_ADDR, bp.rsize,
			  recovery ? RECOVERY_BOOT : NORMAL_BOOT,
			  !display_off && walkman_display_is_on());

	printf("boot: zImage %u bytes at 0x%x, ramdisk %u at 0x%x, %u MiB\n",
	       bp.ksize, KERNEL_ADDR, bp.rsize, RAMDISK_ADDR, dram_size() >> 20);
	printf("boot: %s\n", cmdline);
	printf("boot: starting kernel\n");

	/*
	 * The kernel takes over the running display as initialised (frame
	 * buffer tag): it does not set up the panel again.
	 * walkman_display_off=1 switches it off first and leaves the tag out,
	 * so the kernel sets the panel up itself.
	 */
	if (display_off)
		walkman_display_off();
	else
		walkman_display_handover(kernel_fb_base(), kernel_fb_size(),
					 walkman_logo_load(desc));

	walkman_emmc_reset();
	walkman_lk_pin_state();
	walkman_early_compare();
	entry = (void *)KERNEL_ADDR;
	cleanup_before_linux();
	entry(0, MACH_TYPE_MT8590, tags);
	return -EFAULT;
}

static int do_bootwalkman(struct cmd_tbl *cmdtp, int flag, int argc,
			  char *const argv[])
{
	return walkman_boot_kernel(argc > 1 ? argv[1] : "BOOTIMG") ?
	       CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(bootwalkman, 2, 0, do_bootwalkman,
	   "start a kernel from a boot image or bare zImage partition",
	   "[bootimg|recovery] - default bootimg; ${bootargs} is appended,\n"
	   "    icx sysinfo/modelid come from the NVP partition;\n"
	   "    ${walkman_sysinfo} / ${walkman_modelid} override them");
