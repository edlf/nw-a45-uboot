// SPDX-License-Identifier: GPL-2.0
/*
 * Sony Walkman (MT8590) eMMC partitions
 *
 * The user area has an MBR with MediaTek-style EBRs (several logical
 * partitions per EBR), which part_dos reads. DOS partitions have no names:
 * the stock names are given here in disk order, the same order as the
 * stock firmware's partition dump. Each partition gets a fastboot raw
 * partition variable, so fastboot flash, erase, fetch and getvar
 * partition-size work by name.
 */

#include <blk.h>
#include <command.h>
#include <env.h>
#include <fastboot.h>
#include <mmc.h>
#include <part.h>
#include <sort.h>
#include <vsprintf.h>
#include <linux/ctype.h>
#include <linux/kernel.h>
#include <linux/string.h>

#include "walkman.h"

#define MAX_PARTS	32

/* Stock names, in order of start sector */
static const char *const stock_names[] = {
	"PRO_INFO", "NVRAM", "PROTECT_F", "PROTECT_S", "SECURE", "UBOOT",
	"BOOTIMG", "RECOVERY", "SECSTATIC", "MISC", "LOGO", "APANIC",
	"TEE1", "TEE2", "KB", "DKB", "XHROME", "ANDSYSIMG", NULL, NULL,
	"NVP",
};

/* fastboot names the usual tools expect */
static const struct {
	const char *alias, *name;
} aliases[] = {
	{ "boot", "bootimg" },
	{ "lk", "uboot" },
};

static struct walkman_part parts[MAX_PARTS];
static int nparts = -1;

static int part_cmp(const void *a, const void *b)
{
	const struct walkman_part *pa = a, *pb = b;

	return pa->start < pb->start ? -1 : pa->start > pb->start;
}

static void set_fastboot_env(const struct walkman_part *p)
{
	char var[48], val[32], name[16];
	int i;

	for (i = 0; p->name[i] && i < sizeof(name) - 1; i++)
		name[i] = tolower(p->name[i]);
	name[i] = '\0';

	snprintf(var, sizeof(var), "fastboot_raw_partition_%s", name);
	snprintf(val, sizeof(val), "0x%x 0x%x", p->start, p->size);
	env_set(var, val);
}

int walkman_parts_scan(void)
{
	struct disk_partition info;
	struct blk_desc *desc;
	struct mmc *mmc;
	char var[48];
	int i, n = 0;

	if (nparts >= 0)
		return nparts;

	mmc = find_mmc_device(0);
	if (!mmc || mmc_init(mmc))
		return -ENODEV;
	desc = mmc_get_blk_desc(mmc);

	for (i = 1; i <= 64 && n < MAX_PARTS; i++) {
		if (part_get_info(desc, i, &info))
			continue;
		/* part_dos returns the MBR's extended container as well */
		if (info.sys_ind == 0x05 || info.sys_ind == 0x0f ||
		    info.sys_ind == 0x85)
			continue;
		/*
		 * The MediaTek tables also hold an entry at sector 0 (the
		 * MBR/EBR area) and a last one sized past the end of the
		 * disk ("rest of the disk"): drop the first, clamp the last.
		 */
		if (info.start < 0x400 || info.start >= desc->lba) {
			printf("parts: skipping %d (0x" LBAF " 0x" LBAF
			       ", type 0x%x)\n", i, info.start, info.size,
			       info.sys_ind);
			continue;
		}
		if (info.size > desc->lba - info.start)
			info.size = desc->lba - info.start;
		parts[n].start = info.start;
		parts[n].size = info.size;
		parts[n].num = i;
		n++;
	}
	if (!n) {
		printf("parts: no partition table\n");
		return -ENOENT;
	}

	qsort(parts, n, sizeof(parts[0]), part_cmp);
	for (i = 0; i < n; i++) {
		if (i < ARRAY_SIZE(stock_names) && stock_names[i])
			strlcpy(parts[i].name, stock_names[i],
				sizeof(parts[i].name));
		else
			snprintf(parts[i].name, sizeof(parts[i].name),
				 "PART%d", parts[i].num);
		set_fastboot_env(&parts[i]);
	}
	for (i = 0; i < ARRAY_SIZE(aliases); i++) {
		snprintf(var, sizeof(var), "fastboot_partition_alias_%s",
			 aliases[i].alias);
		env_set(var, aliases[i].name);
	}

	nparts = n;
	return n;
}

const struct walkman_part *walkman_part_get(int index)
{
	if (walkman_parts_scan() <= index || index < 0)
		return NULL;
	return &parts[index];
}

const struct walkman_part *walkman_part_find(const char *name)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(aliases); i++)
		if (!strcasecmp(name, aliases[i].alias))
			name = aliases[i].name;

	for (i = 0; walkman_part_get(i); i++)
		if (!strcasecmp(name, parts[i].name))
			return &parts[i];
	return NULL;
}

static void part_line(const struct walkman_part *p, char *buf, size_t len)
{
	snprintf(buf, len, "%-10s 0x%08x 0x%08x %5u MiB", p->name, p->start,
		 p->size, p->size / 2048);
}

/* fastboot "oem partitions": one INFO line per partition */
int fastboot_oem_partition_line(int index, char *buf, size_t len)
{
	const struct walkman_part *p;

	if (!index) {
		snprintf(buf, len, "name       start      sectors");
		return 0;
	}
	p = walkman_part_get(index - 1);
	if (!p)
		return -ENOENT;
	part_line(p, buf, len);
	return 0;
}

static int do_parts(struct cmd_tbl *cmdtp, int flag, int argc,
		    char *const argv[])
{
	const struct walkman_part *p;
	char line[64];
	int i;

	if (walkman_parts_scan() < 0)
		return CMD_RET_FAILURE;

	printf("name       start      sectors\n");
	for (i = 0; (p = walkman_part_get(i)); i++) {
		part_line(p, line, sizeof(line));
		printf("%s\n", line);
	}
	return CMD_RET_SUCCESS;
}

U_BOOT_CMD(parts, 1, 0, do_parts,
	   "list the eMMC partitions (fastboot names in lower case)", "");
