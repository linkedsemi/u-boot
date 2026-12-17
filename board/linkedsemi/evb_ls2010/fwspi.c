// SPDX-License-Identifier: GPL-2.0+

#include <dm.h>
#include <dm/ofnode.h>
#include <dm/uclass.h>
#include <fdtdec.h>
#include <linux/kernel.h>
#include <linux/err.h>
#include <linux/printk.h>
#include <regmap.h>
#include <syscon.h>

#include "fwspi.h"

struct evb_ls2010_reg_write {
	u8 map;
	u16 offset;
	u32 mask;
	u32 value;
};

static const fdt_addr_t fwspi_syscon_bases[] = {
	0x01300000,
	0x60500000,
	0xa0003000,
};

static const struct evb_ls2010_reg_write fwspi_init_seq[] = {
	{ 1, 0x4c, 0x00000001, 0x1 },
	{ 0, 0x190, 0x00004003, 0x4003 },
	{ 0, 0x194, 0x00400000, 0x400000 },
	{ 1, 0x54, 0x00000001, 0x1 },
	{ 1, 0x88, 0x00000040, 0x40 },
	{ 1, 0x84, 0x00000040, 0x40 },
	{ 0, 0x15c, 0x00000008, 0x8 },
	{ 0, 0x158, 0x00000008, 0x8 },
	{ 0, 0x164, 0x00000020, 0x20 },
	{ 0, 0x160, 0x00000020, 0x20 },
	{ 1, 0x1a8, 0x00000001, 0x1 },
	{ 1, 0x1ac, 0x00000001, 0x0 },
	{ 2, 0x3c, 0x00003f00, 0x00003f00 },
	{ 2, 0x34, 0x000000c0, 0xc0 },
	{ 2, 0x150, 0x00003000, 0x00003000 },
	{ 2, 0x148, 0x000000c0, 0x000000c0 },
};

static int evb_ls2010_find_syscon(fdt_addr_t base, struct regmap **map)
{
	ofnode node;
	struct udevice *dev;
	int ret;

	for (node = ofnode_by_compatible(ofnode_null(), "syscon");
	     ofnode_valid(node);
	     node = ofnode_by_compatible(node, "syscon")) {
		if (ofnode_get_addr(node) != base) {
			continue;
		}
		ret = uclass_get_device_by_ofnode(UCLASS_SYSCON, node, &dev);
		if (ret) {
			return ret;
		}
		*map = syscon_get_regmap(dev);
		if (IS_ERR(*map)) {
			return PTR_ERR(*map);
		}
		return 0;
	}

	pr_err("ls2010: missing syscon at 0x%llx\n", (unsigned long long)base);
	return -ENODEV;
}

int evb_ls2010_fwspi_init(void)
{
	struct regmap *maps[ARRAY_SIZE(fwspi_syscon_bases)];
	int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(maps); i++) {
		ret = evb_ls2010_find_syscon(fwspi_syscon_bases[i], &maps[i]);
		if (ret) {
			return ret;
		}
	}

	for (i = 0; i < ARRAY_SIZE(fwspi_init_seq); i++) {
		const struct evb_ls2010_reg_write *rw = &fwspi_init_seq[i];

		ret = regmap_update_bits(maps[rw->map], rw->offset,
					 rw->mask, rw->value);
		if (ret) {
			return ret;
		}
	}

	return 0;
}
