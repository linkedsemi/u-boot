// SPDX-License-Identifier: GPL-2.0+

#include <init.h>
#include <asm/gpio.h>
#include <dm.h>
#include <dm/ofnode.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/printk.h>
#include <regmap.h>
#include <syscon.h>

DECLARE_GLOBAL_DATA_PTR;

struct evb_ls2010_reg_write {
	u8 map;
	u16 offset;
	u32 mask;
	u32 value;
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

static int evb_ls2010_fwspi_init(void)
{
	struct udevice *cpu0, *cpu1, *ana;
	struct regmap *maps[3];
	int i;
	int ret;

	ret = uclass_get_device_by_name(UCLASS_SYSCON, "syscon@1300000", &cpu0);
	if (ret)
		return ret;
	ret = uclass_get_device_by_name(UCLASS_SYSCON, "syscon@60500000", &cpu1);
	if (ret)
		return ret;
	ret = uclass_get_device_by_name(UCLASS_SYSCON, "syscon@a0003000", &ana);
	if (ret)
		return ret;

	maps[0] = syscon_get_regmap(cpu0);
	if (IS_ERR(maps[0]))
		return PTR_ERR(maps[0]);
	maps[1] = syscon_get_regmap(cpu1);
	if (IS_ERR(maps[1]))
		return PTR_ERR(maps[1]);
	maps[2] = syscon_get_regmap(ana);
	if (IS_ERR(maps[2]))
		return PTR_ERR(maps[2]);

	for (i = 0; i < ARRAY_SIZE(fwspi_init_seq); i++) {
		const struct evb_ls2010_reg_write *rw = &fwspi_init_seq[i];

		ret = regmap_update_bits(maps[rw->map], rw->offset,
					 rw->mask, rw->value);
		if (ret)
			return ret;
	}
	return 0;
}

int board_init(void)
{
	struct gpio_desc phy_reset;
	int ret;

	ret = evb_ls2010_fwspi_init();
	if (ret)
		pr_warn("ls2010: fwspi init failed: %d\n", ret);

	ret = gpio_request_by_name_nodev(ofnode_root(), "phy-reset-gpios", 0,
					 &phy_reset,
					 GPIOD_IS_OUT | GPIOD_IS_OUT_ACTIVE);
	if (ret) {
		pr_warn("ls2010: phy reset gpio request failed: %d\n", ret);
		return 0;
	}

	ret = dm_gpio_set_value(&phy_reset, 1);
	if (ret)
		pr_warn("ls2010: phy reset release failed: %d\n", ret);
	else
		mdelay(100);

	if (dm_gpio_free(NULL, &phy_reset))
		pr_warn("ls2010: phy reset gpio free failed\n");
	return 0;
}
