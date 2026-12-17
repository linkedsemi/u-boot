// SPDX-License-Identifier: GPL-2.0+

#include <init.h>
#include <asm/gpio.h>
#include <dm.h>
#include <dm/ofnode.h>
#include <linux/errno.h>
#include <linux/delay.h>
#include <linux/printk.h>

#define LS2010_PHY_RESET_ASSERT_MS	20
#define LS2010_PHY_RESET_POST_MS	100

int board_init(void)
{
	struct gpio_desc phy_reset;
	ofnode node;
	int ret;

	node = ofnode_path("ethernet0");
	if (!ofnode_valid(node)) {
		pr_debug("ls2010: ethernet0 node not found\n");
		return 0;
	}

	ret = gpio_request_by_name_nodev(node, "phy-reset-gpios", 0,
					 &phy_reset,
					 GPIOD_IS_OUT | GPIOD_IS_OUT_ACTIVE);
	if (ret) {
		if (ret == -ENOENT || ret == -ENODEV) {
			pr_debug("ls2010: optional phy reset gpio not found: %d\n", ret);
		} else {
			pr_warn("ls2010: phy reset gpio request failed: %d\n", ret);
		}
		return 0;
	}

	mdelay(LS2010_PHY_RESET_ASSERT_MS);

	ret = dm_gpio_set_value(&phy_reset, 0);
	if (ret) {
		pr_warn("ls2010: phy reset release failed: %d\n", ret);
	} else {
		mdelay(LS2010_PHY_RESET_POST_MS);
	}

	if (dm_gpio_free(NULL, &phy_reset)) {
		pr_warn("ls2010: phy reset gpio free failed\n");
	}
	return 0;
}
