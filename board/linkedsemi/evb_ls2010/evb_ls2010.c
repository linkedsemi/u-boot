// SPDX-License-Identifier: GPL-2.0+

#include <init.h>
#include <asm/gpio.h>
#include <dm.h>
#include <dm/ofnode.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/printk.h>

int board_init(void)
{
	struct gpio_desc phy_reset;
	ofnode node;
	int ret;

	node = ofnode_path("ethernet0");
	if (!ofnode_valid(node)) {
		pr_err("ls2010: ethernet0 node not found\n");
		return -ENODEV;
	}

	ret = gpio_request_by_name_nodev(node, "phy-reset-gpios", 0,
					 &phy_reset, GPIOD_IS_OUT);
	if (ret) {
		pr_err("ls2010: phy reset gpio request failed: %d\n", ret);
		return ret;
	}

	ret = dm_gpio_set_value(&phy_reset, 1);
	if (ret) {
		pr_err("ls2010: phy reset assert failed: %d\n", ret);
		dm_gpio_free(NULL, &phy_reset);
		return ret;
	}
	mdelay(20);

	ret = dm_gpio_set_value(&phy_reset, 0);
	if (ret) {
		pr_err("ls2010: phy reset release failed: %d\n", ret);
	} else {
		mdelay(100);
	}

	if (dm_gpio_free(NULL, &phy_reset)) {
		pr_warn("ls2010: phy reset gpio free failed\n");
	}
	return ret;
}
