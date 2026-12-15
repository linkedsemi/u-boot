#include <init.h>
#include <asm/gpio.h>
#include <dm.h>
#include <dm/ofnode.h>
#include <linux/delay.h>
#include <stdio.h>

DECLARE_GLOBAL_DATA_PTR;

int board_init(void)
{
	struct gpio_desc phy_reset;
	int ret;

	ret = gpio_request_by_name_nodev(ofnode_root(), "phy-reset-gpios", 0,
					 &phy_reset,
					 GPIOD_IS_OUT | GPIOD_IS_OUT_ACTIVE);
	if (ret) {
		printf("ls2010: phy reset gpio request failed: %d\n", ret);
		return ret;
	}

	ret = dm_gpio_set_value(&phy_reset, 1);
	if (ret) {
		printf("ls2010: phy reset release failed: %d\n", ret);
		return ret;
	}

	mdelay(100);
	return 0;
}
