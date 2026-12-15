#include <init.h>
#include <asm/gpio.h>
#include <asm/io.h>
#include <dm.h>
#include <dm/ofnode.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <stdio.h>

#define LS2010_SYSC_AWO_BASE 0xa0003000UL
#define LS2010_SYS_AWO_GPEYZ_AE 0x514
#define LS2010_SYS_AWO_PHY_ENABLE_AE BIT(20)

DECLARE_GLOBAL_DATA_PTR;

int board_init(void)
{
	struct gpio_desc phy_reset;
	void __iomem *sysc_awo;
	u32 val;
	int ret;

	sysc_awo = map_physmem(LS2010_SYSC_AWO_BASE, 0x1000, MAP_NOCACHE);
	if (!sysc_awo)
		return -ENOMEM;

	val = readl(sysc_awo + LS2010_SYS_AWO_GPEYZ_AE);
	writel(val & ~LS2010_SYS_AWO_PHY_ENABLE_AE,
	       sysc_awo + LS2010_SYS_AWO_GPEYZ_AE);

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
