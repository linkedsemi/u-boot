// SPDX-License-Identifier: GPL-2.0+
#include <asm/gpio.h>
#include <asm/io.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <linux/bitops.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <regmap.h>
#include <syscon.h>
#include <dm/pinctrl.h>
#include <dm/read.h>



#define LS_GPIO_O		0x0c8
#define LS_GPIO_OE		0x0ec
#define LS_GPIO_I		0x110
#define LS_GPIO_IE		0x134
#define LS_GPIO_ODE		0x17c
#define LS_GPIO_PU_BASE		0x1a0
#define LS_GPIO_PD_BASE		0x1cc
#define LS_GPIO_AIO_AE		0x514
#define LS_GPIO_AIO_GRP		8
#define LS_GPIO_AIO_BIT0	5
#define LS_GPIO_AIO_NR		8
#define LS_GPIO_AIO_AE_BIT0	16


#define LS_PINMUX_APB_CFG_OFF	0x20
#define LS_PINMUX_APB_CLK	BIT(14)




#define LS_GRP_STRIDE		0x4
#define LS_GPIO_NR_GROUPS	9
#define LS_GPIO_NPINS		254


#define LS_GRP2_PU_IL		0x1a8
#define LS_GRP2_PU_J		0x1ac
#define LS_GRP2_PU_K		0x1b0
#define LS_PU_GRP2_EXTRA	2


struct ls_grp2_pu_map {
	u8 bit_start;
	u8 bit_end;
	u32 reg;
	u8 reg_bit_start;
};

static const struct ls_grp2_pu_map ls_grp2_pu_table[] = {
	{  0,  8, LS_GRP2_PU_IL, 0 },
	{  8, 16, LS_GRP2_PU_J,  0 },
	{ 16, 24, LS_GRP2_PU_K,  0 },
	{ 24, 32, LS_GRP2_PU_IL, 8 },
};



struct ls_gpio_group {
	u8 base;
	u8 ngpio;
};

static const struct ls_gpio_group ls_groups[LS_GPIO_NR_GROUPS] = {
	{   0, 32 },
	{  32, 28 },
	{  60, 32 },
	{  92, 32 },
	{ 124, 32 },
	{ 156, 32 },
	{ 188, 28 },
	{ 216, 25 },
	{ 241, 13 },
};


struct ls_grp67_remap {
	u8 from_grp;
	u8 from_start;
	u8 from_end;
	u8 to_grp;
	s8 delta;
};

static const struct ls_grp67_remap ls_grp67_remap[] = {

	{ 6, 16, 27, 7, -16 },

	{ 7,  0, 12, 7,  12 },

	{ 7, 13, 20, 6,   3 },

	{ 7, 21, 24, 6,   3 },
};


struct ls_gpio_priv {
	void __iomem *base;
};



static int ls_gpio_check_offset(struct udevice *dev, unsigned int offset)
{
	struct gpio_dev_priv *uc_priv = dev_get_uclass_priv(dev);

	if (offset >= uc_priv->gpio_count) {
		return -EINVAL;
	}

	return 0;
}


static void ls_pin_to_group(unsigned int offset, unsigned int *grp,
			    unsigned int *bit)
{
	int i;

	for (i = LS_GPIO_NR_GROUPS - 1; i >= 0; i--) {
		if (offset >= ls_groups[i].base) {
			unsigned int local = offset - ls_groups[i].base;
			unsigned int j;

			for (j = 0; j < ARRAY_SIZE(ls_grp67_remap); j++) {
				if (ls_grp67_remap[j].from_grp == i &&
				    local >= ls_grp67_remap[j].from_start &&
				    local <= ls_grp67_remap[j].from_end) {
					*grp = ls_grp67_remap[j].to_grp;
					*bit = local +
					       ls_grp67_remap[j].delta;
					return;
				}
			}
			*grp = i;
			*bit = local;
			return;
		}
	}
	*grp = 0;
	*bit = offset;
}



static inline u32 ls_read(struct ls_gpio_priv *priv, u32 off)
{
	return readl(priv->base + off);
}

static inline void ls_write(struct ls_gpio_priv *priv, u32 off, u32 val)
{
	writel(val, priv->base + off);
}

static inline u32 ls_rmw(struct ls_gpio_priv *priv, u32 off, u32 clr,
			 u32 set)
{
	u32 val = ls_read(priv, off);

	val &= ~clr;
	val |= set;
	ls_write(priv, off, val);
	return val;
}

static u32 ls_grp_reg(u32 base, unsigned int grp)
{
	return base + grp * LS_GRP_STRIDE;
}


static void ls_gpio_aio_digital_enable(struct ls_gpio_priv *priv,
				       unsigned int grp, unsigned int bit)
{
	unsigned int aio;

	if (grp != LS_GPIO_AIO_GRP) {
		return;
	}
	if (bit < LS_GPIO_AIO_BIT0 ||
	    bit >= LS_GPIO_AIO_BIT0 + LS_GPIO_AIO_NR) {
		return;
	}
	aio = bit - LS_GPIO_AIO_BIT0;
	ls_rmw(priv, LS_GPIO_AIO_AE, BIT(LS_GPIO_AIO_AE_BIT0 + aio), 0);
}




static u32 ls_pu_reg(unsigned int offset)
{
	unsigned int grp, bit;
	unsigned int i;

	ls_pin_to_group(offset, &grp, &bit);

	if (grp == 2) {
		for (i = 0; i < ARRAY_SIZE(ls_grp2_pu_table); i++) {
			if (bit >= ls_grp2_pu_table[i].bit_start &&
			    bit < ls_grp2_pu_table[i].bit_end) {
				return ls_grp2_pu_table[i].reg;
			}
		}
		return LS_GRP2_PU_IL;
	}

	if (grp <= 1) {
		return LS_GPIO_PU_BASE + grp * LS_GRP_STRIDE;
	}
	return LS_GPIO_PU_BASE + (grp + LS_PU_GRP2_EXTRA) * LS_GRP_STRIDE;
}

static u32 ls_pd_reg(unsigned int offset)
{
	unsigned int grp, bit;

	ls_pin_to_group(offset, &grp, &bit);
	return LS_GPIO_PD_BASE + grp * LS_GRP_STRIDE;
}


static unsigned int ls_pu_bit(unsigned int offset)
{
	unsigned int grp, bit;
	unsigned int i;

	ls_pin_to_group(offset, &grp, &bit);

	if (grp == 2) {
		for (i = 0; i < ARRAY_SIZE(ls_grp2_pu_table); i++) {
			if (bit >= ls_grp2_pu_table[i].bit_start &&
			    bit < ls_grp2_pu_table[i].bit_end) {
				return (bit -
					ls_grp2_pu_table[i].bit_start) +
				       ls_grp2_pu_table[i].reg_bit_start;
			}
		}
		return bit;
	}
	return bit;
}



static int ls_gpio_direction_input(struct udevice *dev, unsigned int offset)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int grp, bit;
	int ret;

	ret = ls_gpio_check_offset(dev, offset);
	if (ret) {
		return ret;
	}

	ls_pin_to_group(offset, &grp, &bit);
	ls_rmw(priv, ls_grp_reg(LS_GPIO_OE, grp), BIT(bit), 0);
	ls_rmw(priv, ls_grp_reg(LS_GPIO_IE, grp), 0, BIT(bit));

	return 0;
}

static int ls_gpio_direction_output(struct udevice *dev, unsigned int offset,
				    int value)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int grp, bit;
	int ret;

	ret = ls_gpio_check_offset(dev, offset);
	if (ret) {
		return ret;
	}

	ls_pin_to_group(offset, &grp, &bit);
	ls_rmw(priv, ls_grp_reg(LS_GPIO_ODE, grp), BIT(bit), 0);
	if (value) {
		ls_rmw(priv, ls_grp_reg(LS_GPIO_O, grp), 0, BIT(bit));
	} else {
		ls_rmw(priv, ls_grp_reg(LS_GPIO_O, grp), BIT(bit), 0);
	}
	ls_gpio_aio_digital_enable(priv, grp, bit);
	ls_rmw(priv, ls_grp_reg(LS_GPIO_OE, grp), 0, BIT(bit));
	ls_rmw(priv, ls_grp_reg(LS_GPIO_IE, grp), BIT(bit), 0);

	return 0;
}

static int ls_gpio_get_value(struct udevice *dev, unsigned int offset)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int grp, bit;
	int ret;

	ret = ls_gpio_check_offset(dev, offset);
	if (ret) {
		return ret;
	}

	ls_pin_to_group(offset, &grp, &bit);
	return !!(ls_read(priv, ls_grp_reg(LS_GPIO_I, grp)) & BIT(bit));
}

static int ls_gpio_set_value(struct udevice *dev, unsigned int offset,
			     int value)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int grp, bit;
	int ret;

	ret = ls_gpio_check_offset(dev, offset);
	if (ret) {
		return ret;
	}

	ls_pin_to_group(offset, &grp, &bit);
	if (value) {
		ls_rmw(priv, ls_grp_reg(LS_GPIO_O, grp), 0, BIT(bit));
	} else {
		ls_rmw(priv, ls_grp_reg(LS_GPIO_O, grp), BIT(bit), 0);
	}

	return 0;
}

static int ls_gpio_get_function(struct udevice *dev, unsigned int offset)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int grp, bit;
	int ret;

	ret = ls_gpio_check_offset(dev, offset);
	if (ret) {
		return ret;
	}

	ls_pin_to_group(offset, &grp, &bit);
	if (ls_read(priv, ls_grp_reg(LS_GPIO_OE, grp)) & BIT(bit)) {
		return GPIOF_OUTPUT;
	}
	return GPIOF_INPUT;
}

static int ls_gpio_set_flags(struct udevice *dev, unsigned int offset,
			     ulong flags)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int grp, bit, pbit;
	u32 pu_reg, pd_reg;
	int ret;

	ret = ls_gpio_check_offset(dev, offset);
	if (ret) {
		return ret;
	}

	ls_pin_to_group(offset, &grp, &bit);
	pu_reg = ls_pu_reg(offset);
	pd_reg = ls_pd_reg(offset);
	pbit = ls_pu_bit(offset);

	if (flags & GPIOD_IS_OUT) {
		int value = !!(flags & GPIOD_IS_OUT_ACTIVE);

		if (flags & GPIOD_OPEN_DRAIN) {
			ls_rmw(priv, ls_grp_reg(LS_GPIO_ODE, grp),
			       0, BIT(bit));
		} else {
			ls_rmw(priv, ls_grp_reg(LS_GPIO_ODE, grp),
			       BIT(bit), 0);
		}
		if (value) {
			ls_rmw(priv, ls_grp_reg(LS_GPIO_O, grp),
			       0, BIT(bit));
		} else {
			ls_rmw(priv, ls_grp_reg(LS_GPIO_O, grp),
			       BIT(bit), 0);
		}
		ls_gpio_aio_digital_enable(priv, grp, bit);
		ls_rmw(priv, ls_grp_reg(LS_GPIO_OE, grp), 0, BIT(bit));
		ls_rmw(priv, ls_grp_reg(LS_GPIO_IE, grp), BIT(bit), 0);
	} else if (flags & GPIOD_IS_IN) {
		ls_rmw(priv, ls_grp_reg(LS_GPIO_OE, grp), BIT(bit), 0);
		ls_rmw(priv, ls_grp_reg(LS_GPIO_IE, grp), 0, BIT(bit));
	}

	if (flags & GPIOD_PULL_UP) {
		ls_rmw(priv, pd_reg, BIT(bit), 0);
		ls_rmw(priv, pu_reg, 0, BIT(pbit));
	}

	if (flags & GPIOD_PULL_DOWN) {
		ls_rmw(priv, pu_reg, BIT(pbit), 0);
		ls_rmw(priv, pd_reg, 0, BIT(bit));
	}

	if (!(flags & (GPIOD_PULL_UP | GPIOD_PULL_DOWN))) {
		ls_rmw(priv, pu_reg, BIT(pbit), 0);
		ls_rmw(priv, pd_reg, BIT(bit), 0);
	}

	return 0;
}






static const struct dm_gpio_ops ls_gpio_ops = {
	.direction_input	= ls_gpio_direction_input,
	.direction_output	= ls_gpio_direction_output,
	.get_value		= ls_gpio_get_value,
	.set_value		= ls_gpio_set_value,
	.get_function		= ls_gpio_get_function,
	.set_flags		= ls_gpio_set_flags,
};



static int ls_gpio_probe(struct udevice *dev)
{
	struct gpio_dev_priv *uc_priv = dev_get_uclass_priv(dev);
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	struct regmap *map;
	int size;
	int ret;

	uc_priv->bank_name = "gpio";
	size = dev_read_size(dev, "ngpios");
	if (size < 0) {
		uc_priv->gpio_count = LS_GPIO_NPINS;
	} else if (size != sizeof(u32)) {
		dev_err(dev, "invalid ngpios size %d\n", size);
		return -EINVAL;
	} else {
		ret = ofnode_read_u32(dev_ofnode(dev), "ngpios",
				      &uc_priv->gpio_count);
		if (ret) {
			dev_err(dev, "failed to read ngpios: %d\n", ret);
			return ret;
		}
		if (!uc_priv->gpio_count ||
		    uc_priv->gpio_count > LS_GPIO_NPINS) {
			dev_err(dev, "invalid ngpios %u\n", uc_priv->gpio_count);
			return -EINVAL;
		}
	}

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base) {
		return -EINVAL;
	}

	map = syscon_regmap_lookup_by_phandle(dev, "linkedsemi,pinmux-syscon");
	if (IS_ERR(map)) {
		dev_err(dev, "missing linkedsemi,pinmux-syscon: %ld\n",
			PTR_ERR(map));
		return PTR_ERR(map);
	}

	ret = regmap_update_bits(map, LS_PINMUX_APB_CFG_OFF,
				 LS_PINMUX_APB_CLK, LS_PINMUX_APB_CLK);
	if (ret) {
		dev_err(dev, "failed to enable pin_mux_apb_clk (%d)\n", ret);
		return ret;
	}

	return 0;
}

static int ls_gpio_remove(struct udevice *dev)
{
	int ret;

	ret = pinctrl_select_state(dev, "idle");
	if (ret && ret != -ENODEV && ret != -ENOENT) {
		dev_dbg(dev, "failed to select idle pinctrl state: %d\n", ret);
	}
	return 0;
}

static const struct udevice_id ls_gpio_ids[] = {
	{ .compatible = "linkedsemi,ls2010-gpio" },
	{ }
};

U_BOOT_DRIVER(gpio_linkedsemi) = {
	.name		= "gpio-linkedsemi",
	.id		= UCLASS_GPIO,
	.of_match	= ls_gpio_ids,
	.ops		= &ls_gpio_ops,
	.probe		= ls_gpio_probe,
	.remove		= ls_gpio_remove,
	.priv_auto	= sizeof(struct ls_gpio_priv),
};
