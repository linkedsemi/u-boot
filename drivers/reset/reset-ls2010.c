// SPDX-License-Identifier: GPL-2.0+
#include <asm/io.h>
#include <dm.h>
#include <linux/bitops.h>
#include <reset-uclass.h>

#define LS2010_PIPE_RESET_AXI_TOP	23
#define LS2010_PIPE_RESET_AHB_TOP	24

struct ls2010_reset_priv {
	void __iomem *base;
	void __iomem *base_top;
	u32 rst_off;
	u32 rst_mask;
	u32 nr_resets;
	u32 pair_set_off;
	u32 pair_clr_off;
	u32 pair_id_base;
	u32 pair_bit_base;
	u32 pair_count;
};

struct ls2010_reset_domain {
	u32 rst_off;
	u32 rst_mask;
	u32 nr_resets;
	u32 pair_set_off;
	u32 pair_clr_off;
	u32 pair_id_base;
	u32 pair_bit_base;
	u32 pair_count;
};

static const struct ls2010_reset_domain ls2010_cpu0_reset = {
	.rst_off = 0x120,
	.rst_mask = GENMASK(26, 0),
	.nr_resets = 31,
	.pair_set_off = 0x138,
	.pair_clr_off = 0x13c,
	.pair_id_base = 27,
	.pair_bit_base = 10,
	.pair_count = 4,
};

static const struct ls2010_reset_domain ls2010_cpu1_reset = {
	.rst_off = 0x84,
	.rst_mask = GENMASK(9, 0),
	.nr_resets = 10,
};

static const struct ls2010_reset_domain ls2010_ddr_reset = {
	.rst_off = 0x3c,
	.rst_mask = GENMASK(4, 0),
	.nr_resets = 5,
};

static const struct ls2010_reset_domain ls2010_periph_reset = {
	.rst_off = 0x180,
	.rst_mask = GENMASK(5, 0),
	.nr_resets = 18,
	.pair_set_off = 0x78,
	.pair_clr_off = 0x7c,
	.pair_id_base = 6,
	.pair_bit_base = 5,
	.pair_count = 12,
};

static const struct ls2010_reset_domain ls2010_pipe_reset = {
	.rst_off = 0x110,
	.rst_mask = GENMASK(22, 0),
	.nr_resets = 25,
};

static int ls2010_reset_resolve(struct ls2010_reset_priv *priv, unsigned long id,
				void __iomem **base, u32 *off, u32 *clr_off,
				u32 *bit)
{
	if (id == LS2010_PIPE_RESET_AXI_TOP) {
		if (!priv->base_top)
			return -EINVAL;
		*base = priv->base_top;
		*off = 0xac;
		*clr_off = 0xac;
		*bit = BIT(5);
		return 0;
	}
	if (id == LS2010_PIPE_RESET_AHB_TOP) {
		if (!priv->base_top)
			return -EINVAL;
		*base = priv->base_top;
		*off = 0xbc;
		*clr_off = 0xbc;
		*bit = BIT(1);
		return 0;
	}
	if (priv->pair_count && id >= priv->pair_id_base &&
	    id < priv->pair_id_base + priv->pair_count) {
		*base = priv->base;
		*off = priv->pair_set_off;
		*clr_off = priv->pair_clr_off;
		*bit = BIT(priv->pair_bit_base + id - priv->pair_id_base);
		return 0;
	}
	if (id >= priv->nr_resets || !(priv->rst_mask & BIT(id)))
		return -EINVAL;
	*base = priv->base;
	*off = priv->rst_off;
	*clr_off = priv->rst_off;
	*bit = BIT(id);
	return 0;
}

static int ls2010_reset_assert(struct reset_ctl *reset_ctl)
{
	struct ls2010_reset_priv *priv = dev_get_priv(reset_ctl->dev);
	void __iomem *base;
	u32 off, clr_off, bit, val;
	int ret;

	ret = ls2010_reset_resolve(priv, reset_ctl->id, &base, &off, &clr_off, &bit);
	if (ret)
		return ret;
	if (clr_off != off) {
		writel(bit, base + clr_off);
		return 0;
	}
	val = readl(base + off);
	val &= ~bit;
	writel(val, base + off);
	return 0;
}

static int ls2010_reset_deassert(struct reset_ctl *reset_ctl)
{
	struct ls2010_reset_priv *priv = dev_get_priv(reset_ctl->dev);
	void __iomem *base;
	u32 off, clr_off, bit, val;
	int ret;

	ret = ls2010_reset_resolve(priv, reset_ctl->id, &base, &off, &clr_off, &bit);
	if (ret)
		return ret;
	if (clr_off != off) {
		writel(bit, base + off);
		return 0;
	}
	val = readl(base + off);
	val |= bit;
	writel(val, base + off);
	return 0;
}

static int ls2010_reset_status(struct reset_ctl *reset_ctl)
{
	struct ls2010_reset_priv *priv = dev_get_priv(reset_ctl->dev);
	void __iomem *base;
	u32 off, clr_off, bit, val;
	int ret;

	ret = ls2010_reset_resolve(priv, reset_ctl->id, &base, &off, &clr_off, &bit);
	if (ret)
		return ret;
	val = readl(base + off);
	return !(val & bit);
}

static const struct reset_ops ls2010_reset_ops = {
	.rst_assert = ls2010_reset_assert,
	.rst_deassert = ls2010_reset_deassert,
	.rst_status = ls2010_reset_status,
};

static int ls2010_reset_probe(struct udevice *dev)
{
	const struct ls2010_reset_domain *domain;
	struct ls2010_reset_priv *priv = dev_get_priv(dev);

	domain = (const void *)dev_get_driver_data(dev);
	if (!domain)
		return -ENODEV;
	priv->base = dev_remap_addr_index(dev, 0);
	if (!priv->base)
		return -ENOMEM;
	priv->base_top = dev_remap_addr_index(dev, 1);
	priv->rst_off = domain->rst_off;
	priv->rst_mask = domain->rst_mask;
	priv->nr_resets = domain->nr_resets;
	priv->pair_set_off = domain->pair_set_off;
	priv->pair_clr_off = domain->pair_clr_off;
	priv->pair_id_base = domain->pair_id_base;
	priv->pair_bit_base = domain->pair_bit_base;
	priv->pair_count = domain->pair_count;
	return 0;
}

static const struct udevice_id ls2010_reset_ids[] = {
	{ .compatible = "linkedsemi,ls2010-cpu0-reset", .data = (ulong)&ls2010_cpu0_reset },
	{ .compatible = "linkedsemi,ls2010-cpu1-reset", .data = (ulong)&ls2010_cpu1_reset },
	{ .compatible = "linkedsemi,ls2010-ddr-reset", .data = (ulong)&ls2010_ddr_reset },
	{ .compatible = "linkedsemi,ls2010-periph-reset", .data = (ulong)&ls2010_periph_reset },
	{ .compatible = "linkedsemi,ls2010-pipe-reset", .data = (ulong)&ls2010_pipe_reset },
	{ }
};

U_BOOT_DRIVER(reset_ls2010) = {
	.name = "reset-ls2010",
	.id = UCLASS_RESET,
	.of_match = ls2010_reset_ids,
	.ops = &ls2010_reset_ops,
	.probe = ls2010_reset_probe,
	.priv_auto = sizeof(struct ls2010_reset_priv),
};
