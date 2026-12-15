// SPDX-License-Identifier: GPL-2.0+
#include <asm/io.h>
#include <dm.h>
#include <linux/bitops.h>
#include <reset-uclass.h>

struct ls2010_reset_priv {
	void __iomem *base;
	u32 rst_off;
	u32 rst_mask;
};

struct ls2010_reset_domain {
	u32 rst_off;
	u32 rst_mask;
};

static const struct ls2010_reset_domain ls2010_cpu0_reset = {
	.rst_off = 0x120,
	.rst_mask = GENMASK(26, 0),
};

static const struct ls2010_reset_domain ls2010_cpu1_reset = {
	.rst_off = 0x84,
	.rst_mask = GENMASK(9, 0),
};

static const struct ls2010_reset_domain ls2010_ddr_reset = {
	.rst_off = 0x3c,
	.rst_mask = GENMASK(4, 0),
};

static const struct ls2010_reset_domain ls2010_periph_reset = {
	.rst_off = 0x180,
	.rst_mask = GENMASK(5, 0),
};

static const struct ls2010_reset_domain ls2010_pipe_reset = {
	.rst_off = 0x110,
	.rst_mask = GENMASK(22, 0),
};

static int ls2010_reset_assert(struct reset_ctl *reset_ctl)
{
	struct ls2010_reset_priv *priv = dev_get_priv(reset_ctl->dev);
	u32 val;

	if (!(priv->rst_mask & BIT(reset_ctl->id)))
		return -EINVAL;
	val = readl(priv->base + priv->rst_off);
	val &= ~BIT(reset_ctl->id);
	writel(val, priv->base + priv->rst_off);
	return 0;
}

static int ls2010_reset_deassert(struct reset_ctl *reset_ctl)
{
	struct ls2010_reset_priv *priv = dev_get_priv(reset_ctl->dev);
	u32 val;

	if (!(priv->rst_mask & BIT(reset_ctl->id)))
		return -EINVAL;
	val = readl(priv->base + priv->rst_off);
	val |= BIT(reset_ctl->id);
	writel(val, priv->base + priv->rst_off);
	return 0;
}

static int ls2010_reset_status(struct reset_ctl *reset_ctl)
{
	struct ls2010_reset_priv *priv = dev_get_priv(reset_ctl->dev);
	u32 val;

	if (!(priv->rst_mask & BIT(reset_ctl->id)))
		return -EINVAL;
	val = readl(priv->base + priv->rst_off);
	return !(val & BIT(reset_ctl->id));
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
	priv->rst_off = domain->rst_off;
	priv->rst_mask = domain->rst_mask;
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
