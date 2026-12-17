// SPDX-License-Identifier: GPL-2.0+
#include <asm/io.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <dt-bindings/reset/linkedsemi,ls2010.h>
#include <linux/bitops.h>
#include <reset-uclass.h>

struct ls2010_reset_top {
	u32 off;
	u32 bit;
};

struct ls2010_reset_desc {
	u32 rst_off;
	u32 rst_mask;
	u32 nr_resets;
	u32 pair_set_off;
	u32 pair_clr_off;
	u32 pair_id_base;
	u32 pair_bit_base;
	u32 pair_count;
	u32 rst_status_off;
	bool status;
	u32 top_id_base;
	u32 top_count;
	const struct ls2010_reset_top *top;
};

struct ls2010_reset_priv {
	void __iomem *base;
	void __iomem *base_top;
	const struct ls2010_reset_desc *desc;
};

struct ls2010_reset_line {
	void __iomem *base;
	u32 set_off;
	u32 clr_off;
	u32 status_off;
	u32 bit;
	bool pair;
};

static const struct ls2010_reset_top ls2010_cpu0_top_resets[] = {
	{ .off = 0x158, .bit = 2 },
	{ .off = 0x160, .bit = 8 },
};

static const struct ls2010_reset_desc ls2010_cpu0_reset = {
	.rst_off = 0x120,
	.rst_mask = GENMASK(26, 0),
	.nr_resets = 31,
	.pair_set_off = 0x138,
	.pair_clr_off = 0x13c,
	.pair_id_base = 27,
	.pair_bit_base = 10,
	.pair_count = 4,
	.rst_status_off = 0x120,
	.status = true,
	.top_id_base = 31,
	.top_count = ARRAY_SIZE(ls2010_cpu0_top_resets),
	.top = ls2010_cpu0_top_resets,
};

static const struct ls2010_reset_desc ls2010_cpu1_reset = {
	.rst_off = 0x84,
	.rst_mask = GENMASK(9, 0),
	.nr_resets = 10,
	.rst_status_off = 0x84,
	.status = true,
};

static const struct ls2010_reset_desc ls2010_ddr_reset = {
	.rst_off = 0x3c,
	.rst_mask = GENMASK(4, 0),
	.nr_resets = 5,
	.rst_status_off = 0x3c,
	.status = true,
};

static const struct ls2010_reset_desc ls2010_periph_reset = {
	.rst_off = 0x180,
	.rst_mask = GENMASK(5, 0),
	.nr_resets = 18,
	.pair_set_off = 0x78,
	.pair_clr_off = 0x7c,
	.pair_id_base = 6,
	.pair_bit_base = 5,
	.pair_count = 12,
	.rst_status_off = 0x180,
	.status = true,
};

static const struct ls2010_reset_desc ls2010_pipe_reset = {
	.rst_off = 0x110,
	.rst_mask = GENMASK(22, 0),
	.nr_resets = 25,
	.rst_status_off = 0x110,
	.status = true,
};

static int ls2010_reset_resolve(struct ls2010_reset_priv *priv,
				unsigned long id, struct ls2010_reset_line *line)
{
	const struct ls2010_reset_desc *desc = priv->desc;

	if (priv->desc == &ls2010_pipe_reset &&
	    id == LS2010_PIPE_RESET_EMMC_AXI_TOP) {
		if (!priv->base_top) {
			return -ENODEV;
		}
		line->base = priv->base_top;
		line->set_off = 0xac;
		line->clr_off = 0xac;
		line->status_off = 0xac;
		line->bit = BIT(5);
		line->pair = false;
		return 0;
	}
	if (priv->desc == &ls2010_pipe_reset &&
	    id == LS2010_PIPE_RESET_EMMC_AHB_TOP) {
		if (!priv->base_top) {
			return -ENODEV;
		}
		line->base = priv->base_top;
		line->set_off = 0xbc;
		line->clr_off = 0xbc;
		line->status_off = 0xbc;
		line->bit = BIT(1);
		line->pair = false;
		return 0;
	}
	if (desc->top_count && id >= desc->top_id_base &&
	    id < desc->top_id_base + desc->top_count) {
		const struct ls2010_reset_top *top =
			&desc->top[id - desc->top_id_base];

		line->base = priv->base;
		line->set_off = top->off;
		line->clr_off = top->off;
		line->status_off = top->off;
		line->bit = BIT(top->bit);
		line->pair = false;
		return 0;
	}
	if (desc->pair_count && id >= desc->pair_id_base &&
	    id < desc->pair_id_base + desc->pair_count) {
		line->base = priv->base;
		line->set_off = desc->pair_set_off;
		line->clr_off = desc->pair_clr_off;
		line->status_off = 0;
		line->bit = BIT(desc->pair_bit_base + id - desc->pair_id_base);
		line->pair = true;
		return 0;
	}
	if (id >= desc->nr_resets || !(desc->rst_mask & BIT(id))) {
		return -EINVAL;
	}
	line->base = priv->base;
	line->set_off = desc->rst_off;
	line->clr_off = desc->rst_off;
	line->status_off = desc->rst_status_off;
	line->bit = BIT(id);
	line->pair = false;
	return 0;
}

static int ls2010_reset_assert(struct reset_ctl *reset_ctl)
{
	struct ls2010_reset_priv *priv = dev_get_priv(reset_ctl->dev);
	struct ls2010_reset_line line;
	u32 val;
	int ret;

	ret = ls2010_reset_resolve(priv, reset_ctl->id, &line);
	if (ret) {
		return ret;
	}
	if (line.pair) {
		writel(line.bit, line.base + line.clr_off);
		return 0;
	}
	val = readl(line.base + line.clr_off);
	val &= ~line.bit;
	writel(val, line.base + line.clr_off);
	return 0;
}

static int ls2010_reset_deassert(struct reset_ctl *reset_ctl)
{
	struct ls2010_reset_priv *priv = dev_get_priv(reset_ctl->dev);
	struct ls2010_reset_line line;
	u32 val;
	int ret;

	ret = ls2010_reset_resolve(priv, reset_ctl->id, &line);
	if (ret) {
		return ret;
	}
	if (line.pair) {
		writel(line.bit, line.base + line.set_off);
		return 0;
	}
	val = readl(line.base + line.set_off);
	val |= line.bit;
	writel(val, line.base + line.set_off);
	return 0;
}

static int ls2010_reset_status(struct reset_ctl *reset_ctl)
{
	struct ls2010_reset_priv *priv = dev_get_priv(reset_ctl->dev);
	struct ls2010_reset_line line;
	u32 val;
	int ret;

	if (!priv->desc->status) {
		return -EOPNOTSUPP;
	}
	ret = ls2010_reset_resolve(priv, reset_ctl->id, &line);
	if (ret) {
		return ret;
	}
	if (line.pair) {
		return -EOPNOTSUPP;
	}
	val = readl(line.base + line.status_off);
	return !(val & line.bit);
}

static const struct reset_ops ls2010_reset_ops = {
	.rst_assert = ls2010_reset_assert,
	.rst_deassert = ls2010_reset_deassert,
	.rst_status = ls2010_reset_status,
};

static int ls2010_reset_probe(struct udevice *dev)
{
	const struct ls2010_reset_desc *desc;
	struct ls2010_reset_priv *priv = dev_get_priv(dev);

	desc = (const struct ls2010_reset_desc *)dev_get_driver_data(dev);
	if (!desc) {
		return -ENODEV;
	}
	priv->base = dev_remap_addr_index(dev, 0);
	if (!priv->base) {
		dev_err(dev, "failed to map reset base register\n");
		return -ENOMEM;
	}
	if (desc == &ls2010_pipe_reset) {
		priv->base_top = dev_remap_addr_index(dev, 1);
		if (!priv->base_top) {
			dev_err(dev, "failed to map pipe reset top register\n");
			return -ENOMEM;
		}
	}
	priv->desc = desc;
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
