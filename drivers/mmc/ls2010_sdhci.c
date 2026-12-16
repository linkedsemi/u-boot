// SPDX-License-Identifier: GPL-2.0+

#include <clk.h>
#include <dm.h>
#include <dm/pinctrl.h>
#include <linkedsemi/clk-ls2010.h>
#include <linkedsemi/ls2010-emmc-regs.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <log.h>
#include <regmap.h>
#include <reset.h>
#include <sdhci.h>
#include <syscon.h>

#define EMMC_MIN_FREQ			400000

#define LS2010_CLOCK_PLL_EN		0x0008
#define LS2010_TX_SRC_HZ		200000000
#define LS2010_SETTLE_US		1100
#define LS2010_RELOAD			2
#define LS2010_TAP_PRELOAD		0x00040080

#define LS2010_PIPE_TX_CFG		0x144
#define LS2010_PIPE_TAP			0x148
#define LS2010_PIPE_CTRL		0x14c

#define LS2010_MSHC_CTRL_R		0x508
#define LS2010_CMD_CONFLICT_CHECK	BIT(0)
#define LS2010_EMMC_CTRL_R		0x52c
#define LS2010_CARD_IS_EMMC		BIT(0)
#define LS2010_EMMC_RST_N		BIT(2)
#define LS2010_EMMC_RST_N_OE		BIT(3)

#define FLAG_IO_FIXED_1V8		BIT(0)

enum ls2010_sdhci_clk_id {
	LS2010_SDHCI_CLK_AXI,
	LS2010_SDHCI_CLK_AHB,
	LS2010_SDHCI_CLK_CORE,
	LS2010_SDHCI_CLK_TM,
	LS2010_SDHCI_CLK_TX,
	LS2010_SDHCI_CLK_RX,
	LS2010_SDHCI_CLK_COUNT,
};

struct ls2010_emmc_gear {
	u32 max_hz;
	u32 tx_cfg;
	u32 tap;
	u32 rx_src;
	u32 rx_div;
};

static const struct ls2010_emmc_gear ls2010_emmc_gears[] = {
	{  25000000u, 0x02000000u, 0x00000000u, 4u, 0u },
	{  66666667u, 0x04000000u, 0x00020436u, 2u, 3u },
};

static const char * const ls2010_clk_names[LS2010_SDHCI_CLK_COUNT] = {
	[LS2010_SDHCI_CLK_AXI] = "axi",
	[LS2010_SDHCI_CLK_AHB] = "ahb",
	[LS2010_SDHCI_CLK_CORE] = "core",
	[LS2010_SDHCI_CLK_TM] = "tm",
	[LS2010_SDHCI_CLK_TX] = "tx",
	[LS2010_SDHCI_CLK_RX] = "rx",
};

struct ls2010_sdhci_plat {
	struct mmc_config cfg;
	struct mmc mmc;
	u16 flags;
	struct regmap *pipe;
	struct clk clks[LS2010_SDHCI_CLK_COUNT];
	struct reset_ctl rsts[LS2010_SDHCI_CLK_COUNT];
	u32 last_rate;
};

static const struct ls2010_emmc_gear *ls2010_pick_gear(u32 hz)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(ls2010_emmc_gears) - 1; i++)
		if (hz <= ls2010_emmc_gears[i].max_hz)
			return &ls2010_emmc_gears[i];

	return &ls2010_emmc_gears[ARRAY_SIZE(ls2010_emmc_gears) - 1];
}

static void ls2010_vendor_init(struct sdhci_host *host)
{
	u16 val;

	val = sdhci_readw(host, LS2010_MSHC_CTRL_R);
	sdhci_writew(host, val & ~LS2010_CMD_CONFLICT_CHECK,
		     LS2010_MSHC_CTRL_R);
	val = sdhci_readw(host, LS2010_EMMC_CTRL_R);
	val |= LS2010_CARD_IS_EMMC | LS2010_EMMC_RST_N |
	       LS2010_EMMC_RST_N_OE;
	sdhci_writew(host, val, LS2010_EMMC_CTRL_R);
}

static int ls2010_clk_set_parent(struct clk *clk, const char *parent)
{
	int ret;

	ret = ls2010_emmc_clk_mux_set_parent(clk, parent);
	if (ret)
		log_warning("ls2010 sdhci: set parent %s for %s failed: %d\n",
			    parent, clk->dev->name, ret);
	return ret;
}

static void ls2010_release_clks(struct ls2010_sdhci_plat *plat, int count)
{
	int ret;

	ret = clk_release_all(plat->clks, count);
	if (ret)
		log_debug("ls2010 sdhci: clk_release_all failed: %d\n", ret);
}

static void ls2010_free_resets(struct ls2010_sdhci_plat *plat, int count)
{
	int i, ret;

	for (i = 0; i < count; i++) {
		ret = reset_free(&plat->rsts[i]);
		if (ret)
			log_debug("ls2010 sdhci: reset_free %d failed: %d\n",
				  i, ret);
	}
}

static void ls2010_framework_down(struct ls2010_sdhci_plat *plat)
{
	int i, ret;

	for (i = 0; i < LS2010_SDHCI_CLK_COUNT; i++) {
		ret = reset_assert(&plat->rsts[i]);
		if (ret)
			log_debug("ls2010 sdhci: reset_assert %d failed: %d\n",
				  i, ret);
	}
	ls2010_free_resets(plat, LS2010_SDHCI_CLK_COUNT);
	ls2010_release_clks(plat, LS2010_SDHCI_CLK_COUNT);
}

static int ls2010_init_framework(struct udevice *dev,
				 struct ls2010_sdhci_plat *plat)
{
	int i, ret;
	u32 soft_reg;

	ret = pinctrl_select_state(dev, "default");
	if (ret) {
		log_warning("ls2010 sdhci: pinctrl default failed: %d\n", ret);
		return ret;
	}

	for (i = 0; i < LS2010_SDHCI_CLK_COUNT; i++) {
		ret = clk_get_by_name(dev, ls2010_clk_names[i], &plat->clks[i]);
		if (ret) {
			log_warning("ls2010 sdhci: clock %s missing: %d\n",
				    ls2010_clk_names[i], ret);
			ls2010_release_clks(plat, i);
			return ret;
		}
	}

	for (i = 0; i < LS2010_SDHCI_CLK_COUNT; i++) {
		ret = reset_get_by_name(dev, ls2010_clk_names[i], &plat->rsts[i]);
		if (ret) {
			log_warning("ls2010 sdhci: reset %s missing: %d\n",
				    ls2010_clk_names[i], ret);
			ls2010_free_resets(plat, i);
			ls2010_release_clks(plat, LS2010_SDHCI_CLK_COUNT);
			return ret;
		}
	}

	for (i = 0; i < LS2010_SDHCI_CLK_COUNT; i++) {
		ret = reset_assert(&plat->rsts[i]);
		if (ret)
			goto err_framework;
	}
	udelay(20);

	ret = ls2010_clk_set_parent(&plat->clks[LS2010_SDHCI_CLK_TX],
				    "clk_cpll_200m");
	if (ret)
		goto err_framework;
	ret = ls2010_clk_set_parent(&plat->clks[LS2010_SDHCI_CLK_CORE],
				    "clk_cpll_200m");
	if (ret)
		goto err_framework;
	ret = ls2010_clk_set_parent(&plat->clks[LS2010_SDHCI_CLK_TM],
				    "clk_xtal_25m");
	if (ret)
		goto err_framework;
	ret = ls2010_clk_set_parent(&plat->clks[LS2010_SDHCI_CLK_RX],
				    "pad_emmc_sd_clk_i");
	if (ret)
		goto err_framework;

	ret = clk_set_rate(&plat->clks[LS2010_SDHCI_CLK_CORE], 200000000);
	if (ret < 0 && ret != -ENOSYS)
		goto err_framework;
	ret = clk_set_rate(&plat->clks[LS2010_SDHCI_CLK_TM], 25000000);
	if (ret < 0 && ret != -ENOSYS)
		goto err_framework;
	ret = clk_set_rate(&plat->clks[LS2010_SDHCI_CLK_TX], EMMC_MIN_FREQ);
	if (ret < 0 && ret != -ENOSYS)
		goto err_framework;
	ret = clk_set_rate(&plat->clks[LS2010_SDHCI_CLK_RX], 25000000);
	if (ret < 0 && ret != -ENOSYS)
		goto err_framework;

	for (i = 0; i < LS2010_SDHCI_CLK_COUNT; i++) {
		ret = clk_enable(&plat->clks[i]);
		if (ret && ret != -ENOSYS)
			goto err_framework;
	}
	udelay(20);

	for (i = 0; i < LS2010_SDHCI_CLK_COUNT; i++) {
		ret = reset_deassert(&plat->rsts[i]);
		if (ret)
			goto err_framework;
	}
	udelay(20);

	ls2010_emmc_stable_set(&plat->clks[LS2010_SDHCI_CLK_AXI]);
	ls2010_emmc_card_override_set(&plat->clks[LS2010_SDHCI_CLK_AXI]);

	ret = regmap_read(plat->pipe, LS2010_EMMC_CTL0, &soft_reg);
	if (ret) {
		log_warning("ls2010 sdhci: EMMC_CTL0 read failed: %d\n", ret);
		goto err_framework;
	}
	if ((soft_reg & LS2010_EMMC_SOFT_SIGNAL_MASK) !=
	    LS2010_EMMC_SOFT_SIGNAL_VALUE) {
		log_warning("ls2010 sdhci: EMMC_CTL0 soft-signal readback 0x%08x expected 0x%08x mask 0x%08x\n",
			    soft_reg, (u32)LS2010_EMMC_SOFT_SIGNAL_VALUE,
			    (u32)LS2010_EMMC_SOFT_SIGNAL_MASK);
		ret = -EIO;
		goto err_framework;
	}

	log_debug("ls2010 sdhci: framework core=%lu tm=%lu tx=%lu rx=%lu\n",
		  clk_get_rate(&plat->clks[LS2010_SDHCI_CLK_CORE]),
		  clk_get_rate(&plat->clks[LS2010_SDHCI_CLK_TM]),
		  clk_get_rate(&plat->clks[LS2010_SDHCI_CLK_TX]),
		  clk_get_rate(&plat->clks[LS2010_SDHCI_CLK_RX]));
	return 0;

err_framework:
	ls2010_framework_down(plat);
	return ret;
}

static int ls2010_load_clk(struct sdhci_host *host,
			   struct ls2010_sdhci_plat *plat, u32 clk)
{
	const struct ls2010_emmc_gear *gear;
	struct clk *tx = &plat->clks[LS2010_SDHCI_CLK_TX];
	struct clk *rx = &plat->clks[LS2010_SDHCI_CLK_RX];
	ulong rate;
	u32 base_hz, rx_hz, tx_cfg, tap;
	int ret;

	ret = clk_disable(tx);
	if (ret && ret != -ENOSYS)
		return ret;
	ret = clk_disable(rx);
	if (ret && ret != -ENOSYS)
		return ret;

	ret = clk_set_rate(tx, clk);
	if (ret < 0 && ret != -ENOSYS)
		return ret;
	rate = clk_get_rate(tx);
	if (!rate) {
		log_warning("ls2010 sdhci: tx clock rate is zero\n");
		return -EINVAL;
	}
	if (rate >> 32)
		return -EINVAL;
	base_hz = rate;
	gear = ls2010_pick_gear(base_hz);

	if (gear->rx_src == 2u) {
		ret = ls2010_clk_set_parent(rx, "clk_cpll_200m");
		if (ret)
			return ret;
		rx_hz = LS2010_TX_SRC_HZ / (gear->rx_div + 1u);
	} else {
		ret = ls2010_clk_set_parent(rx, "pad_emmc_sd_clk_i");
		if (ret)
			return ret;
		rx_hz = 25000000u;
	}
	ret = clk_set_rate(rx, rx_hz);
	if (ret < 0 && ret != -ENOSYS)
		return ret;

	ret = regmap_write(plat->pipe, LS2010_PIPE_TX_CFG, gear->tx_cfg);
	if (ret)
		return ret;
	ret = regmap_write(plat->pipe, LS2010_PIPE_TAP,
			   gear->tap | LS2010_TAP_PRELOAD);
	if (ret)
		return ret;
	ret = clk_enable(tx);
	if (ret && ret != -ENOSYS)
		return ret;
	ret = clk_enable(rx);
	if (ret && ret != -ENOSYS)
		return ret;
	ret = regmap_write(plat->pipe, LS2010_PIPE_TAP, gear->tap);
	if (ret)
		return ret;
	ret = regmap_write(plat->pipe, LS2010_PIPE_CTRL, 0);
	if (ret)
		return ret;

	if (clk_get_rate(rx) != rx_hz) {
		log_warning("ls2010 sdhci: rx clock %lu != %u\n",
			    clk_get_rate(rx), rx_hz);
		return -EINVAL;
	}
	ret = regmap_read(plat->pipe, LS2010_PIPE_TX_CFG, &tx_cfg);
	if (ret)
		return ret;
	ret = regmap_read(plat->pipe, LS2010_PIPE_TAP, &tap);
	if (ret)
		return ret;
	if (tx_cfg != gear->tx_cfg || tap != gear->tap) {
		log_warning("ls2010 sdhci: delay line did not stick\n");
		return -EINVAL;
	}

	if (plat->last_rate != base_hz) {
		plat->last_rate = base_hz;
		log_debug("ls2010 sdhci: tx=%u rx=%u tx_cfg=0x%08x tap=0x%08x\n",
			  base_hz, rx_hz, gear->tx_cfg, gear->tap);
	}
	return 0;
}

static void ls2010_sdhci_set_clock(struct sdhci_host *host, u32 div_arg)
{
	struct ls2010_sdhci_plat *plat = dev_get_plat(host->mmc->dev);
	u32 clk = host->mmc->clock;
	int i, ret = 0;

	if (!plat->pipe || !clk)
		return;

	for (i = 0; i < LS2010_RELOAD; i++) {
		sdhci_writew(host, 0, SDHCI_CLOCK_CONTROL);
		sdhci_writew(host, SDHCI_CLOCK_INT_EN |
			     LS2010_CLOCK_PLL_EN, SDHCI_CLOCK_CONTROL);
		ret = ls2010_load_clk(host, plat, clk);
		sdhci_writew(host, SDHCI_CLOCK_INT_EN |
			     SDHCI_CLOCK_CARD_EN | LS2010_CLOCK_PLL_EN,
			     SDHCI_CLOCK_CONTROL);
		udelay(LS2010_SETTLE_US);
	}
	if (ret)
		log_warning("ls2010 sdhci: set clock %u Hz failed: %d\n", clk,
			    ret);
}

static int ls2010_sdhci_set_ios_post(struct sdhci_host *host)
{
	struct ls2010_sdhci_plat *plat = dev_get_plat(host->mmc->dev);
	struct mmc *mmc = host->mmc;
	u16 reg;

	if (mmc->clock && !mmc->clk_disable)
		sdhci_writew(host, SDHCI_CLOCK_INT_EN |
			     SDHCI_CLOCK_CARD_EN | LS2010_CLOCK_PLL_EN,
			     SDHCI_CLOCK_CONTROL);

	reg = sdhci_readw(host, SDHCI_HOST_CONTROL2);
	reg &= ~SDHCI_CTRL_UHS_MASK;
	switch (mmc->selected_mode) {
	case MMC_HS:
	case MMC_HS_52:
		reg |= SDHCI_CTRL_UHS_SDR25;
		break;
	default:
		reg |= SDHCI_CTRL_UHS_SDR12;
		break;
	}
	if ((plat->flags & FLAG_IO_FIXED_1V8) ||
	    mmc->signal_voltage == MMC_SIGNAL_VOLTAGE_180)
		reg |= SDHCI_CTRL_VDD_180;
	else
		reg &= ~SDHCI_CTRL_VDD_180;
	sdhci_writew(host, reg, SDHCI_HOST_CONTROL2);

	ls2010_vendor_init(host);
	return 0;
}

static const struct sdhci_ops ls2010_sdhci_ops = {
	.set_clock = ls2010_sdhci_set_clock,
	.set_ios_post = ls2010_sdhci_set_ios_post,
};

static int ls2010_sdhci_of_to_plat(struct udevice *dev)
{
	struct ls2010_sdhci_plat *plat = dev_get_plat(dev);
	struct mmc_config *cfg = &plat->cfg;
	struct sdhci_host *host = dev_get_priv(dev);
	int ret;

	host->name = dev->name;
	host->ioaddr = dev_read_addr_ptr(dev);

	ret = mmc_of_parse(dev, cfg);
	if (ret)
		return ret;

	return 0;
}

static int ls2010_sdhci_bind(struct udevice *dev)
{
	struct ls2010_sdhci_plat *plat = dev_get_plat(dev);

	return sdhci_bind(dev, &plat->mmc, &plat->cfg);
}

static int ls2010_sdhci_probe(struct udevice *dev)
{
	struct mmc_uclass_priv *upriv = dev_get_uclass_priv(dev);
	struct ls2010_sdhci_plat *plat = dev_get_plat(dev);
	struct mmc_config *cfg = &plat->cfg;
	struct sdhci_host *host = dev_get_priv(dev);
	struct regmap *pipe;
	int ret;

	if (dev_read_bool(dev, "linkedsemi,io-fixed-1v8"))
		plat->flags |= FLAG_IO_FIXED_1V8;

	pipe = syscon_regmap_lookup_by_phandle(dev, "linkedsemi,pipe-sys");
	if (IS_ERR(pipe)) {
		log_warning("ls2010 sdhci: missing linkedsemi,pipe-sys\n");
		return PTR_ERR(pipe);
	}
	plat->pipe = pipe;

	ret = ls2010_init_framework(dev, plat);
	if (ret) {
		log_warning("ls2010 sdhci: framework init failed: %d\n", ret);
		return ret;
	}

	host->max_clk = clk_get_rate(&plat->clks[LS2010_SDHCI_CLK_CORE]);
	host->ops = &ls2010_sdhci_ops;
	host->mmc = &plat->mmc;
	host->mmc->priv = host;
	host->mmc->dev = dev;
	upriv->mmc = host->mmc;

	ret = sdhci_setup_cfg(cfg, host, cfg->f_max, EMMC_MIN_FREQ);
	if (ret) {
		ls2010_framework_down(plat);
		return ret;
	}

	ret = sdhci_probe(dev);
	if (ret) {
		ls2010_framework_down(plat);
		return ret;
	}

	ls2010_vendor_init(host);
	return 0;
}

static const struct udevice_id ls2010_sdhci_ids[] = {
	{ .compatible = "linkedsemi,dwcmshc-sdhci" }
};

U_BOOT_DRIVER(ls2010_sdhci_drv) = {
	.name		= "ls2010_sdhci",
	.id		= UCLASS_MMC,
	.of_match	= ls2010_sdhci_ids,
	.of_to_plat	= ls2010_sdhci_of_to_plat,
	.ops		= &sdhci_ops,
	.bind		= ls2010_sdhci_bind,
	.probe		= ls2010_sdhci_probe,
	.priv_auto	= sizeof(struct sdhci_host),
	.plat_auto	= sizeof(struct ls2010_sdhci_plat),
};
