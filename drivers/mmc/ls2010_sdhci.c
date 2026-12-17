// SPDX-License-Identifier: GPL-2.0+

#include <clk.h>
#include <clk-uclass.h>
#include <linux/clk-provider.h>
#include <dm/device.h>
#include <dm/device-internal.h>
#include <dm.h>
#include <dm/pinctrl.h>
#include <linkedsemi/clk-ls2010.h>
#include <linkedsemi/ls2010-emmc-regs.h>
#include <linkedsemi/ls2010-pipe-regs.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <log.h>
#include <regmap.h>
#include <reset.h>
#include <sdhci.h>
#include <syscon.h>
#include <wait_bit.h>

#define EMMC_MIN_FREQ			400000

/* LS2010 eMMC PHY settle/reload constants and PIPE delay-line offsets
 * from the LS2010 eMMC PHY bring-up sequence.
 */
#define LS2010_CLOCK_PLL_EN		0x0008
#define LS2010_TX_SRC_HZ		200000000
#define LS2010_SETTLE_US		1100
#define LS2010_CLOCK_STABLE_TIMEOUT_MS	10
#define LS2010_RELOAD			2
#define LS2010_RESET_ASSERT_US		20
#define LS2010_CLK_ENABLE_US		20
#define LS2010_RESET_RELEASE_US		20
#define LS2010_TAP_PRELOAD		0x00040080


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

/* eMMC PHY delay-line gears from the LS2010 eMMC bring-up table */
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

struct ls2010_clk_state {
	const char *parent_name;
	ulong rate;
	bool enabled;
};

struct ls2010_sdhci_plat {
	struct mmc_config cfg;
	struct mmc mmc;
	u16 flags;
	struct regmap *pipe;
	struct clk clks[LS2010_SDHCI_CLK_COUNT];
	struct reset_ctl rsts[LS2010_SDHCI_CLK_COUNT];
	int clock_error;
	bool clk_enabled[LS2010_SDHCI_CLK_COUNT];
	bool rst_obtained[LS2010_SDHCI_CLK_COUNT];
	bool framework_up;
};

static const struct ls2010_emmc_gear *ls2010_pick_gear(u32 hz)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(ls2010_emmc_gears); i++)
		if (hz <= ls2010_emmc_gears[i].max_hz) {
			return &ls2010_emmc_gears[i];
		}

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

	ret = ls2010_clk_mux_set_parent(clk, parent);
	if (ret) {
		log_warning("ls2010 sdhci: set parent %s for %s failed: %d\n",
			    parent, clk->dev->name, ret);
	}
	return ret;
}

static int ls2010_capture_clk(struct clk *clk, bool enabled,
			      struct ls2010_clk_state *st)
{
	struct clk *c;
	struct clk *p;
	const struct clk_ops *ops;
	int ret;

	st->enabled = enabled;
	st->parent_name = NULL;
	st->rate = clk_get_rate(clk);
	ret = clk_get_by_id(clk->id, &c);
	if (ret) {
		return ret;
	}

	while (c && c->dev) {
		ops = (const struct clk_ops *)device_get_ops(c->dev);
		if (ops && ops->set_parent) {
			p = clk_get_parent(c);
			if (!IS_ERR_OR_NULL(p) && p->dev) {
				st->parent_name = p->dev->name;
			}
			break;
		}
		c = c->dev->parent ? dev_get_clk_ptr(c->dev->parent) : NULL;
	}

	return 0;
}

static void ls2010_restore_clk(struct clk *clk,
			       const struct ls2010_clk_state *st,
			       bool *enabled)
{
	int ret;

	if (st->parent_name) {
		ret = ls2010_clk_set_parent(clk, st->parent_name);
		if (ret) {
			log_warning("ls2010 sdhci: restore parent for %s failed: %d\n",
				    clk->dev->name, ret);
		}
	}
	if (st->rate) {
		ret = clk_set_rate(clk, st->rate);
		if (ret < 0 && ret != -ENOSYS) {
			log_warning("ls2010 sdhci: restore rate for %s failed: %d\n",
				    clk->dev->name, ret);
		}
	}
	if (st->enabled && !*enabled) {
		ret = clk_enable(clk);
		if (ret && ret != -ENOSYS) {
			log_warning("ls2010 sdhci: restore enable for %s failed: %d\n",
				    clk->dev->name, ret);
		} else {
			*enabled = true;
		}
	} else if (!st->enabled && *enabled) {
		ret = clk_disable(clk);
		if (ret && ret != -ENOSYS) {
			log_warning("ls2010 sdhci: restore disable for %s failed: %d\n",
				    clk->dev->name, ret);
		} else {
			*enabled = false;
		}
	}
}

static void ls2010_free_resets(struct ls2010_sdhci_plat *plat, int count)
{
	int i, ret;

	for (i = 0; i < count; i++) {
		if (!plat->rst_obtained[i]) {
			continue;
		}
		ret = reset_free(&plat->rsts[i]);
		if (ret) {
			log_debug("ls2010 sdhci: reset_free %d failed: %d\n",
				  i, ret);
		}
		plat->rst_obtained[i] = false;
	}
}

static int ls2010_emmc_stable_set(struct ls2010_sdhci_plat *plat)
{
	return regmap_update_bits(plat->pipe, LS2010_EMMC_CTL0,
				  LS2010_EMMC_SOFT_STABLE_MASK,
				  LS2010_EMMC_SOFT_STABLE_MASK);
}

static int ls2010_emmc_card_override_set(struct ls2010_sdhci_plat *plat)
{
	u32 reg;
	int ret;

	ret = regmap_update_bits(plat->pipe, LS2010_EMMC_CTL0,
				 LS2010_EMMC_SOFT_OVERRIDE_MASK,
				 LS2010_EMMC_SOFT_CARD_DETECT_N |
				 LS2010_EMMC_SOFT_CARD_WRITE_PROT);
	if (ret) {
		return ret;
	}

	ret = regmap_read(plat->pipe, LS2010_EMMC_CTL0, &reg);
	if (ret) {
		return ret;
	}
	if ((reg & LS2010_EMMC_SOFT_OVERRIDE_MASK) !=
	    (LS2010_EMMC_SOFT_CARD_DETECT_N |
	     LS2010_EMMC_SOFT_CARD_WRITE_PROT)) {
		log_warning("ls2010 sdhci: EMMC_CTL0 0x%08x: card override not set\n",
			    reg);
		return -EIO;
	}

	return 0;
}

static void ls2010_framework_down(struct udevice *dev,
				  struct ls2010_sdhci_plat *plat)
{
	int i, ret;

	for (i = 0; i < LS2010_SDHCI_CLK_COUNT; i++) {
		if (!plat->rst_obtained[i]) {
			continue;
		}
		ret = reset_assert(&plat->rsts[i]);
		if (ret) {
			log_debug("ls2010 sdhci: reset_assert %d failed: %d\n",
				  i, ret);
		}
	}

	for (i = LS2010_SDHCI_CLK_COUNT - 1; i >= 0; i--) {
		if (!plat->clk_enabled[i]) {
			continue;
		}
		ret = clk_disable(&plat->clks[i]);
		if (ret && ret != -ENOSYS) {
			log_warning("ls2010 sdhci: clock disable %d failed: %d\n",
				    i, ret);
		} else {
			plat->clk_enabled[i] = false;
		}
	}

	ls2010_free_resets(plat, LS2010_SDHCI_CLK_COUNT);

	ret = pinctrl_select_state(dev, "idle");
	if (ret && ret != -ENODEV && ret != -ENOENT) {
		log_debug("ls2010 sdhci: pinctrl idle state failed: %d\n", ret);
	}
	plat->framework_up = false;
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
			goto err_framework;
		}
	}

	for (i = 0; i < LS2010_SDHCI_CLK_COUNT; i++) {
		ret = reset_get_by_name(dev, ls2010_clk_names[i], &plat->rsts[i]);
		if (ret) {
			log_warning("ls2010 sdhci: reset %s missing: %d\n",
				    ls2010_clk_names[i], ret);
			goto err_framework;
		}
		plat->rst_obtained[i] = true;
	}

	for (i = 0; i < LS2010_SDHCI_CLK_COUNT; i++) {
		ret = reset_assert(&plat->rsts[i]);
		if (ret) {
			goto err_framework;
		}
	}
	udelay(LS2010_RESET_ASSERT_US);

	ret = ls2010_clk_set_parent(&plat->clks[LS2010_SDHCI_CLK_TX],
				    "clk_cpll_200m");
	if (ret) {
		goto err_framework;
	}
	ret = ls2010_clk_set_parent(&plat->clks[LS2010_SDHCI_CLK_CORE],
				    "clk_cpll_200m");
	if (ret) {
		goto err_framework;
	}
	ret = ls2010_clk_set_parent(&plat->clks[LS2010_SDHCI_CLK_TM],
				    "clk_xtal_25m");
	if (ret) {
		goto err_framework;
	}
	ret = ls2010_clk_set_parent(&plat->clks[LS2010_SDHCI_CLK_RX],
				    "pad_emmc_sd_clk_i");
	if (ret) {
		goto err_framework;
	}

	ret = clk_set_rate(&plat->clks[LS2010_SDHCI_CLK_CORE], 200000000);
	if (ret < 0 && ret != -ENOSYS) {
		goto err_framework;
	}
	ret = clk_set_rate(&plat->clks[LS2010_SDHCI_CLK_TM], 25000000);
	if (ret < 0 && ret != -ENOSYS) {
		goto err_framework;
	}
	ret = clk_set_rate(&plat->clks[LS2010_SDHCI_CLK_TX], EMMC_MIN_FREQ);
	if (ret < 0 && ret != -ENOSYS) {
		goto err_framework;
	}
	ret = clk_set_rate(&plat->clks[LS2010_SDHCI_CLK_RX], 25000000);
	if (ret < 0 && ret != -ENOSYS) {
		goto err_framework;
	}

	for (i = 0; i < LS2010_SDHCI_CLK_COUNT; i++) {
		ret = clk_enable(&plat->clks[i]);
		if (ret && ret != -ENOSYS) {
			goto err_framework;
		}
		plat->clk_enabled[i] = true;
	}
	udelay(LS2010_CLK_ENABLE_US);

	for (i = 0; i < LS2010_SDHCI_CLK_COUNT; i++) {
		ret = reset_deassert(&plat->rsts[i]);
		if (ret) {
			goto err_framework;
		}
	}
	udelay(LS2010_RESET_RELEASE_US);

	ret = ls2010_emmc_stable_set(plat);
	if (ret) {
		log_warning("ls2010 sdhci: EMMC_CTL0 stable set failed: %d\n", ret);
		goto err_framework;
	}
	ret = ls2010_emmc_card_override_set(plat);
	if (ret) {
		log_warning("ls2010 sdhci: EMMC_CTL0 card override failed: %d\n",
			    ret);
		goto err_framework;
	}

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

	plat->framework_up = true;
	log_debug("ls2010 sdhci: framework core=%lu tm=%lu tx=%lu rx=%lu\n",
		  clk_get_rate(&plat->clks[LS2010_SDHCI_CLK_CORE]),
		  clk_get_rate(&plat->clks[LS2010_SDHCI_CLK_TM]),
		  clk_get_rate(&plat->clks[LS2010_SDHCI_CLK_TX]),
		  clk_get_rate(&plat->clks[LS2010_SDHCI_CLK_RX]));
	return 0;

err_framework:
	ls2010_framework_down(dev, plat);
	return ret;
}

static void ls2010_restore_pipe(struct ls2010_sdhci_plat *plat, u32 tx_cfg,
				u32 tap, u32 ctrl)
{
	int ret;

	ret = regmap_write(plat->pipe, LS2010_PIPE_TX_CFG, tx_cfg);
	if (ret) {
		log_warning("ls2010 sdhci: restore PIPE_TX_CFG failed: %d\n", ret);
	}
	ret = regmap_write(plat->pipe, LS2010_PIPE_TAP, tap);
	if (ret) {
		log_warning("ls2010 sdhci: restore PIPE_TAP failed: %d\n", ret);
	}
	ret = regmap_write(plat->pipe, LS2010_PIPE_CTRL, ctrl);
	if (ret) {
		log_warning("ls2010 sdhci: restore PIPE_CTRL failed: %d\n", ret);
	}
}

static int ls2010_load_clk(struct sdhci_host *host,
			   struct ls2010_sdhci_plat *plat, u32 clk)
{
	const struct ls2010_emmc_gear *gear;
	struct clk *tx = &plat->clks[LS2010_SDHCI_CLK_TX];
	struct clk *rx = &plat->clks[LS2010_SDHCI_CLK_RX];
	struct ls2010_clk_state old_tx, old_rx;
	ulong rate;
	u32 base_hz, rx_hz, tx_cfg, tap;
	u32 old_tx_cfg = 0, old_tap = 0, old_ctrl = 0;
	bool pipe_saved = false;
	int ret;

	ret = ls2010_capture_clk(tx, plat->clk_enabled[LS2010_SDHCI_CLK_TX],
				 &old_tx);
	if (ret) {
		return ret;
	}
	ret = ls2010_capture_clk(rx, plat->clk_enabled[LS2010_SDHCI_CLK_RX],
				 &old_rx);
	if (ret) {
		return ret;
	}
	ret = regmap_read(plat->pipe, LS2010_PIPE_TX_CFG, &old_tx_cfg);
	if (ret) {
		return ret;
	}
	ret = regmap_read(plat->pipe, LS2010_PIPE_TAP, &old_tap);
	if (ret) {
		return ret;
	}
	ret = regmap_read(plat->pipe, LS2010_PIPE_CTRL, &old_ctrl);
	if (ret) {
		return ret;
	}
	pipe_saved = true;

	if (plat->clk_enabled[LS2010_SDHCI_CLK_TX]) {
		ret = clk_disable(tx);
		if (ret && ret != -ENOSYS) {
			goto err_restore;
		}
		plat->clk_enabled[LS2010_SDHCI_CLK_TX] = false;
	}
	if (plat->clk_enabled[LS2010_SDHCI_CLK_RX]) {
		ret = clk_disable(rx);
		if (ret && ret != -ENOSYS) {
			goto err_restore;
		}
		plat->clk_enabled[LS2010_SDHCI_CLK_RX] = false;
	}

	ret = clk_set_rate(tx, clk);
	if (ret < 0 && ret != -ENOSYS) {
		goto err_restore;
	}
	rate = clk_get_rate(tx);
	if (!rate) {
		log_warning("ls2010 sdhci: tx clock rate is zero\n");
		ret = -EINVAL;
		goto err_restore;
	}
	if (rate >> 32) {
		ret = -EINVAL;
		goto err_restore;
	}
	base_hz = rate;
	gear = ls2010_pick_gear(base_hz);

	if (gear->rx_src == 2u) {
		ret = ls2010_clk_set_parent(rx, "clk_cpll_200m");
		if (ret) {
			goto err_restore;
		}
		rx_hz = LS2010_TX_SRC_HZ / (gear->rx_div + 1u);
	} else {
		ret = ls2010_clk_set_parent(rx, "pad_emmc_sd_clk_i");
		if (ret) {
			goto err_restore;
		}
		rx_hz = 25000000u;
	}
	ret = clk_set_rate(rx, rx_hz);
	if (ret < 0 && ret != -ENOSYS) {
		goto err_restore;
	}

	ret = regmap_write(plat->pipe, LS2010_PIPE_TX_CFG, gear->tx_cfg);
	if (ret) {
		goto err_restore;
	}
	ret = regmap_write(plat->pipe, LS2010_PIPE_TAP,
			   gear->tap | LS2010_TAP_PRELOAD);
	if (ret) {
		goto err_restore;
	}
	ret = clk_enable(tx);
	if (ret && ret != -ENOSYS) {
		goto err_restore;
	}
	plat->clk_enabled[LS2010_SDHCI_CLK_TX] = true;
	ret = clk_enable(rx);
	if (ret && ret != -ENOSYS) {
		goto err_restore;
	}
	plat->clk_enabled[LS2010_SDHCI_CLK_RX] = true;
	ret = regmap_write(plat->pipe, LS2010_PIPE_TAP, gear->tap);
	if (ret) {
		goto err_restore;
	}
	ret = regmap_write(plat->pipe, LS2010_PIPE_CTRL, 0);
	if (ret) {
		goto err_restore;
	}

	if (clk_get_rate(rx) != rx_hz) {
		log_warning("ls2010 sdhci: rx clock %lu != %u\n",
			    clk_get_rate(rx), rx_hz);
		ret = -EINVAL;
		goto err_restore;
	}
	ret = regmap_read(plat->pipe, LS2010_PIPE_TX_CFG, &tx_cfg);
	if (ret) {
		goto err_restore;
	}
	ret = regmap_read(plat->pipe, LS2010_PIPE_TAP, &tap);
	if (ret) {
		goto err_restore;
	}
	if (tx_cfg != gear->tx_cfg || tap != gear->tap) {
		log_warning("ls2010 sdhci: delay line did not stick\n");
		ret = -EINVAL;
		goto err_restore;
	}

	return 0;

err_restore:
	if (pipe_saved) {
		ls2010_restore_pipe(plat, old_tx_cfg, old_tap, old_ctrl);
	}
	ls2010_restore_clk(tx, &old_tx, &plat->clk_enabled[LS2010_SDHCI_CLK_TX]);
	ls2010_restore_clk(rx, &old_rx, &plat->clk_enabled[LS2010_SDHCI_CLK_RX]);
	return ret;
}
static void ls2010_sdhci_set_clock(struct sdhci_host *host, u32 div_arg)
{
	struct ls2010_sdhci_plat *plat = dev_get_plat(host->mmc->dev);
	u32 clk = host->mmc->clock;
	int i, ret = 0;

	if (!plat->pipe || !clk) {
		return;
	}

	plat->clock_error = 0;
	for (i = 0; i < LS2010_RELOAD; i++) {
		sdhci_writew(host, 0, SDHCI_CLOCK_CONTROL);
		sdhci_writew(host, SDHCI_CLOCK_INT_EN |
			     LS2010_CLOCK_PLL_EN, SDHCI_CLOCK_CONTROL);
		ret = wait_for_bit_le16(host->ioaddr + SDHCI_CLOCK_CONTROL,
					SDHCI_CLOCK_INT_STABLE, true,
					LS2010_CLOCK_STABLE_TIMEOUT_MS, false);
		if (ret) {
			log_warning("ls2010 sdhci: internal clock not stable\n");
			break;
		}
		ret = ls2010_load_clk(host, plat, clk);
		if (ret) {
			sdhci_writew(host, SDHCI_CLOCK_INT_EN,
				     SDHCI_CLOCK_CONTROL);
			break;
		}
		sdhci_writew(host, SDHCI_CLOCK_INT_EN |
			     SDHCI_CLOCK_CARD_EN | LS2010_CLOCK_PLL_EN,
			     SDHCI_CLOCK_CONTROL);
		udelay(LS2010_SETTLE_US);
	}
	if (ret) {
		plat->clock_error = ret;
		log_warning("ls2010 sdhci: set clock %u Hz failed: %d\n", clk,
			    ret);
	}
}

static int ls2010_sdhci_set_ios_post(struct sdhci_host *host)
{
	struct ls2010_sdhci_plat *plat = dev_get_plat(host->mmc->dev);
	struct mmc *mmc = host->mmc;
	u16 reg;

	if (plat->clock_error) {
		int err = plat->clock_error;

		plat->clock_error = 0;
		log_warning("ls2010 sdhci: clock setup failed: %d\n", err);
		return -EIO;
	}

	reg = sdhci_readw(host, SDHCI_HOST_CONTROL2);
	reg &= ~SDHCI_CTRL_UHS_MASK;
	switch (mmc->selected_mode) {
	case MMC_LEGACY:
		reg |= SDHCI_CTRL_UHS_SDR12;
		break;
	case MMC_HS:
	case MMC_HS_52:
		reg |= SDHCI_CTRL_UHS_SDR25;
		break;
	default:
		log_warning("ls2010 sdhci: unsupported timing mode %d\n",
			    mmc->selected_mode);
		return -EOPNOTSUPP;
	}
	if ((plat->flags & FLAG_IO_FIXED_1V8) ||
	    mmc->signal_voltage == MMC_SIGNAL_VOLTAGE_180) {
		reg |= SDHCI_CTRL_VDD_180;
	} else {
		reg &= ~SDHCI_CTRL_VDD_180;
	}

	if (mmc->clock && !mmc->clk_disable) {
		sdhci_writew(host, SDHCI_CLOCK_INT_EN |
			     SDHCI_CLOCK_CARD_EN | LS2010_CLOCK_PLL_EN,
			     SDHCI_CLOCK_CONTROL);
	}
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
	if (!host->ioaddr) {
		log_warning("ls2010 sdhci: missing reg address\n");
		return -EINVAL;
	}

	ret = mmc_of_parse(dev, cfg);
	if (ret) {
		return ret;
	}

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

	if (dev_read_bool(dev, "linkedsemi,io-fixed-1v8")) {
		plat->flags |= FLAG_IO_FIXED_1V8;
	}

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
	if (!host->max_clk) {
		log_warning("ls2010 sdhci: invalid core clock rate\n");
		ls2010_framework_down(dev, plat);
		return -EINVAL;
	}
	host->ops = &ls2010_sdhci_ops;
	host->mmc = &plat->mmc;
	host->mmc->priv = host;
	host->mmc->dev = dev;
	upriv->mmc = host->mmc;

	ret = sdhci_setup_cfg(cfg, host, cfg->f_max, EMMC_MIN_FREQ);
	if (ret) {
		ls2010_framework_down(dev, plat);
		return ret;
	}

	ret = sdhci_probe(dev);
	if (ret) {
		ls2010_framework_down(dev, plat);
		return ret;
	}

	ls2010_vendor_init(host);
	return 0;
}

static int ls2010_sdhci_remove(struct udevice *dev)
{
	struct ls2010_sdhci_plat *plat = dev_get_plat(dev);

	if (plat->framework_up) {
		ls2010_framework_down(dev, plat);
	}
	plat->pipe = NULL;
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
	.remove		= ls2010_sdhci_remove,
	.priv_auto	= sizeof(struct sdhci_host),
	.plat_auto	= sizeof(struct ls2010_sdhci_plat),
};
