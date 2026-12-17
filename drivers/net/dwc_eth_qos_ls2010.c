// SPDX-License-Identifier: GPL-2.0+

#include <dm.h>
#include <dm/device.h>
#include <dm/device-internal.h>
#include <dm/device_compat.h>
#include <dm/lists.h>
#include <clk.h>
#include <reset.h>
#include <dm/pinctrl.h>
#include <syscon.h>
#include <regmap.h>
#include <eth_phy.h>
#include <wait_bit.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <net.h>
#include <linkedsemi/clk-ls2010.h>

#include "dwc_eth_qos.h"

#define LS2010_PERIPH_SYS_ETH0_CTRL		0x5c
#define LS2010_PERIPH_SYS_ETH_DLY_CTRL		0x64
#define LS2010_PERIPH_SYS_CRG_AXI_TOP_RST	0x70
#define LS2010_PERIPH_SYS_CRG_AHB_TOP_RST	0x88
#define LS2010_PERIPH_SYS_SOFT_RST_N		0x180
#define LS2010_PERIPH_SYS_SOFT_RST_N_CLR	0x184
#define LS2010_PERIPH_SYS_CLK_ETH0_RX_SW	0xbc
#define LS2010_PERIPH_SYS_CLK_ETH0_RX_DIV	0xc0
#define LS2010_PERIPH_SYS_CLK_ETH0_RMII_CG	0xdc
#define LS2010_PERIPH_SYS_ETH0_AXI_TOP_BIT	5
#define LS2010_PERIPH_SYS_ETH0_AHB_TOP_BIT	1

#define LS2010_CPU1_SYS_DDR_SYS_CFG_REG2	0x27c
#define LS2010_CPU1_SYS_PERIPH_SYS_CFG_REG1	0x28c
#define LS2010_CPU1_SYS_PERIPH_SYS_CFG_REG4	0x298
#define LS2010_CPU1_SYS_TOP_SYS_CFG_REG1	0x29c
#define LS2010_CPU1_SYS_DDR_AXI_DMC_GATE	BIT(12)
#define LS2010_CPU1_SYS_DDR_AXI_SRAM_GATE	BIT(13)
#define LS2010_CPU1_SYS_ETH0_AXI_GATE		BIT(16)
#define LS2010_CPU1_SYS_ETH0_AHB_GATE		BIT(12)
#define LS2010_CPU1_SYS_ANA_PIPE_APB_GATE	BIT(12)
#define LS2010_CPU1_SYS_PCIE2_PHY_APB_GATE	BIT(17)

#define LS2010_CPU0_SYS_AHB_TOP_RST		0x158
#define LS2010_CPU0_SYS_PLL_CPU_TOP_RST		0x160
#define LS2010_CPU0_SYS_CFG_REG1		0x190
#define LS2010_CPU0_SYS_CFG_REG2		0x194
#define LS2010_CPU0_SYS_AHB_TOP_RST_BIT		BIT(2)
#define LS2010_CPU0_SYS_PLL_CPU_TOP_RST_BIT	BIT(8)
#define LS2010_CPU0_SYS_SGETH0_AHB_GATE		BIT(13)
#define LS2010_CPU0_SYS_SGETH0_AXI_GATE		BIT(25)


/* LS2010 SGMII SerDes register and power-up sequence values */
#define LS2010_SERDES_CTL0			0x58
#define LS2010_SERDES_CTL1			0x5c
#define LS2010_SERDES_STATUS			0x60
#define LS2010_SERDES_PLL_DIV			0x104
#define LS2010_SERDES_CTL0_VAL			0x10cbc071
#define LS2010_SERDES_CTL1_VAL			0x01404000
#define LS2010_SERDES_CTL0_RELEASE		0x00000302
#define LS2010_SERDES_PLL_DIV_VAL		0x00036400
#define LS2010_SERDES_PLL_LOCK			BIT(1)


#define LS2010_MAC_PCS_AN_CTRL			0x0e0
#define LS2010_MAC_PCS_AN_STATUS		0x0e4
#define LS2010_MAC_PHYIF_STATUS			0x0f8
#define LS2010_MAC_PCS_AN_START			0x00001200
#define LS2010_MAC_PCS_AN_DONE			BIT(5)
#define LS2010_MAC_PHYIF_LINK_UP		BIT(19)

/* LS2010 RGMII interface and delay-line values from the vendor bring-up table */
#define LS2010_RGMII_CTRL_1000			0x1801c220
#define LS2010_RGMII_CTRL_OTHER			0x1801c226
#define LS2010_RGMII_DLY_1000			0x100e
#define LS2010_RGMII_DLY_OTHER			0x3b
#define LS2010_RGMII_RX_SRC_PAD			BIT(2)
#define LS2010_RGMII_SOFT_RST_CLEAR		0x5
#define LS2010_RGMII_SOFT_RST_RELEASE		0x3f

/* The LS2010 RGMII0 MAC CSR clock is 200 MHz; CR=6 is the value used by the
 * LS2010 RGMII integration for that CSR clock rate.
 */
#define LS2010_MDIO_CR_200MHZ			6
#define LS2010_FIFO_SZ				4096
#define LS2010_PCS_AN_TIMEOUT_MS		1500
#define LS2010_SERDES_PLL_LOCK_TRIES		20

#define LS2010_SPEED_125M			125000000UL
#define LS2010_SPEED_25M			25000000UL
#define LS2010_SPEED_2P5M			2500000UL

enum ls2010_clk_id {
	LS2010_CLK_AXI,
	LS2010_CLK_AHB,
	LS2010_CLK_TX,
	LS2010_CLK_RX,
	LS2010_CLK_RMII,
	LS2010_CLK_TX125,
	LS2010_CLK_RX125,
	LS2010_CLK_COUNT,
};

enum ls2010_rst_id {
	LS2010_RST_TX,
	LS2010_RST_RX,
	LS2010_RST_TX125,
	LS2010_RST_RX125,
	LS2010_RST_RMII,
	LS2010_RST_COUNT,
};

static const char * const ls2010_clk_names[LS2010_CLK_COUNT] = {
	[LS2010_CLK_AXI] = "stmmaceth",
	[LS2010_CLK_AHB] = "pclk",
	[LS2010_CLK_TX] = "tx",
	[LS2010_CLK_RX] = "rx",
	[LS2010_CLK_RMII] = "rmii",
	[LS2010_CLK_TX125] = "tx125",
	[LS2010_CLK_RX125] = "rx125",
};

static const char * const ls2010_rst_names[LS2010_RST_COUNT] = {
	[LS2010_RST_TX] = "tx",
	[LS2010_RST_RX] = "rx",
	[LS2010_RST_TX125] = "tx125",
	[LS2010_RST_RX125] = "rx125",
	[LS2010_RST_RMII] = "rmii",
};

struct ls2010_eth_priv {
	bool is_sgmii;
	struct regmap *periph_sys;
	struct regmap *cpu0_sys;
	struct regmap *cpu1_sys;
	struct regmap *ana_pipe;
	struct regmap *pcie2_phy;
	struct clk clks[LS2010_CLK_COUNT];
	struct reset_ctl rsts[LS2010_RST_COUNT];
	bool has_clk[LS2010_CLK_COUNT];
	bool clk_on[LS2010_CLK_COUNT];
	bool has_rst[LS2010_RST_COUNT];
};

static struct ls2010_eth_priv *ls2010_eth_get_priv(struct udevice *dev)
{
	struct eth_pdata *pdata = dev_get_plat(dev);

	return pdata ? pdata->priv_pdata : NULL;
}

static int ls2010_regmap_write(struct regmap *map, uint offset, uint value)
{
	int ret;

	ret = regmap_write(map, offset, value);
	if (ret) {
		pr_err("ls2010: regmap write 0x%x failed: %d\n", offset, ret);
	}

	return ret;
}

static int ls2010_regmap_update_bits(struct regmap *map, uint offset,
				     uint mask, uint value)
{
	int ret;

	ret = regmap_update_bits(map, offset, mask, value);
	if (ret) {
		pr_err("ls2010: regmap update 0x%x failed: %d\n",
		       offset, ret);
	}

	return ret;
}

static int ls2010_eth_get_clk(struct udevice *dev, const char *name,
			      struct clk *clk, bool optional)
{
	int ret;

	ret = clk_get_by_name(dev, name, clk);
	if (ret) {
		if (optional) {
			pr_debug("ls2010: optional clock %s not found: %d\n",
				 name, ret);
		} else {
			pr_err("ls2010: clock %s not found: %d\n", name, ret);
		}
	}

	return ret;
}

static int ls2010_eth_get_reset(struct udevice *dev, const char *name,
				struct reset_ctl *rst, bool optional)
{
	int ret;

	ret = reset_get_by_name(dev, name, rst);
	if (ret) {
		if (optional) {
			pr_debug("ls2010: optional reset %s not found: %d\n",
				 name, ret);
		} else {
			pr_err("ls2010: reset %s not found: %d\n", name, ret);
		}
	}

	return ret;
}

static int ls2010_eth_deassert_resets(struct ls2010_eth_priv *p)
{
	int i, j, ret, err;

	for (i = 0; i < LS2010_RST_COUNT; i++) {
		if (!p->has_rst[i]) {
			continue;
		}
		ret = reset_deassert(&p->rsts[i]);
		if (ret) {
			for (j = i - 1; j >= 0; j--) {
				if (!p->has_rst[j]) {
					continue;
				}
				err = reset_assert(&p->rsts[j]);
				if (err) {
					pr_err("ls2010: reset assert %d failed: %d\n",
					       j, err);
				}
			}
			return ret;
		}
	}

	return 0;
}

static int ls2010_eth_assert_resets(struct ls2010_eth_priv *p)
{
	int i, ret, err = 0;

	for (i = LS2010_RST_COUNT - 1; i >= 0; i--) {
		if (!p->has_rst[i]) {
			continue;
		}
		ret = reset_assert(&p->rsts[i]);
		if (ret) {
			pr_err("ls2010: reset assert %d failed: %d\n", i, ret);
			if (!err) {
				err = ret;
			}
		}
	}

	return err;
}

static void ls2010_eth_free_resets(struct ls2010_eth_priv *p)
{
	int i, ret;

	for (i = 0; i < LS2010_RST_COUNT; i++) {
		if (!p->has_rst[i]) {
			continue;
		}
		ret = reset_free(&p->rsts[i]);
		if (ret) {
			pr_err("ls2010: reset free %d failed: %d\n", i, ret);
		}
	}
}

static int ls2010_rgmii_hw_init(struct ls2010_eth_priv *p)
{
	int ret;

	ret = ls2010_regmap_update_bits(p->periph_sys,
					LS2010_PERIPH_SYS_CRG_AXI_TOP_RST,
					BIT(LS2010_PERIPH_SYS_ETH0_AXI_TOP_BIT),
					BIT(LS2010_PERIPH_SYS_ETH0_AXI_TOP_BIT));
	if (ret) {
		return ret;
	}

	ret = ls2010_regmap_update_bits(p->periph_sys,
					LS2010_PERIPH_SYS_CRG_AHB_TOP_RST,
					BIT(LS2010_PERIPH_SYS_ETH0_AHB_TOP_BIT),
					BIT(LS2010_PERIPH_SYS_ETH0_AHB_TOP_BIT));
	if (ret) {
		return ret;
	}

	ret = ls2010_regmap_update_bits(p->cpu1_sys,
					LS2010_CPU1_SYS_PERIPH_SYS_CFG_REG1,
					LS2010_CPU1_SYS_ETH0_AXI_GATE,
					LS2010_CPU1_SYS_ETH0_AXI_GATE);
	if (ret) {
		return ret;
	}

	ret = ls2010_regmap_update_bits(p->cpu1_sys,
					LS2010_CPU1_SYS_PERIPH_SYS_CFG_REG4,
					LS2010_CPU1_SYS_ETH0_AHB_GATE,
					LS2010_CPU1_SYS_ETH0_AHB_GATE);
	if (ret) {
		return ret;
	}

	ret = ls2010_regmap_update_bits(p->cpu1_sys,
					LS2010_CPU1_SYS_DDR_SYS_CFG_REG2,
					LS2010_CPU1_SYS_DDR_AXI_DMC_GATE |
					LS2010_CPU1_SYS_DDR_AXI_SRAM_GATE,
					LS2010_CPU1_SYS_DDR_AXI_DMC_GATE |
					LS2010_CPU1_SYS_DDR_AXI_SRAM_GATE);
	if (ret) {
		return ret;
	}

	ret = ls2010_regmap_write(p->periph_sys,
				  LS2010_PERIPH_SYS_CLK_ETH0_RX_SW,
				  LS2010_RGMII_RX_SRC_PAD);
	if (ret) {
		return ret;
	}

	ret = ls2010_regmap_write(p->periph_sys,
				  LS2010_PERIPH_SYS_CLK_ETH0_RX_DIV, 0);
	if (ret) {
		return ret;
	}

	return ls2010_regmap_write(p->periph_sys,
				   LS2010_PERIPH_SYS_CLK_ETH0_RMII_CG, 1);
}

static int ls2010_clk_set_rate(struct clk *clk, unsigned long rate,
			       const char *name)
{
	ulong ret;

	ret = clk_set_rate(clk, rate);
	if (IS_ERR_VALUE(ret)) {
		pr_err("ls2010: set %s rate %lu failed: %ld\n", name, rate,
		       (long)ret);
		return (int)ret;
	}

	return 0;
}

static int ls2010_rgmii_set_speed(struct ls2010_eth_priv *p, int speed)
{
	unsigned long rate;
	u32 ctrl;
	u32 dly;
	int ret;

	switch (speed) {
	case 1000:
		rate = LS2010_SPEED_125M;
		ctrl = LS2010_RGMII_CTRL_1000;
		dly = LS2010_RGMII_DLY_1000;
		break;
	case 100:
		rate = LS2010_SPEED_25M;
		ctrl = LS2010_RGMII_CTRL_OTHER;
		dly = LS2010_RGMII_DLY_OTHER;
		break;
	case 10:
		rate = LS2010_SPEED_2P5M;
		ctrl = LS2010_RGMII_CTRL_OTHER;
		dly = LS2010_RGMII_DLY_OTHER;
		break;
	default:
		return -EINVAL;
	}

	ret = ls2010_regmap_write(p->periph_sys,
				  LS2010_PERIPH_SYS_SOFT_RST_N_CLR,
				  LS2010_RGMII_SOFT_RST_CLEAR);
	if (ret) {
		return ret;
	}

	ret = ls2010_clk_set_rate(&p->clks[LS2010_CLK_TX], rate, "tx");
	if (ret) {
		return ret;
	}

	ret = ls2010_regmap_write(p->periph_sys,
				  LS2010_PERIPH_SYS_ETH_DLY_CTRL, dly);
	if (ret) {
		return ret;
	}

	ret = ls2010_regmap_write(p->periph_sys,
				  LS2010_PERIPH_SYS_ETH0_CTRL, ctrl);
	if (ret) {
		return ret;
	}

	return ls2010_regmap_write(p->periph_sys,
				   LS2010_PERIPH_SYS_SOFT_RST_N,
				   LS2010_RGMII_SOFT_RST_RELEASE);
}

static int ls2010_sgmii_serdes_init(struct ls2010_eth_priv *p)
{
	u32 val;
	int i, ret;

	val = LS2010_CPU1_SYS_ANA_PIPE_APB_GATE |
	      LS2010_CPU1_SYS_PCIE2_PHY_APB_GATE;
	ret = ls2010_regmap_update_bits(p->cpu1_sys,
					LS2010_CPU1_SYS_TOP_SYS_CFG_REG1,
					val, val);
	if (ret) {
		return ret;
	}

	ret = ls2010_regmap_write(p->ana_pipe, LS2010_SERDES_CTL0, 0);
	if (ret) {
		return ret;
	}
	ret = ls2010_regmap_write(p->ana_pipe, LS2010_SERDES_CTL1, 0);
	if (ret) {
		return ret;
	}
	ret = ls2010_regmap_write(p->pcie2_phy, LS2010_SERDES_PLL_DIV,
				  LS2010_SERDES_PLL_DIV_VAL);
	if (ret) {
		return ret;
	}
	ret = ls2010_regmap_write(p->ana_pipe, LS2010_SERDES_CTL0,
				  LS2010_SERDES_CTL0_VAL);
	if (ret) {
		return ret;
	}
	ret = ls2010_regmap_write(p->ana_pipe, LS2010_SERDES_CTL1,
				  LS2010_SERDES_CTL1_VAL);
	if (ret) {
		return ret;
	}
	udelay(10);
	ret = ls2010_regmap_write(p->ana_pipe, LS2010_SERDES_CTL0,
				  LS2010_SERDES_CTL0_VAL |
				  LS2010_SERDES_CTL0_RELEASE);
	if (ret) {
		return ret;
	}
	udelay(2500);

	for (i = 0; i < LS2010_SERDES_PLL_LOCK_TRIES; i++) {
		ret = regmap_read(p->ana_pipe, LS2010_SERDES_STATUS, &val);
		if (ret) {
			return ret;
		}
		if (val & LS2010_SERDES_PLL_LOCK) {
			return 0;
		}
		udelay(1000);
	}

	return -ETIMEDOUT;
}

static int ls2010_sgmii_clock_init(struct ls2010_eth_priv *p)
{
	int ret;

	ret = ls2010_regmap_update_bits(p->cpu0_sys,
					LS2010_CPU0_SYS_CFG_REG1,
					LS2010_CPU0_SYS_SGETH0_AHB_GATE,
					LS2010_CPU0_SYS_SGETH0_AHB_GATE);
	if (ret) {
		return ret;
	}

	ret = ls2010_regmap_update_bits(p->cpu0_sys,
					LS2010_CPU0_SYS_CFG_REG2,
					LS2010_CPU0_SYS_SGETH0_AXI_GATE,
					LS2010_CPU0_SYS_SGETH0_AXI_GATE);
	if (ret) {
		return ret;
	}

	ret = ls2010_regmap_update_bits(p->cpu0_sys,
					LS2010_CPU0_SYS_AHB_TOP_RST,
					LS2010_CPU0_SYS_AHB_TOP_RST_BIT,
					LS2010_CPU0_SYS_AHB_TOP_RST_BIT);
	if (ret) {
		return ret;
	}

	return ls2010_regmap_update_bits(p->cpu0_sys,
					 LS2010_CPU0_SYS_PLL_CPU_TOP_RST,
					 LS2010_CPU0_SYS_PLL_CPU_TOP_RST_BIT,
					 LS2010_CPU0_SYS_PLL_CPU_TOP_RST_BIT);
}


static int ls2010_sgmii_set_speed(struct ls2010_eth_priv *p, int speed)
{
	unsigned long rate;
	int ret;

	switch (speed) {
	case 1000:
		rate = LS2010_SPEED_125M;
		break;
	case 100:
		rate = LS2010_SPEED_25M;
		break;
	case 10:
		rate = LS2010_SPEED_2P5M;
		break;
	default:
		return -EINVAL;
	}

	ret = ls2010_clk_set_rate(&p->clks[LS2010_CLK_TX], rate, "tx");
	if (ret) {
		return ret;
	}

	ret = ls2010_clk_set_rate(&p->clks[LS2010_CLK_RX], rate, "rx");
	if (ret) {
		return ret;
	}

	if (p->has_clk[LS2010_CLK_TX125]) {
		ret = ls2010_clk_set_rate(&p->clks[LS2010_CLK_TX125],
					  LS2010_SPEED_125M, "tx125");
		if (ret) {
			return ret;
		}
	}

	if (p->has_clk[LS2010_CLK_RX125]) {
		ret = ls2010_clk_set_rate(&p->clks[LS2010_CLK_RX125],
					  LS2010_SPEED_125M, "rx125");
		if (ret) {
			return ret;
		}
	}

	return 0;
}

static int ls2010_eth_set_muxes(struct ls2010_eth_priv *p)
{
	int ret;

	if (!p->is_sgmii) {
		ret = ls2010_clk_mux_set_parent(&p->clks[LS2010_CLK_TX],
						"clk_bpll_125m");
		if (ret) {
			return ret;
		}

		ret = ls2010_clk_mux_set_parent(&p->clks[LS2010_CLK_RX],
						"pad_eth0_rmii_rclki_i");
		if (ret) {
			return ret;
		}

		return 0;
	}

	ret = ls2010_clk_mux_set_parent(&p->clks[LS2010_CLK_TX],
					"sgeth0_pipe_clk");
	if (ret) {
		return ret;
	}

	ret = ls2010_clk_mux_set_parent(&p->clks[LS2010_CLK_RX],
					"sgeth0_rx_clk");
	if (ret) {
		return ret;
	}

	if (p->has_clk[LS2010_CLK_TX125]) {
		ret = ls2010_clk_mux_set_parent(&p->clks[LS2010_CLK_TX125],
						"sgeth0_pipe_clk");
		if (ret) {
			return ret;
		}
	}

	if (p->has_clk[LS2010_CLK_RX125]) {
		ret = ls2010_clk_mux_set_parent(&p->clks[LS2010_CLK_RX125],
						"sgeth0_rx_clk");
		if (ret) {
			return ret;
		}
	}

	return 0;
}

static int ls2010_eth_disable_clks(struct ls2010_eth_priv *p)
{
	int i, ret, err = 0;

	for (i = LS2010_CLK_COUNT - 1; i >= 0; i--) {
		if (!p->has_clk[i] || !p->clk_on[i]) {
			continue;
		}
		ret = clk_disable(&p->clks[i]);
		if (ret && ret != -ENOSYS) {
			pr_err("ls2010: clock disable %d failed: %d\n", i, ret);
			if (!err) {
				err = ret;
			}
		} else {
			p->clk_on[i] = false;
		}
	}

	return err;
}

static int ls2010_eth_enable_clks(struct ls2010_eth_priv *p)
{
	int i, j, ret, err;

	for (i = 0; i < LS2010_CLK_COUNT; i++) {
		if (!p->has_clk[i]) {
			continue;
		}
		ret = clk_enable(&p->clks[i]);
		if (ret) {
			for (j = i - 1; j >= 0; j--) {
				if (!p->has_clk[j] || !p->clk_on[j]) {
					continue;
				}
				err = clk_disable(&p->clks[j]);
				if (err && err != -ENOSYS) {
					pr_err("ls2010: clock disable %d failed: %d\n",
					       j, err);
				} else {
					p->clk_on[j] = false;
				}
			}
			return ret;
		}
		p->clk_on[i] = true;
	}

	return 0;
}

static void ls2010_eth_release_clks(struct ls2010_eth_priv *p)
{
	int i, ret;

	for (i = 0; i < LS2010_CLK_COUNT; i++) {
		if (!p->has_clk[i]) {
			continue;
		}
		if (p->clk_on[i]) {
			ret = clk_release_all(&p->clks[i], 1);
			if (ret && ret != -ENOSYS) {
				pr_err("ls2010: clock release %d failed: %d\n",
				       i, ret);
			}
			p->clk_on[i] = false;
		}
		p->has_clk[i] = false;
	}
}

static void ls2010_eth_pinctrl_idle(struct udevice *dev)
{
	int ret;

	ret = pinctrl_select_state(dev, "idle");
	if (ret && ret != -ENODEV && ret != -ENOENT) {
		dev_dbg(dev, "ls2010: pinctrl idle state failed: %d\n", ret);
	}
}

static int eqos_probe_resources_ls2010(struct udevice *dev)
{
	struct eqos_priv *eqos = dev_get_priv(dev);
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct ls2010_eth_priv *p;
	int i, ret;
	bool optional, required;

	ret = eqos_get_base_addr_dt(dev);
	if (ret) {
		pr_err("eqos_get_base_addr_dt() failed: %d\n", ret);
		return ret;
	}

	eqos->tx_fifo_sz = LS2010_FIFO_SZ;
	eqos->rx_fifo_sz = LS2010_FIFO_SZ;

	p = calloc(1, sizeof(*p));
	if (!p) {
		return -ENOMEM;
	}
	pdata->priv_pdata = p;
	p->is_sgmii = dev_read_phy_mode(dev) == PHY_INTERFACE_MODE_SGMII;

	ret = pinctrl_select_state(dev, "default");
	if (ret) {
		pr_err("ls2010: pinctrl default state failed: %d\n", ret);
		goto err_free;
	}

	if (p->is_sgmii) {
		p->cpu1_sys = syscon_regmap_lookup_by_phandle(dev,
							      "linkedsemi,cpu1-sys");
		if (IS_ERR(p->cpu1_sys)) {
			pr_err("ls2010: cpu1 syscon missing\n");
			ret = PTR_ERR(p->cpu1_sys);
			goto err_free;
		}

		p->cpu0_sys = syscon_regmap_lookup_by_phandle(dev,
							      "linkedsemi,cpu0-sys");
		if (IS_ERR(p->cpu0_sys)) {
			pr_err("ls2010: cpu0 syscon missing\n");
			ret = PTR_ERR(p->cpu0_sys);
			goto err_free;
		}

		p->ana_pipe = syscon_regmap_lookup_by_phandle(dev,
							      "linkedsemi,ana-sys");
		if (IS_ERR(p->ana_pipe)) {
			pr_err("ls2010: ana syscon missing\n");
			ret = PTR_ERR(p->ana_pipe);
			goto err_free;
		}

		p->pcie2_phy = syscon_regmap_lookup_by_phandle(dev,
							       "linkedsemi,pcie2-phy-sys");
		if (IS_ERR(p->pcie2_phy)) {
			pr_err("ls2010: pcie2 phy syscon missing\n");
			ret = PTR_ERR(p->pcie2_phy);
			goto err_free;
		}
	} else {
		p->periph_sys = syscon_regmap_lookup_by_phandle(dev,
								"linkedsemi,periph-sys");
		if (IS_ERR(p->periph_sys)) {
			pr_err("ls2010: periph syscon missing\n");
			ret = PTR_ERR(p->periph_sys);
			goto err_free;
		}

		p->cpu1_sys = syscon_regmap_lookup_by_phandle(dev,
							      "linkedsemi,cpu1-sys");
		if (IS_ERR(p->cpu1_sys)) {
			pr_err("ls2010: cpu1 syscon missing\n");
			ret = PTR_ERR(p->cpu1_sys);
			goto err_free;
		}
	}

	for (i = 0; i < LS2010_CLK_COUNT; i++) {
		optional = false;
		required = true;
		switch (i) {
		case LS2010_CLK_RMII:
			if (p->is_sgmii) {
				continue;
			}
			optional = true;
			required = false;
			break;
		case LS2010_CLK_TX125:
		case LS2010_CLK_RX125:
			if (!p->is_sgmii) {
				continue;
			}
			break;
		default:
			break;
		}
		ret = ls2010_eth_get_clk(dev, ls2010_clk_names[i],
					 &p->clks[i], optional);
		if (ret) {
			if (required) {
				goto err_free;
			}
			continue;
		}
		p->has_clk[i] = true;
	}

	for (i = 0; i < LS2010_RST_COUNT; i++) {
		optional = false;
		required = true;
		switch (i) {
		case LS2010_RST_RMII:
			if (p->is_sgmii) {
				continue;
			}
			optional = true;
			required = false;
			break;
		case LS2010_RST_TX125:
		case LS2010_RST_RX125:
			if (!p->is_sgmii) {
				continue;
			}
			optional = true;
			required = false;
			break;
		default:
			break;
		}
		ret = ls2010_eth_get_reset(dev, ls2010_rst_names[i],
					   &p->rsts[i], optional);
		if (ret) {
			if (required) {
				goto err_free;
			}
			continue;
		}
		p->has_rst[i] = true;
	}

	return 0;

err_free:
	ls2010_eth_pinctrl_idle(dev);
	ls2010_eth_release_clks(p);
	ls2010_eth_free_resets(p);
	pdata->priv_pdata = NULL;
	free(p);
	return ret;
}

static int eqos_remove_resources_ls2010(struct udevice *dev)
{
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct ls2010_eth_priv *p = pdata ? pdata->priv_pdata : NULL;
	int ret, err;

	if (!p) {
		return 0;
	}

	ret = ls2010_eth_assert_resets(p);
	if (ret) {
		pr_err("ls2010: reset assert failed: %d\n", ret);
		err = ret;
	} else {
		err = 0;
	}
	ls2010_eth_release_clks(p);
	ls2010_eth_pinctrl_idle(dev);
	ls2010_eth_free_resets(p);
	pdata->priv_pdata = NULL;
	free(p);
	return err;
}

static int eqos_start_clks_ls2010(struct udevice *dev)
{
	struct ls2010_eth_priv *p = ls2010_eth_get_priv(dev);
	int ret;

	if (!p) {
		return -ENODEV;
	}

	ret = ls2010_eth_enable_clks(p);
	if (ret) {
		pr_err("ls2010: clock enable failed: %d\n", ret);
		return ret;
	}

	ret = ls2010_eth_set_muxes(p);
	if (ret) {
		pr_err("ls2010: clock mux setup failed: %d\n", ret);
		goto err_disable_clks;
	}

	if (p->is_sgmii) {
		ret = ls2010_sgmii_serdes_init(p);
		if (ret) {
			pr_err("ls2010: serdes init failed: %d\n", ret);
			goto err_disable_clks;
		}

		ret = ls2010_sgmii_clock_init(p);
		if (ret) {
			goto err_disable_clks;
		}

		ret = ls2010_sgmii_set_speed(p, 1000);
	} else {
		ret = ls2010_rgmii_hw_init(p);
		if (!ret) {
			ret = ls2010_rgmii_set_speed(p, 1000);
		}
	}
	if (ret) {
		goto err_disable_clks;
	}

	return 0;

err_disable_clks:
	ls2010_eth_disable_clks(p);
	return ret;
}

static int eqos_stop_clks_ls2010(struct udevice *dev)
{
	struct ls2010_eth_priv *p = ls2010_eth_get_priv(dev);

	if (!p) {
		return -ENODEV;
	}

	return ls2010_eth_disable_clks(p);
}

static int eqos_start_resets_ls2010(struct udevice *dev)
{
	struct ls2010_eth_priv *p = ls2010_eth_get_priv(dev);

	if (!p) {
		return -ENODEV;
	}

	return ls2010_eth_deassert_resets(p);
}

static int eqos_stop_resets_ls2010(struct udevice *dev)
{
	struct ls2010_eth_priv *p = ls2010_eth_get_priv(dev);

	if (!p) {
		return -ENODEV;
	}

	return ls2010_eth_assert_resets(p);
}

static int ls2010_sgmii_pcs_start(struct udevice *dev)
{
	struct eqos_priv *eqos = dev_get_priv(dev);
	u8 __iomem *mac = (u8 __iomem *)eqos->mac_regs;
	int ret;

	writel(LS2010_MAC_PCS_AN_START, mac + LS2010_MAC_PCS_AN_CTRL);

	ret = wait_for_bit_le32(mac + LS2010_MAC_PCS_AN_STATUS,
				LS2010_MAC_PCS_AN_DONE, true,
				LS2010_PCS_AN_TIMEOUT_MS, false);
	if (ret < 0) {
		pr_err("ls2010: sgmii PCS autoneg timeout: %d\n", ret);
		return ret;
	}

	ret = wait_for_bit_le32(mac + LS2010_MAC_PHYIF_STATUS,
				LS2010_MAC_PHYIF_LINK_UP, true,
				LS2010_PCS_AN_TIMEOUT_MS, false);
	if (ret < 0) {
		pr_err("ls2010: sgmii PCS link timeout: %d\n", ret);
	}

	return ret;
}

static int eqos_set_tx_clk_speed_ls2010(struct udevice *dev)
{
	struct eqos_priv *eqos = dev_get_priv(dev);
	struct ls2010_eth_priv *p = ls2010_eth_get_priv(dev);
	int speed, ret;

	if (!p) {
		return -ENODEV;
	}

	speed = eqos->phy ? eqos->phy->speed : 1000;

	if (p->is_sgmii) {
		ret = ls2010_sgmii_set_speed(p, speed);
		if (ret) {
			return ret;
		}
		ret = ls2010_sgmii_pcs_start(dev);
		if (ret) {
			ls2010_eth_disable_clks(p);
			ls2010_eth_assert_resets(p);
		}
		return ret;
	}

	return ls2010_rgmii_set_speed(p, speed);
}

static struct eqos_ops eqos_ls2010_ops = {
	.eqos_inval_desc = eqos_inval_desc_generic,
	.eqos_flush_desc = eqos_flush_desc_generic,
	.eqos_inval_buffer = eqos_inval_buffer_generic,
	.eqos_flush_buffer = eqos_flush_buffer_generic,
	.eqos_probe_resources = eqos_probe_resources_ls2010,
	.eqos_remove_resources = eqos_remove_resources_ls2010,
	.eqos_start_resets = eqos_start_resets_ls2010,
	.eqos_stop_resets = eqos_stop_resets_ls2010,
	.eqos_start_clks = eqos_start_clks_ls2010,
	.eqos_stop_clks = eqos_stop_clks_ls2010,
	.eqos_calibrate_pads = eqos_null_ops,
	.eqos_disable_calibration = eqos_null_ops,
	.eqos_set_tx_clk_speed = eqos_set_tx_clk_speed_ls2010,
	.eqos_get_enetaddr = eqos_null_ops,
	.eqos_get_tick_clk_rate = NULL,
};

#define LS2010_EQOS_CONFIG_COMMON \
	.reg_access_always_ok = true, \
	.mdio_wait = 100, \
	.swr_wait = 50, \
	.config_mac = EQOS_MAC_RXQ_CTRL0_RXQ0EN_ENABLED_DCB, \
	.axi_bus_width = EQOS_AXI_WIDTH_64, \
	.interface = dev_read_phy_mode, \
	.ops = &eqos_ls2010_ops

static const struct eqos_config eqos_ls2010_rgmii_config = {
	LS2010_EQOS_CONFIG_COMMON,
	.config_mac_mdio = LS2010_MDIO_CR_200MHZ,
};

static const struct eqos_config eqos_ls2010_sgmii_config = {
	LS2010_EQOS_CONFIG_COMMON,
	.config_mac_mdio = EQOS_MAC_MDIO_ADDRESS_CR_150_250,
};

void *eqos_get_driver_data(struct udevice *dev)
{
	if (device_is_compatible(dev, "linkedsemi,ls2010-dwmac-sgmii")) {
		return (void *)&eqos_ls2010_sgmii_config;
	}

	if (device_is_compatible(dev, "linkedsemi,ls2010-dwmac-rgmii")) {
		return (void *)&eqos_ls2010_rgmii_config;
	}

	return NULL;
}

static int ls2010_dwmac_bind(struct udevice *dev)
{
	struct driver *drv;
	struct udevice *child;
	int ret;

	drv = lists_driver_lookup_name("eth_eqos");
	if (!drv) {
		dev_err(dev, "eth_eqos driver not found\n");
		return -ENOENT;
	}

	ret = device_bind(dev, drv, dev->name, NULL, dev_ofnode(dev), &child);
	if (ret) {
		return ret;
	}

	return 0;
}

static const struct udevice_id ls2010_dwmac_ids[] = {
	{ .compatible = "linkedsemi,ls2010-dwmac-rgmii" },
	{ .compatible = "linkedsemi,ls2010-dwmac-sgmii" },
	{ }
};

U_BOOT_DRIVER(ls2010_dwmac) = {
	.name = "ls2010_dwmac",
	.id = UCLASS_NOP,
	.of_match = ls2010_dwmac_ids,
	.bind = ls2010_dwmac_bind,
};
