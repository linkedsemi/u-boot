// SPDX-License-Identifier: GPL-2.0+

#include <dm.h>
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

#define LS2010_SERDES_ANA_PIPE_BASE		0xa0000000UL
#define LS2010_SERDES_PCIE2_PHY_BASE		0xa0006000UL
#define LS2010_SYSC_AWO_BASE			0xa0003000UL
#define LS2010_SYS_AWO_GPJTAGMS_O		0xe8
#define LS2010_SYS_AWO_GPJTAGMS_OE		0x10c
#define LS2010_SYS_AWO_GPJTAGMS_ODE		0x19c
#define LS2010_SYS_AWO_GPEYZ_AE			0x514
#define LS2010_SYS_AWO_PHY_ENABLE		BIT(9)
#define LS2010_SYS_AWO_PHY_ENABLE_AE		BIT(20)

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

#define LS2010_MAC_DMA_SYSBUS_MODE		0x1004
#define LS2010_MAC_MTL_RXQ_DMA_MAP0		0x0c30
#define LS2010_MAC_DMA_SYSBUS_MODE_VAL		0x0103080e
#define LS2010_MAC_MTL_RXQ_DMA_MAP0_VAL		0x03020100
#define LS2010_MDIO_CR_200MHZ			6
#define LS2010_FIFO_SZ				4096
#define LS2010_PCS_AN_TIMEOUT_MS		1500

#define LS2010_RGMII_CTRL_1000			0x1801c220
#define LS2010_RGMII_CTRL_OTHER			0x1801c226
#define LS2010_RGMII_DLY_1000			0x100e
#define LS2010_RGMII_DLY_OTHER			0x3b
#define LS2010_RGMII_RX_SRC_PAD			BIT(2)
#define LS2010_RGMII_SOFT_RST_CLEAR		0x5
#define LS2010_RGMII_SOFT_RST_RELEASE		0x3f

#define LS2010_SPEED_125M			125000000UL
#define LS2010_SPEED_25M			25000000UL
#define LS2010_SPEED_2P5M			2500000UL

#define LS2010_ETH_MAX				2

struct ls2010_eth_priv {
	struct udevice *dev;
	bool is_sgmii;
	bool has_rmii;
	bool has_tx125;
	bool has_rx125;
	bool has_rmii_rst;
	bool has_tx125_rst;
	bool has_rx125_rst;
	u8 __iomem *mac;
	struct regmap *periph_sys;
	struct regmap *cpu0_sys;
	struct regmap *cpu1_sys;
	void __iomem *ana_pipe;
	void __iomem *pcie2_phy;
	void __iomem *sysc_awo;
	struct clk clk_tx;
	struct clk clk_rx;
	struct clk clk_tx125;
	struct clk clk_rx125;
	struct clk clk_rmii;
	struct clk clk_ahb;
	struct clk clk_axi;
	struct reset_ctl rst_tx;
	struct reset_ctl rst_rx;
	struct reset_ctl rst_tx125;
	struct reset_ctl rst_rx125;
	struct reset_ctl rst_rmii;
};

static struct ls2010_eth_priv ls2010_eth_states[LS2010_ETH_MAX];

static struct ls2010_eth_priv *ls2010_eth_get_priv(struct udevice *dev)
{
	struct ls2010_eth_priv *empty = NULL;
	int i;

	for (i = 0; i < LS2010_ETH_MAX; i++) {
		if (ls2010_eth_states[i].dev == dev)
			return &ls2010_eth_states[i];
		if (!ls2010_eth_states[i].dev && !empty)
			empty = &ls2010_eth_states[i];
	}

	if (empty) {
		empty->dev = dev;
		return empty;
	}

	return NULL;
}

static int ls2010_regmap_write(struct regmap *map, uint offset, uint value)
{
	int ret;

	ret = regmap_write(map, offset, value);
	if (ret)
		pr_err("ls2010: regmap write 0x%x failed: %d\n", offset, ret);

	return ret;
}

static int ls2010_regmap_update_bits(struct regmap *map, uint offset,
				     uint mask, uint value)
{
	int ret;

	ret = regmap_update_bits(map, offset, mask, value);
	if (ret)
		pr_err("ls2010: regmap update 0x%x failed: %d\n",
		       offset, ret);

	return ret;
}

static int ls2010_eth_get_clk(struct udevice *dev, const char *name,
			      struct clk *clk, bool optional)
{
	int ret;

	ret = clk_get_by_name(dev, name, clk);
	if (ret) {
		if (optional)
			pr_debug("ls2010: optional clock %s not found: %d\n",
				 name, ret);
		else
			pr_err("ls2010: clock %s not found: %d\n", name, ret);
	}

	return ret;
}

static int ls2010_eth_get_reset(struct udevice *dev, const char *name,
				struct reset_ctl *rst, bool optional)
{
	int ret;

	ret = reset_get_by_name(dev, name, rst);
	if (ret) {
		if (optional)
			pr_debug("ls2010: optional reset %s not found: %d\n",
				 name, ret);
		else
			pr_err("ls2010: reset %s not found: %d\n", name, ret);
	}

	return ret;
}

static int ls2010_eth_deassert_resets(struct ls2010_eth_priv *p)
{
	int ret;

	ret = reset_deassert(&p->rst_tx);
	if (ret)
		return ret;

	ret = reset_deassert(&p->rst_rx);
	if (ret)
		return ret;

	if (p->has_rmii_rst) {
		ret = reset_deassert(&p->rst_rmii);
		if (ret)
			return ret;
	}

	if (p->has_tx125_rst) {
		ret = reset_deassert(&p->rst_tx125);
		if (ret)
			return ret;
	}

	if (p->has_rx125_rst) {
		ret = reset_deassert(&p->rst_rx125);
		if (ret)
			return ret;
	}

	return 0;
}

static int ls2010_rgmii_hw_init(struct ls2010_eth_priv *p)
{
	int ret;

	ret = ls2010_regmap_update_bits(p->periph_sys,
					LS2010_PERIPH_SYS_CRG_AXI_TOP_RST,
					BIT(LS2010_PERIPH_SYS_ETH0_AXI_TOP_BIT),
					BIT(LS2010_PERIPH_SYS_ETH0_AXI_TOP_BIT));
	if (ret)
		return ret;

	ret = ls2010_regmap_update_bits(p->periph_sys,
					LS2010_PERIPH_SYS_CRG_AHB_TOP_RST,
					BIT(LS2010_PERIPH_SYS_ETH0_AHB_TOP_BIT),
					BIT(LS2010_PERIPH_SYS_ETH0_AHB_TOP_BIT));
	if (ret)
		return ret;

	ret = ls2010_regmap_update_bits(p->cpu1_sys,
					LS2010_CPU1_SYS_PERIPH_SYS_CFG_REG1,
					LS2010_CPU1_SYS_ETH0_AXI_GATE,
					LS2010_CPU1_SYS_ETH0_AXI_GATE);
	if (ret)
		return ret;

	ret = ls2010_regmap_update_bits(p->cpu1_sys,
					LS2010_CPU1_SYS_PERIPH_SYS_CFG_REG4,
					LS2010_CPU1_SYS_ETH0_AHB_GATE,
					LS2010_CPU1_SYS_ETH0_AHB_GATE);
	if (ret)
		return ret;

	ret = ls2010_regmap_update_bits(p->cpu1_sys,
					LS2010_CPU1_SYS_DDR_SYS_CFG_REG2,
					LS2010_CPU1_SYS_DDR_AXI_DMC_GATE |
					LS2010_CPU1_SYS_DDR_AXI_SRAM_GATE,
					LS2010_CPU1_SYS_DDR_AXI_DMC_GATE |
					LS2010_CPU1_SYS_DDR_AXI_SRAM_GATE);
	if (ret)
		return ret;

	ret = ls2010_regmap_write(p->periph_sys,
				  LS2010_PERIPH_SYS_CLK_ETH0_RX_SW,
				  LS2010_RGMII_RX_SRC_PAD);
	if (ret)
		return ret;

	ret = ls2010_regmap_write(p->periph_sys,
				  LS2010_PERIPH_SYS_CLK_ETH0_RX_DIV, 0);
	if (ret)
		return ret;

	return ls2010_regmap_write(p->periph_sys,
				   LS2010_PERIPH_SYS_CLK_ETH0_RMII_CG, 1);
}

static int ls2010_clk_set_rate(struct clk *clk, unsigned long rate,
			       const char *name);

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
	if (ret)
		return ret;

	ret = ls2010_clk_set_rate(&p->clk_tx, rate, "tx");
	if (ret)
		return ret;

	ret = ls2010_regmap_write(p->periph_sys,
				  LS2010_PERIPH_SYS_ETH_DLY_CTRL, dly);
	if (ret)
		return ret;

	ret = ls2010_regmap_write(p->periph_sys,
				  LS2010_PERIPH_SYS_ETH0_CTRL, ctrl);
	if (ret)
		return ret;

	return ls2010_regmap_write(p->periph_sys,
				   LS2010_PERIPH_SYS_SOFT_RST_N,
				   LS2010_RGMII_SOFT_RST_RELEASE);
}

static int ls2010_sgmii_phy_release(struct ls2010_eth_priv *p)
{
	u32 val;

	val = readl(p->sysc_awo + LS2010_SYS_AWO_GPEYZ_AE);
	writel(val & ~LS2010_SYS_AWO_PHY_ENABLE_AE,
	       p->sysc_awo + LS2010_SYS_AWO_GPEYZ_AE);

	val = readl(p->sysc_awo + LS2010_SYS_AWO_GPJTAGMS_ODE);
	writel(val & ~LS2010_SYS_AWO_PHY_ENABLE,
	       p->sysc_awo + LS2010_SYS_AWO_GPJTAGMS_ODE);

	val = readl(p->sysc_awo + LS2010_SYS_AWO_GPJTAGMS_O);
	writel(val | LS2010_SYS_AWO_PHY_ENABLE,
	       p->sysc_awo + LS2010_SYS_AWO_GPJTAGMS_O);

	val = readl(p->sysc_awo + LS2010_SYS_AWO_GPJTAGMS_OE);
	writel(val | LS2010_SYS_AWO_PHY_ENABLE,
	       p->sysc_awo + LS2010_SYS_AWO_GPJTAGMS_OE);

	mdelay(100);

	return 0;
}

static int ls2010_sgmii_serdes_init(struct ls2010_eth_priv *p)
{
	u32 val;
	int ret;

	val = LS2010_CPU1_SYS_ANA_PIPE_APB_GATE |
	      LS2010_CPU1_SYS_PCIE2_PHY_APB_GATE;
	ret = ls2010_regmap_update_bits(p->cpu1_sys,
					LS2010_CPU1_SYS_TOP_SYS_CFG_REG1,
					val, val);
	if (ret)
		return ret;

	writel(0, p->ana_pipe + LS2010_SERDES_CTL0);
	writel(0, p->ana_pipe + LS2010_SERDES_CTL1);
	writel(LS2010_SERDES_PLL_DIV_VAL,
	       p->pcie2_phy + LS2010_SERDES_PLL_DIV);
	writel(LS2010_SERDES_CTL0_VAL, p->ana_pipe + LS2010_SERDES_CTL0);
	writel(LS2010_SERDES_CTL1_VAL, p->ana_pipe + LS2010_SERDES_CTL1);
	udelay(10);
	writel(LS2010_SERDES_CTL0_VAL | LS2010_SERDES_CTL0_RELEASE,
	       p->ana_pipe + LS2010_SERDES_CTL0);
	udelay(2500);

	return wait_for_bit_le32(p->ana_pipe + LS2010_SERDES_STATUS,
				 LS2010_SERDES_PLL_LOCK, true, 20, false);
}

static int ls2010_sgmii_clock_init(struct ls2010_eth_priv *p)
{
	int ret;

	ret = ls2010_regmap_update_bits(p->cpu0_sys,
					LS2010_CPU0_SYS_CFG_REG1,
					LS2010_CPU0_SYS_SGETH0_AHB_GATE,
					LS2010_CPU0_SYS_SGETH0_AHB_GATE);
	if (ret)
		return ret;

	ret = ls2010_regmap_update_bits(p->cpu0_sys,
					LS2010_CPU0_SYS_CFG_REG2,
					LS2010_CPU0_SYS_SGETH0_AXI_GATE,
					LS2010_CPU0_SYS_SGETH0_AXI_GATE);
	if (ret)
		return ret;

	ret = ls2010_regmap_update_bits(p->cpu0_sys,
					LS2010_CPU0_SYS_AHB_TOP_RST,
					LS2010_CPU0_SYS_AHB_TOP_RST_BIT,
					LS2010_CPU0_SYS_AHB_TOP_RST_BIT);
	if (ret)
		return ret;

	return ls2010_regmap_update_bits(p->cpu0_sys,
					 LS2010_CPU0_SYS_PLL_CPU_TOP_RST,
					 LS2010_CPU0_SYS_PLL_CPU_TOP_RST_BIT,
					 LS2010_CPU0_SYS_PLL_CPU_TOP_RST_BIT);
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

	ret = ls2010_clk_set_rate(&p->clk_tx, rate, "tx");
	if (ret)
		return ret;

	ret = ls2010_clk_set_rate(&p->clk_rx, rate, "rx");
	if (ret)
		return ret;

	if (p->has_tx125) {
		ret = ls2010_clk_set_rate(&p->clk_tx125, LS2010_SPEED_125M,
					  "tx125");
		if (ret)
			return ret;
	}

	if (p->has_rx125) {
		ret = ls2010_clk_set_rate(&p->clk_rx125, LS2010_SPEED_125M,
					  "rx125");
		if (ret)
			return ret;
	}

	return 0;
}

static int ls2010_eth_set_muxes(struct ls2010_eth_priv *p)
{
	int ret;

	if (!p->is_sgmii) {
		ret = ls2010_clk_mux_set_parent(&p->clk_tx, "clk_bpll_125m");
		if (ret)
			return ret;

		ret = ls2010_clk_mux_set_parent(&p->clk_rx,
						"pad_eth0_rmii_rclki_i");
		if (ret)
			return ret;

		return 0;
	}

	ret = ls2010_clk_mux_set_parent(&p->clk_tx, "sgeth0_pipe_clk");
	if (ret)
		return ret;

	ret = ls2010_clk_mux_set_parent(&p->clk_rx, "sgeth0_rx_clk");
	if (ret)
		return ret;

	if (p->has_tx125) {
		ret = ls2010_clk_mux_set_parent(&p->clk_tx125,
						"sgeth0_pipe_clk");
		if (ret)
			return ret;
	}

	if (p->has_rx125)
		ret = ls2010_clk_mux_set_parent(&p->clk_rx125,
						"sgeth0_rx_clk");

	return ret;
}

static int ls2010_eth_enable_clks(struct ls2010_eth_priv *p)
{
	int ret;

	ret = clk_enable(&p->clk_ahb);
	if (ret)
		return ret;

	ret = clk_enable(&p->clk_axi);
	if (ret)
		return ret;

	ret = clk_enable(&p->clk_tx);
	if (ret)
		return ret;

	ret = clk_enable(&p->clk_rx);
	if (ret)
		return ret;

	if (p->has_rmii) {
		ret = clk_enable(&p->clk_rmii);
		if (ret)
			return ret;
	}

	if (p->has_tx125) {
		ret = clk_enable(&p->clk_tx125);
		if (ret)
			return ret;
	}

	if (p->has_rx125) {
		ret = clk_enable(&p->clk_rx125);
		if (ret)
			return ret;
	}

	return 0;
}

static int eqos_probe_resources_ls2010(struct udevice *dev)
{
	struct eqos_priv *eqos = dev_get_priv(dev);
	struct ls2010_eth_priv *p;
	int ret;

	ret = eqos_get_base_addr_dt(dev);
	if (ret) {
		pr_err("eqos_get_base_addr_dt() failed: %d\n", ret);
		return ret;
	}

	eqos->tx_fifo_sz = LS2010_FIFO_SZ;
	eqos->rx_fifo_sz = LS2010_FIFO_SZ;

	p = ls2010_eth_get_priv(dev);
	if (!p) {
		pr_err("ls2010: no ethernet state slot\n");
		return -ENOMEM;
	}

	p->mac = (u8 __iomem *)eqos->mac_regs;
	p->is_sgmii = dev_read_phy_mode(dev) == PHY_INTERFACE_MODE_SGMII;
	p->has_rmii = false;
	p->has_tx125 = false;
	p->has_rx125 = false;
	p->has_rmii_rst = false;
	p->has_tx125_rst = false;
	p->has_rx125_rst = false;

	ret = pinctrl_select_state(dev, "default");
	if (ret) {
		pr_err("ls2010: pinctrl default state failed: %d\n", ret);
		return ret;
	}

	if (p->is_sgmii) {
		p->cpu1_sys = syscon_regmap_lookup_by_phandle(dev,
							      "linkedsemi,cpu1-sys");
		if (IS_ERR(p->cpu1_sys)) {
			pr_err("ls2010: cpu1 syscon missing\n");
			return PTR_ERR(p->cpu1_sys);
		}

		p->cpu0_sys = syscon_regmap_lookup_by_phandle(dev,
							      "linkedsemi,cpu0-sys");
		if (IS_ERR(p->cpu0_sys)) {
			pr_err("ls2010: cpu0 syscon missing\n");
			return PTR_ERR(p->cpu0_sys);
		}

		p->ana_pipe = map_physmem(LS2010_SERDES_ANA_PIPE_BASE,
					  0x1000, MAP_NOCACHE);
		p->pcie2_phy = map_physmem(LS2010_SERDES_PCIE2_PHY_BASE,
					   0x1000, MAP_NOCACHE);
		p->sysc_awo = map_physmem(LS2010_SYSC_AWO_BASE,
					  0x1000, MAP_NOCACHE);
		if (!p->ana_pipe || !p->pcie2_phy || !p->sysc_awo) {
			pr_err("ls2010: sgeth soc windows map failed\n");
			return -ENOMEM;
		}
	} else {
		p->periph_sys = syscon_regmap_lookup_by_phandle(dev,
								"linkedsemi,periph-sys");
		if (IS_ERR(p->periph_sys)) {
			pr_err("ls2010: periph syscon missing\n");
			return PTR_ERR(p->periph_sys);
		}

		p->cpu1_sys = syscon_regmap_lookup_by_phandle(dev,
							      "linkedsemi,cpu1-sys");
		if (IS_ERR(p->cpu1_sys)) {
			pr_err("ls2010: cpu1 syscon missing\n");
			return PTR_ERR(p->cpu1_sys);
		}
	}

	ret = ls2010_eth_get_clk(dev, "stmmaceth", &p->clk_axi, false);
	if (ret)
		return ret;

	ret = ls2010_eth_get_clk(dev, "pclk", &p->clk_ahb, false);
	if (ret)
		return ret;

	ret = ls2010_eth_get_clk(dev, "tx", &p->clk_tx, false);
	if (ret)
		return ret;

	ret = ls2010_eth_get_clk(dev, "rx", &p->clk_rx, false);
	if (ret)
		return ret;

	if (p->is_sgmii) {
		ret = ls2010_eth_get_clk(dev, "tx125", &p->clk_tx125,
					 false);
		if (ret)
			return ret;
		p->has_tx125 = true;

		ret = ls2010_eth_get_clk(dev, "rx125", &p->clk_rx125,
					 false);
		if (ret)
			return ret;
		p->has_rx125 = true;
	} else {
		ret = ls2010_eth_get_clk(dev, "rmii", &p->clk_rmii, true);
		if (!ret)
			p->has_rmii = true;
	}

	ret = ls2010_eth_get_reset(dev, "tx", &p->rst_tx, false);
	if (ret)
		return ret;

	ret = ls2010_eth_get_reset(dev, "rx", &p->rst_rx, false);
	if (ret)
		return ret;

	if (p->is_sgmii) {
		ret = ls2010_eth_get_reset(dev, "tx125", &p->rst_tx125,
					   true);
		if (!ret)
			p->has_tx125_rst = true;

		ret = ls2010_eth_get_reset(dev, "rx125", &p->rst_rx125,
					   true);
		if (!ret)
			p->has_rx125_rst = true;
	} else {
		ret = ls2010_eth_get_reset(dev, "rmii", &p->rst_rmii, true);
		if (!ret)
			p->has_rmii_rst = true;
	}

	return 0;
}

static int eqos_start_clks_ls2010(struct udevice *dev)
{
	struct ls2010_eth_priv *p = ls2010_eth_get_priv(dev);
	int ret;

	if (!p)
		return -ENODEV;

	ret = ls2010_eth_deassert_resets(p);
	if (ret) {
		pr_err("ls2010: reset deassert failed: %d\n", ret);
		return ret;
	}

	ret = ls2010_eth_enable_clks(p);
	if (ret) {
		pr_err("ls2010: clock enable failed: %d\n", ret);
		return ret;
	}

	ret = ls2010_eth_set_muxes(p);
	if (ret) {
		pr_err("ls2010: clock mux setup failed: %d\n", ret);
		return ret;
	}

	if (p->is_sgmii) {
		ret = ls2010_sgmii_phy_release(p);
		if (ret)
			return ret;

		ret = ls2010_sgmii_serdes_init(p);
		if (ret) {
			pr_err("ls2010: serdes init failed: %d\n", ret);
			return ret;
		}

		ret = ls2010_sgmii_clock_init(p);
		if (ret)
			return ret;

		return ls2010_sgmii_set_speed(p, 1000);
	}

	ret = ls2010_rgmii_hw_init(p);
	if (ret)
		return ret;

	return ls2010_rgmii_set_speed(p, 1000);
}

static int eqos_stop_clks_ls2010(struct udevice *dev)
{
	return 0;
}

static int eqos_start_resets_ls2010(struct udevice *dev)
{
	struct ls2010_eth_priv *p = ls2010_eth_get_priv(dev);

	if (!p)
		return -ENODEV;

	return ls2010_eth_deassert_resets(p);
}

static int eqos_stop_resets_ls2010(struct udevice *dev)
{
	return 0;
}

static int eqos_start_pcs_ls2010(struct udevice *dev)
{
	struct eqos_priv *eqos = dev_get_priv(dev);
	u8 __iomem *mac = (u8 __iomem *)eqos->mac_regs;
	int ret;

	writel(LS2010_MAC_DMA_SYSBUS_MODE_VAL,
	       mac + LS2010_MAC_DMA_SYSBUS_MODE);
	writel(LS2010_MAC_MTL_RXQ_DMA_MAP0_VAL,
	       mac + LS2010_MAC_MTL_RXQ_DMA_MAP0);
	if (dev_read_phy_mode(dev) != PHY_INTERFACE_MODE_SGMII)
		return 0;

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
	if (ret < 0)
		pr_err("ls2010: sgmii PCS link timeout: %d\n", ret);

	return ret;
}

static int eqos_set_tx_clk_speed_ls2010(struct udevice *dev)
{
	struct eqos_priv *eqos = dev_get_priv(dev);
	struct ls2010_eth_priv *p = ls2010_eth_get_priv(dev);
	int speed;

	if (!p)
		return -ENODEV;

	speed = eqos->phy ? eqos->phy->speed : 1000;

	if (p->is_sgmii)
		return ls2010_sgmii_set_speed(p, speed);

	return ls2010_rgmii_set_speed(p, speed);
}

static struct eqos_ops eqos_ls2010_ops = {
	.eqos_inval_desc = eqos_inval_desc_generic,
	.eqos_flush_desc = eqos_flush_desc_generic,
	.eqos_inval_buffer = eqos_inval_buffer_generic,
	.eqos_flush_buffer = eqos_flush_buffer_generic,
	.eqos_probe_resources = eqos_probe_resources_ls2010,
	.eqos_remove_resources = eqos_null_ops,
	.eqos_start_resets = eqos_start_resets_ls2010,
	.eqos_stop_resets = eqos_stop_resets_ls2010,
	.eqos_start_clks = eqos_start_clks_ls2010,
	.eqos_stop_clks = eqos_stop_clks_ls2010,
	.eqos_calibrate_pads = eqos_null_ops,
	.eqos_disable_calibration = eqos_null_ops,
	.eqos_set_tx_clk_speed = eqos_set_tx_clk_speed_ls2010,
	.eqos_get_enetaddr = eqos_null_ops,
	.eqos_get_tick_clk_rate = NULL,
	.eqos_start_pcs = eqos_start_pcs_ls2010,
};

struct eqos_config __maybe_unused eqos_ls2010_rgmii_config = {
	.reg_access_always_ok = true,
	.mdio_wait = 100,
	.swr_wait = 50,
	.config_mac = EQOS_MAC_RXQ_CTRL0_RXQ0EN_ENABLED_DCB,
	.config_mac_mdio = LS2010_MDIO_CR_200MHZ,
	.axi_bus_width = EQOS_AXI_WIDTH_64,
	.interface = dev_read_phy_mode,
	.ops = &eqos_ls2010_ops
};

struct eqos_config __maybe_unused eqos_ls2010_sgmii_config = {
	.reg_access_always_ok = true,
	.mdio_wait = 100,
	.swr_wait = 50,
	.config_mac = EQOS_MAC_RXQ_CTRL0_RXQ0EN_ENABLED_DCB,
	.config_mac_mdio = EQOS_MAC_MDIO_ADDRESS_CR_150_250,
	.axi_bus_width = EQOS_AXI_WIDTH_64,
	.interface = dev_read_phy_mode,
	.ops = &eqos_ls2010_ops
};
