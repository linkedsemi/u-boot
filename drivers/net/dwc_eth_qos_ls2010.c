// SPDX-License-Identifier: GPL-2.0+
/*
 * Synopsys DWC Ethernet QoS (GMAC 5.20) glue for the Linkedsemi LS2010.
 *
 * Two instances of the same MAC IP are wired on this SoC:
 *
 *   RGMII0 at 0x95000000 (16 KiB window, interrupt 101) -> RTL8211F at
 *           MDIO address 6 -> J28.  Its RGMII pinmux, pad drive strength,
 *           clock tree (clk_eth0_tx from clk_bpll_125m, clk_eth0_rx from the
 *           PHY RXC) and MAC/bus resets are programmed by the E906 companion
 *           firmware (src/raptor_e906/raptor_e906/peripheral/rgmii0.c).
 *   SGMII0 at 0x65000000 (64 KiB window, interrupt 13) -> RTL8211FS at
 *           MDIO address 7 -> J27.  SerDes, PLL, MDIO pinmux, the PHY reset
 *           and the initial PCS autonegotiation are programmed by the E906
 *           firmware (peripheral/sgmii0.c).
 *
 * Consequently every clock/reset/calibration callback of this glue is a
 * no-op; the glue only maps the register window, hands the per-port tuning to
 * the generic core through eqos_config and the start_pcs op below, and
 * re-arms the SGMII PCS that the DMA soft reset knocks down.
 *
 * The generic core is the upstream JH7110 (StarFive) dwc_eth_qos driver,
 * which speaks native DWMAC 4.00/5.xx: MAC at 0x000, MTL at 0xc00, DMA at
 * 0x1000, MDIO at 0x200/0x204 and 16-byte DWMAC4/5 descriptors.  The legacy
 * drivers/net/designware.c (DWMAC 1.0 generation) cannot drive this MAC.
 *
 * Reference for the config values: the vendor CMU910 U-Boot glue
 * (u-boot-cmu910 drivers/net/dwc_eth_qos_cmu910.c) for the same MAC IP in
 * the same SoC family, the eth0 RGMII DV register dump, and the Linux
 * stmmac "snps,*" properties of the same two ports.
 */

#include <dm.h>
#include <eth_phy.h>
#include <wait_bit.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <net.h>

#include "dwc_eth_qos.h"

#define EQOS_LS2010_MAC_AN_CTRL				0x0e0
#define EQOS_LS2010_MAC_AN_STATUS			0x0e4
#define EQOS_LS2010_MAC_PHYIF_STATUS			0x0f8

#define EQOS_LS2010_MAC_AN_CTRL_ANE			BIT(12)
#define EQOS_LS2010_MAC_AN_CTRL_RAN			BIT(9)
#define EQOS_LS2010_MAC_AN_STATUS_ANC			BIT(5)
#define EQOS_LS2010_MAC_PHYIF_LNKSTS			BIT(19)

#define EQOS_LS2010_PCS_AN_TIMEOUT_MS			1500

/*
 * MAC_MDIO_Address.CR is 6 for RGMII0: the CSR clock of that instance runs at
 * 200 MHz, and 6 is the divider step Linux programs for it
 * (ls2010-common.dtsi mac0 snps,clk-csr = <6>).  The 6 steps of the databook
 * table stop at 5 (250-300 MHz), so the value is named by frequency here.
 */
#define EQOS_LS2010_MDIO_CR_200MHZ			6

#define EQOS_LS2010_FIFO_SZ				4096

/*
 * The MAC advertises 40-bit addressing (MAC_HW_Feature1.ADDR64 = 1) and the
 * core sets DMA_SysBus_Mode.EAME, so descriptors above 4 GiB are legal.
 */
static int eqos_probe_resources_ls2010(struct udevice *dev)
{
	struct eqos_priv *eqos = dev_get_priv(dev);
	int ret;

	/* Only the register window is needed: EQOS_MAC/MTL/DMA_REGS_BASE are
	 * offsets inside the DT reg range (0x95000000-0x95003fff for RGMII0,
	 * 0x65000000-0x6500ffff for SGMII0).
	 */
	ret = eqos_get_base_addr_dt(dev);
	if (ret) {
		pr_err("eqos_get_base_addr_dt() failed: %d\n", ret);
		return ret;
	}

	/* Both ports dedicate the whole 4 KiB MTL RAM to queue 0, and both MAC
	 * instances report that size in HW_Feature1, so this only pins the
	 * value the port is specified with.
	 */
	eqos->tx_fifo_sz = EQOS_LS2010_FIFO_SZ;
	eqos->rx_fifo_sz = EQOS_LS2010_FIFO_SZ;

	return 0;
}

/*
 * The DMA soft reset of this SoC instance also resets the MAC SGMII PCS, so
 * after every eqos_start() the autonegotiation has to be re-armed.  RGMII0 has
 * no PCS and returns immediately.  Reproducer: mw.l 0x65001000 0x1 turns
 * MAC_AN_Control 0x00001000 into 0, MAC_AN_Status 0x0000002c into 0x0c and
 * MAC_PHYIF_Status 0x000d0000 into 0x00050000 (LNKSTS cleared).
 */
static int eqos_start_pcs_ls2010(struct udevice *dev)
{
	struct eqos_priv *eqos = dev_get_priv(dev);
	u8 __iomem *mac = (u8 __iomem *)eqos->mac_regs;
	int ret;

	if (dev_read_phy_mode(dev) != PHY_INTERFACE_MODE_SGMII)
		return 0;

	writel(EQOS_LS2010_MAC_AN_CTRL_ANE | EQOS_LS2010_MAC_AN_CTRL_RAN,
	       mac + EQOS_LS2010_MAC_AN_CTRL);

	ret = wait_for_bit_le32(mac + EQOS_LS2010_MAC_AN_STATUS,
				EQOS_LS2010_MAC_AN_STATUS_ANC, true,
				EQOS_LS2010_PCS_AN_TIMEOUT_MS, false);
	if (ret < 0) {
		pr_err("sgmii PCS autoneg did not complete: %d\n", ret);
		return ret;
	}

	ret = wait_for_bit_le32(mac + EQOS_LS2010_MAC_PHYIF_STATUS,
				EQOS_LS2010_MAC_PHYIF_LNKSTS, true,
				EQOS_LS2010_PCS_AN_TIMEOUT_MS, false);
	if (ret < 0)
		pr_err("sgmii PCS link did not come up: %d\n", ret);

	return ret;
}

static struct eqos_ops eqos_ls2010_ops = {
	/* T-Head CMO provides dcache flush/invalidate (CONFIG_SYS_CACHE_THEAD_CMO). */
	.eqos_inval_desc = eqos_inval_desc_generic,
	.eqos_flush_desc = eqos_flush_desc_generic,
	.eqos_inval_buffer = eqos_inval_buffer_generic,
	.eqos_flush_buffer = eqos_flush_buffer_generic,
	.eqos_probe_resources = eqos_probe_resources_ls2010,
	.eqos_remove_resources = eqos_null_ops,
	/* Clock tree and resets are owned by the E906 firmware. */
	.eqos_start_resets = eqos_null_ops,
	.eqos_stop_resets = eqos_null_ops,
	.eqos_start_clks = eqos_null_ops,
	.eqos_stop_clks = eqos_null_ops,
	/* No Tegra-style pad calibration on this SoC. */
	.eqos_calibrate_pads = eqos_null_ops,
	.eqos_disable_calibration = eqos_null_ops,
	/* clk_eth0_tx is a fixed 125 MHz from clk_bpll_125m. */
	.eqos_set_tx_clk_speed = eqos_null_ops,
	/* No EEPROM/OTP MAC address behind the MAC: NET_RANDOM_ETHADDR is used. */
	.eqos_get_enetaddr = eqos_null_ops,
	/* MAC_US_TIC_COUNTER is skipped: no readable TX tick clock here. */
	.eqos_get_tick_clk_rate = NULL,
	.eqos_start_pcs = eqos_start_pcs_ls2010,
};

/*
 * reg_access_always_ok: the E906 keeps both MAC AXI/AHB clocks ungated and the
 *            MAC out of reset while U-Boot runs, so register access is always
 *            legal (same as the vendor CMU910 glue).
 * mdio_wait: no fixed delay is required after MAC_MDIO_Address.GB is set, the
 *            generic core polls GB within a 1 s timeout.  100 us is kept as a
 *            margin; the vendor glue uses 10 ms, which only slows probe down.
 * swr_wait:  DMA_Mode.SWR self-clears in a few CSR clocks; 50 ms is the upper
 *            bound used by the vendor CMU910 glue.
 * config_mac: MAC_RxQ_Ctrl0.RXQ0EN = 2 (DCB).  The eth0 RGMII DV test writes
 *            MAC_RXQ_CTRL0 = 0x00000002, i.e. rx queue 0 enabled in DCB mode.
 *            (The vendor glue uses AV for its SGMII port, not applicable.)
 * config_mac_mdio: MAC_MDIO_Address.CR.  RGMII0 runs its CSR clock at 200 MHz
 *            (CR = 6, the value Linux uses); SGMII0 runs at 150-250 MHz
 *            (CR = 4, EQOS_MAC_MDIO_ADDRESS_CR_150_250, also from Linux).
 *            MDC stays inside the RTL8211F limit on both ports.
 */
struct eqos_config __maybe_unused eqos_ls2010_rgmii_config = {
	.reg_access_always_ok = true,
	.mdio_wait = 100,
	.swr_wait = 50,
	.config_mac = EQOS_MAC_RXQ_CTRL0_RXQ0EN_ENABLED_DCB,
	.config_mac_mdio = EQOS_LS2010_MDIO_CR_200MHZ,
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
