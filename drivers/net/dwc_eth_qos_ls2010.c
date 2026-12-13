// SPDX-License-Identifier: GPL-2.0+
/*
 * Synopsys DWC Ethernet QoS (GMAC 5.20) glue for the Linkedsemi LS2010 eth0.
 *
 * The LS2010 RGMII0 MAC is a Synopsys GMAC 5.20 instance at 0x95000000
 * (16 KiB register window, interrupt 101).  Its RGMII pinmux, pad drive
 * strength, clock tree (clk_eth0_tx from clk_bpll_125m, clk_eth0_rx from the
 * PHY RXC) and MAC/bus resets are programmed by the E906 companion firmware
 * (src/raptor_e906/raptor_e906/peripheral/rgmii0.c) before this core starts
 * U-Boot.  On top of that the vendor silicon validation test
 * (cm910_dv .../sys_top_test_eth0_{tx,rx}_rgmii/sdk_prj/main.c) is the
 * register-level reference for this integration.  Consequently this glue
 * only maps the register window and describes the IP to the generic core:
 * every clock/reset/calibration callback is a no-op.
 *
 * The generic core is the upstream JH7110 (StarFive) dwc_eth_qos driver,
 * which speaks native DWMAC 4.00/5.xx: MAC at 0x000, MTL at 0xc00, DMA at
 * 0x1000, MDIO at 0x200/0x204 and 16-byte DWMAC4/5 descriptors.  The legacy
 * drivers/net/designware.c (DWMAC 1.0 generation) cannot drive this MAC.
 *
 * Reference for the config values: the vendor CMU910 U-Boot glue
 * (u-boot-cmu910 drivers/net/dwc_eth_qos_cmu910.c) for the same MAC IP in
 * the same SoC family, plus the eth0 RGMII DV register dump.
 */

#include <dm.h>
#include <eth_phy.h>
#include <asm/io.h>
#include <net.h>

#include "dwc_eth_qos.h"

/*
 * Report where the generic core got its DMA memory from.  The MAC advertises
 * 40-bit addressing (MAC_HW_Feature1.ADDR64 = 1) and the core sets
 * DMA_SysBus_Mode.EAME, so descriptors above 4 GiB are legal; printing the
 * addresses makes a DMA that never reaches the ring easy to tell apart from
 * a MAC configuration problem.
 */
static int eqos_probe_resources_ls2010(struct udevice *dev)
{
	int ret;

	/* Only the register window is needed: EQOS_MAC/MTL/DMA_REGS_BASE are
	 * offsets inside the 16 KiB DT reg range (0x95000000-0x95003fff).
	 */
	ret = eqos_get_base_addr_dt(dev);
	if (ret) {
		pr_err("eqos_get_base_addr_dt() failed: %d\n", ret);
		return ret;
	}

	return 0;
}

/*
 * Called by eqos_start() before the DMA soft reset, i.e. after the core has
 * allocated the descriptor rings and packet buffers and while the MAC
 * register window is already reachable.
 */
static int eqos_start_resets_ls2010(struct udevice *dev)
{
	struct eqos_priv *eqos = dev_get_priv(dev);

	printf("ls2010-eth: desc %u B, tx_desc %p rx_desc %p tx_buf %p rx_buf %p\n",
	       eqos->desc_size, eqos->tx_descs, eqos->rx_descs,
	       eqos->tx_dma_buf, eqos->rx_dma_buf);
	printf("ls2010-eth: MAC version %08x hw_feature1 %08x\n",
	       readl(&eqos->mac_regs->version),
	       readl(&eqos->mac_regs->hw_feature1));

	return 0;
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
	.eqos_start_resets = eqos_start_resets_ls2010,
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
};

/*
 * reg_access_always_ok: the E906 keeps the eth0 AXI/AHB clocks ungated and the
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
 * config_mac_mdio: MAC_MDIO_Address.CR = 5, CSR clock 250-300 MHz, the value
 *            the vendor CMU910 glue programs for this MAC.  MDC is then
 *            CSR/124, which stays inside the RTL8211F MDC limit.
 * axi_bus_width: 64-bit AXI data bus, as in the vendor CMU910 glue.  It is the
 *            unit of DMA_CH0_Control.DSL, so with the 64-byte cache line
 *            padding the core programs DSL = (64-16)/8 = 6, giving the 64-byte
 *            descriptor stride it uses in memory.
 */
struct eqos_config __maybe_unused eqos_ls2010_config = {
	.reg_access_always_ok = true,
	.mdio_wait = 100,
	.swr_wait = 50,
	.config_mac = EQOS_MAC_RXQ_CTRL0_RXQ0EN_ENABLED_DCB,
	.config_mac_mdio = EQOS_MAC_MDIO_ADDRESS_CR_250_300,
	.axi_bus_width = EQOS_AXI_WIDTH_64,
	.interface = dev_read_phy_mode,
	.ops = &eqos_ls2010_ops
};
