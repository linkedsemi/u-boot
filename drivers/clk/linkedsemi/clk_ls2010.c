// SPDX-License-Identifier: GPL-2.0+
#define LOG_CATEGORY UCLASS_CLK

#include <clk.h>
#include <clk-uclass.h>
#include <dm.h>
#include <dm/device.h>
#include <dm/device-internal.h>
#include <dm/lists.h>
#include <dm/uclass.h>
#include <log.h>
#include <malloc.h>
#include <linux/clk-provider.h>
#include <linux/bitops.h>
#include <linux/libfdt.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <dm/read.h>
#include <linkedsemi/clk-ls2010.h>
#include <linkedsemi/ls2010-emmc-regs.h>
#include <linkedsemi/ls2010-pipe-regs.h>

#ifdef CONFIG_CLK_AUTO_ID
#error "ls2010 clock driver requires CONFIG_CLK_AUTO_ID to be disabled"
#endif

DECLARE_GLOBAL_DATA_PTR;

#include <dt-bindings/clock/linkedsemi,ls2010-cpu0.h>
#include <dt-bindings/clock/linkedsemi,ls2010-cpu1.h>
#include <dt-bindings/clock/linkedsemi,ls2010-ddr.h>
#include <dt-bindings/clock/linkedsemi,ls2010-periph.h>
#include <dt-bindings/clock/linkedsemi,ls2010-pipe.h>

#define LS2010_CLK_32K			32768UL
#define LS2010_HZ_PER_MHZ		1000000UL
#define LS2010_CLK_CPU_MAX		(1000 * LS2010_HZ_PER_MHZ)
#define LS2010_CLK_DDR_MAX		(1200 * LS2010_HZ_PER_MHZ)
#define LS2010_CLK_I3C_MAX		12500000UL
#define LS2010_CLK_CPU0_SYS0_APB_RATE	(25 * LS2010_HZ_PER_MHZ)
#define LS2010_CLK_APB_UART12		37037000UL
#define LS2010_CLK_EMMC_CORE		(200 * LS2010_HZ_PER_MHZ)
#define LS2010_CLK_AHB_CPU1		(250 * LS2010_HZ_PER_MHZ)

#define LS2010_CPU0_ID_TRANS(id)	((id) + 1)
#define LS2010_CPU1_ID_TRANS(id)	((id) + 126)
#define LS2010_DDR_ID_TRANS(id)		((id) + 180)
#define LS2010_PERIPH_ID_TRANS(id)	((id) + 193)
#define LS2010_PIPE_ID_TRANS(id)	((id) + 247)

#define LS2010_DOMAIN_CPU0	0
#define LS2010_DOMAIN_CPU1	1
#define LS2010_DOMAIN_DDR	2
#define LS2010_DOMAIN_PERIPH	3
#define LS2010_DOMAIN_PIPE	4

static inline unsigned long ls2010_id_trans(int domain_idx, unsigned int id)
{
	switch (domain_idx) {
	case LS2010_DOMAIN_CPU0:
		return LS2010_CPU0_ID_TRANS(id);
	case LS2010_DOMAIN_CPU1:
		return LS2010_CPU1_ID_TRANS(id);
	case LS2010_DOMAIN_DDR:
		return LS2010_DDR_ID_TRANS(id);
	case LS2010_DOMAIN_PERIPH:
		return LS2010_PERIPH_ID_TRANS(id);
	case LS2010_DOMAIN_PIPE:
		return LS2010_PIPE_ID_TRANS(id);
	default:
		return id;
	}
}

struct ls2010_clk_info {
	u32 id;
	const char *name;
	const char *parent_name;
	unsigned long fixed_rate;
	u32 flags;
	u32 gate_reg_offset;
	u8 gate_bit_idx;
	bool gate_on_base;
};

#define LS2010_CLK_SKIP		BIT(0)

#define LS2010_FIXED(_id, _name, _rate)	\
	{ .id = (_id), .name = (_name), .fixed_rate = (_rate), }
#define LS2010_SKIP(_id, _name)		\
	{ .id = (_id), .name = (_name), .flags = LS2010_CLK_SKIP, }
#define LS2010_GATE(_id, _name, _parent, _reg, _bit)	\
	{ .id = (_id), .name = (_name),			\
	  .parent_name = (_parent),			\
	  .gate_reg_offset = (_reg), .gate_bit_idx = (_bit), }

struct ls2010_clk_domain_data {
	const struct ls2010_clk_info *clk_info;
	unsigned int nr_clks;
	unsigned int nr_ids;
	const char *name;
	int domain_idx;
	u8 gate_base_index;
	u32 gate_base_offset;
};

struct ls2010_clk_reg_map {
	u16 mux_off;
	u8  mux_width;
	u16 div_off;
	u8  div_width;
	u16 cg_off;
	const char *parent_name;
};

#define _MDGR(_m, _mw, _d, _dw, _g, _p) \
	{ .mux_off = (_m), .mux_width = (_mw), \
	  .div_off = (_d), .div_width = (_dw), \
	  .cg_off = (_g), .parent_name = (_p) }
#define _MG_P(_g, _p)	{ .cg_off = (_g), .parent_name = (_p) }
#define _MDG_P(_d, _dw, _g, _p)	{ .div_off = (_d), .div_width = (_dw), \
				  .cg_off = (_g), .parent_name = (_p) }
#define _MCG(_m, _mw, _g)	_MDGR((_m), (_mw), 0, 0, (_g), NULL)
#define _NOREG()		_MDGR(0, 0, 0, 0, 0, NULL)

struct ls2010_clk_priv {
	void __iomem *base;
	void __iomem *gate_base;
	void __iomem *subgate_base;
	u32 subgate_axi_off;
	u32 subgate_ahb_off;
	const struct ls2010_clk_domain_data *domain;
	const struct ls2010_clk_reg_map *reg_map;
	unsigned int reg_map_count;
};

static const struct ls2010_clk_info ls2010_cpu0_clk_info[] = {
	LS2010_FIXED(LS2010_CLK_CPU0_32K_CPU0, "clk_cpll_32k_cpu0", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU0_32K_E906, "clk_cpll_32k_e906", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU0_32K_RTC, "clk_cpll_32k_rtc", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU0_32K_TIM, "clk_cpll_32k_tim", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU0_LVDS0_200M, "clk_ltpi0_lvds_200m", 200 * LS2010_HZ_PER_MHZ),
	LS2010_FIXED(LS2010_CLK_CPU0_LVDS1_200M, "clk_ltpi1_lvds_200m", 200 * LS2010_HZ_PER_MHZ),
	LS2010_FIXED(LS2010_CLK_CPU0_AHB, "cpu0_sys_ahb_clk", 0),
	LS2010_SKIP(LS2010_CLK_CPU0_CTEST_SCAN, "ctest_scan_clk"),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C0_CORE, "i3c0_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C1_CORE, "i3c1_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C10_CORE, "i3c10_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C11_CORE, "i3c11_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C12_CORE, "i3c12_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C13_CORE, "i3c13_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C14_CORE, "i3c14_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C15_CORE, "i3c15_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C2_CORE, "i3c2_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C3_CORE, "i3c3_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C4_CORE, "i3c4_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C5_CORE, "i3c5_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C6_CORE, "i3c6_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C7_CORE, "i3c7_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C8_CORE, "i3c8_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C9_CORE, "i3c9_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_LPC0, "lpc0_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_LPC1, "lpc1_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_LTPI0_HPM, "ltpi0_hpm_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_LTPI0_SCM, "ltpi0_scm_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_LTPI1_HPM, "ltpi1_hpm_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_LTPI1_SCM, "ltpi1_scm_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_OTP_XTL, "otp_xtl_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_PAD_SPI, "pad_spi_clk_i", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_SD_CCLK_RX, "sd_cclk_rx_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_SD_CCLK_TX, "sd_cclk_tx_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_SD_CORE, "sd_core_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_SD_TM, "sd_tm_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_SYS0_APB, "cpu0_sys0_apb_clk",
		     LS2010_CLK_CPU0_SYS0_APB_RATE),
	LS2010_FIXED(LS2010_CLK_CPU0_SYS1_APB, "cpu0_sys1_apb_clk",
		     LS2010_CLK_CPU0_SYS0_APB_RATE),
	LS2010_FIXED(LS2010_CLK_CPU0_SYS2_APB, "sys2_apb_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_SYS3_APB, "sys3_apb_clk", 0),
	LS2010_GATE(LS2010_CLK_CPU0_PECI0_APB, "peci0_apb_clk",
		    "cpu0_sys0_apb_clk", 0x17c, 14),
	LS2010_GATE(LS2010_CLK_CPU0_PECI1_APB, "peci1_apb_clk",
		    "cpu0_sys0_apb_clk", 0x17c, 26),
	LS2010_GATE(LS2010_CLK_CPU0_I2C12_APB, "cpu0_i2c12_apb_clk",
		    "cpu0_sys1_apb_clk", 0x180, 21),
	LS2010_GATE(LS2010_CLK_CPU0_I2C13_APB, "cpu0_i2c13_apb_clk",
		    "cpu0_sys1_apb_clk", 0x180, 22),
	LS2010_GATE(LS2010_CLK_CPU0_I2C14_APB, "cpu0_i2c14_apb_clk",
		    "cpu0_sys1_apb_clk", 0x180, 23),
	LS2010_GATE(LS2010_CLK_CPU0_I2C15_APB, "cpu0_i2c15_apb_clk",
		    "cpu0_sys1_apb_clk", 0x180, 24),
};

static const struct ls2010_clk_info ls2010_cpu1_clk_info[] = {
	LS2010_FIXED(LS2010_CLK_CPU1_32K_C908, "clk_cpll_32k_c908", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU1_32K_CPU1, "clk_cpll_32k_cpu1", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU1_SGETH0_125_RX, "clk_sgeth0_125_rx", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_SGETH0_125_TX, "clk_sgeth0_125_tx", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_SGETH0_RX, "clk_sgeth0_rx", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_SGETH0_TX, "clk_sgeth0_tx", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_AHB, "cpu1_sys_ahb_clk", LS2010_CLK_AHB_CPU1),
	LS2010_FIXED(LS2010_CLK_CPU1_APB, "cpu1_sys_apb_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_PLL_CPU, "cpu1_sys_pll_cpu_clk", LS2010_CLK_CPU_MAX),
	LS2010_FIXED(LS2010_CLK_CPU1_FWSPI_SSI, "fwspi_ssi_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_PCIE2_AUX, "pcie2_auxclk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_PCIE2_PCLK, "pcie2_pclk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_PIC, "pic_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_SPI0_SSI, "spi0_ssi_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_SPI1_SSI, "spi1_ssi_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_SPI2_SSI, "spi2_ssi_clk", 0),

	LS2010_GATE(LS2010_CLK_CPU1_DMA1_AHB, "cpu1_dma1_ahb_clk",
		    "cpu1_sys_ahb_clk", 0x190, 12),
	LS2010_GATE(LS2010_CLK_CPU1_SGETH0_AHB, "cpu1_sgeth0_ahb_clk",
		    "cpu1_sys_ahb_clk", 0x190, 13),
	LS2010_GATE(LS2010_CLK_CPU1_FWSPI_AHB, "cpu1_fwspi_ahb_clk",
		    "cpu1_sys_ahb_clk", 0x190, 14),
	LS2010_GATE(LS2010_CLK_CPU1_SPI0_AHB, "cpu1_spi0_ahb_clk",
		    "cpu1_sys_ahb_clk", 0x190, 15),
	LS2010_GATE(LS2010_CLK_CPU1_SPI1_AHB, "cpu1_spi1_ahb_clk",
		    "cpu1_sys_ahb_clk", 0x190, 16),
	LS2010_GATE(LS2010_CLK_CPU1_SPI2_AHB, "cpu1_spi2_ahb_clk",
		    "cpu1_sys_ahb_clk", 0x190, 17),
	LS2010_GATE(LS2010_CLK_CPU1_DEBUG1_AHB, "cpu1_debug1_ahb_clk",
		    "cpu1_sys_ahb_clk", 0x190, 18),

	LS2010_GATE(LS2010_CLK_CPU1_GDMA0_APB, "cpu1_gdma0_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 12),
	LS2010_GATE(LS2010_CLK_CPU1_CPUC908_APB, "cpu1_cpuc908_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 13),
	LS2010_GATE(LS2010_CLK_CPU1_WDT1_APB, "cpu1_wdt1_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 14),
	LS2010_GATE(LS2010_CLK_CPU1_GDMA1_APB, "cpu1_gdma1_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 15),
	LS2010_GATE(LS2010_CLK_CPU1_WDT7_APB, "cpu1_wdt7_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 16),
	LS2010_GATE(LS2010_CLK_CPU1_UART0_APB, "cpu1_uart0_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 17),
	LS2010_GATE(LS2010_CLK_CPU1_UART1_APB, "cpu1_uart1_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 18),
	LS2010_GATE(LS2010_CLK_CPU1_UART2_APB, "cpu1_uart2_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 19),
	LS2010_GATE(LS2010_CLK_CPU1_UART3_APB, "cpu1_uart3_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 20),
	LS2010_GATE(LS2010_CLK_CPU1_UART4_APB, "cpu1_uart4_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 21),
	LS2010_GATE(LS2010_CLK_CPU1_UART5_APB, "cpu1_uart5_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 22),
	LS2010_GATE(LS2010_CLK_CPU1_UART6_APB, "cpu1_uart6_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 23),
	LS2010_GATE(LS2010_CLK_CPU1_UART7_APB, "cpu1_uart7_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 24),
	LS2010_GATE(LS2010_CLK_CPU1_ADC0_APB, "cpu1_adc0_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 25),
	LS2010_GATE(LS2010_CLK_CPU1_ADC1_APB, "cpu1_adc1_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 26),
	LS2010_GATE(LS2010_CLK_CPU1_ADC2_APB, "cpu1_adc2_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 27),
	LS2010_GATE(LS2010_CLK_CPU1_CPU1_CFG_APB, "cpu1_cpu1_cfg_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 28),
	LS2010_GATE(LS2010_CLK_CPU1_C908_CACHE_APB, "cpu1_c908_cache_apb_clk",
		    "cpu1_sys_apb_clk", 0x198, 29),

	LS2010_GATE(LS2010_CLK_CPU1_AXI, "cpu1_axi_clk",
		    "cpu1_sys_pll_cpu_clk", 0x194, 14),
	LS2010_GATE(LS2010_CLK_CPU1_GDMA0_AXI, "cpu1_gdma0_axi_clk",
		    "cpu1_sys_pll_cpu_clk", 0x194, 19),
	LS2010_GATE(LS2010_CLK_CPU1_DMA1_AXI, "cpu1_dma1_axi_clk",
		    "cpu1_sys_pll_cpu_clk", 0x194, 20),
	LS2010_GATE(LS2010_CLK_CPU1_PCIE2_AXI, "cpu1_pcie2_axi_clk",
		    "cpu1_sys_pll_cpu_clk", 0x194, 21),
	LS2010_GATE(LS2010_CLK_CPU1_FWSPI_AXI, "cpu1_fwspi_axi_clk",
		    "cpu1_sys_pll_cpu_clk", 0x194, 22),
	LS2010_GATE(LS2010_CLK_CPU1_SPI0_AXI, "cpu1_spi0_axi_clk",
		    "cpu1_sys_pll_cpu_clk", 0x194, 23),
	LS2010_GATE(LS2010_CLK_CPU1_SPI1_AXI, "cpu1_spi1_axi_clk",
		    "cpu1_sys_pll_cpu_clk", 0x194, 24),
	LS2010_GATE(LS2010_CLK_CPU1_SGETH0_AXI, "cpu1_sgeth0_axi_clk",
		    "cpu1_sys_pll_cpu_clk", 0x194, 25),
	LS2010_GATE(LS2010_CLK_CPU1_GDMA1_AXI, "cpu1_gdma1_axi_clk",
		    "cpu1_sys_pll_cpu_clk", 0x194, 26),
	[50] = { .id = LS2010_CLK_CPU1_DDR_AXI_DMC,
		 .name = "cpu1_ddr_axi_dmc_gate_clk",
		 .parent_name = "cpu1_sys_pll_cpu_clk",
		 .gate_reg_offset = 0x27c, .gate_bit_idx = 12,
		 .gate_on_base = true },
	[51] = { .id = LS2010_CLK_CPU1_DDR_AXI_SRAM,
		 .name = "cpu1_ddr_axi_sram_gate_clk",
		 .parent_name = "cpu1_sys_pll_cpu_clk",
		 .gate_reg_offset = 0x27c, .gate_bit_idx = 13,
		 .gate_on_base = true },
	[52] = { .id = LS2010_CLK_CPU1_ANA_PIPE_APB,
		 .name = "cpu1_ana_pipe_apb_gate_clk",
		 .parent_name = "cpu1_sys_apb_clk",
		 .gate_reg_offset = 0x29c, .gate_bit_idx = 12,
		 .gate_on_base = true },
	[53] = { .id = LS2010_CLK_CPU1_PCIE2_PHY_APB,
		 .name = "cpu1_pcie2_phy_apb_gate_clk",
		 .parent_name = "cpu1_sys_apb_clk",
		 .gate_reg_offset = 0x29c, .gate_bit_idx = 17,
		 .gate_on_base = true },
};

static const struct ls2010_clk_info ls2010_ddr_clk_info[] = {
	LS2010_FIXED(LS2010_CLK_DDR_32K, "clk_cpll_32k_ddr", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_DDR_DDRMC, "clk_ddrmc", 0),
	LS2010_FIXED(LS2010_CLK_DDR_DDRMC_D2, "clk_ddrmc_d2", 0),
	LS2010_FIXED(LS2010_CLK_DDR_DDRMC_REF, "clk_ddrmc_ref", 0),
	LS2010_FIXED(LS2010_CLK_DDR_DDRPHY_1X_IN, "clk_ddrphy_1x_in", 0),
	LS2010_FIXED(LS2010_CLK_DDR_DDRPHY_4X_IN, "clk_ddrphy_4x_in", 0),
	LS2010_FIXED(LS2010_CLK_DDR_APB, "ddr_sys_apb_clk", 0),
	LS2010_FIXED(LS2010_CLK_DDR_PLL, "pll_ddr_clk", LS2010_CLK_DDR_MAX),
};

static const struct ls2010_clk_info ls2010_periph_clk_info[] = {
	LS2010_FIXED(LS2010_CLK_PERIPH_AHB, "periph_ahb_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_AXI, "periph_axi_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_ETH0_RMII_REF, "clk_eth0_rmii_ref_clki", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_ETH0_RX, "clk_eth0_rx", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_ETH0_TX, "clk_eth0_tx", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_ETH1_RMII_REF, "clk_eth1_rmii_ref_clki", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_ETH1_RX, "clk_eth1_rx", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_ETH1_TX, "clk_eth1_tx", 0),
	LS2010_SKIP(LS2010_CLK_PERIPH_CTEST_SCAN, "ctest_scan_clk"),
	LS2010_FIXED(LS2010_CLK_PERIPH_SYS0_APB, "periph_sys0_apb_clk",
		     LS2010_CLK_APB_UART12),
	LS2010_FIXED(LS2010_CLK_PERIPH_SYS1_APB, "periph_sys1_apb_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB200_REF, "usb200_ref_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB200_UTMI, "usb200_utmi_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB201_REF, "usb201_ref_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB201_UTMI, "usb201_utmi_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB300_REF, "usb300_ref_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB300_SSPHY, "usb300_ssphy_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB300_SUSPEND, "usb300_suspend_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB300_UTMI, "usb300_utmi_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB301_REF, "usb301_ref_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB301_SSPHY, "usb301_ssphy_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB301_SUSPEND, "usb301_suspend_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB301_UTMI, "usb301_utmi_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_VIRTUAL_USB0, "virtual_usb0_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_VIRTUAL_USB1, "virtual_usb1_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_WDT4_LRC, "wdt4_lrc_clk", 0),
	[46] = { .id = LS2010_CLK_PERIPH_ETH0_AHB, .name = "eth0_ahb_clk",
		 .parent_name = "periph_ahb_clk",
		 .gate_reg_offset = 0x00c, .gate_bit_idx = 12 },
	[47] = { .id = LS2010_CLK_PERIPH_ETH1_AHB, .name = "eth1_ahb_clk",
		 .parent_name = "periph_ahb_clk",
		 .gate_reg_offset = 0x00c, .gate_bit_idx = 13 },
	[52] = { .id = LS2010_CLK_PERIPH_ETH0_AXI, .name = "eth0_axi_clk",
		 .parent_name = "periph_axi_clk",
		 .gate_reg_offset = 0x000, .gate_bit_idx = 16 },
	[53] = { .id = LS2010_CLK_PERIPH_ETH1_AXI, .name = "eth1_axi_clk",
		 .parent_name = "periph_axi_clk",
		 .gate_reg_offset = 0x000, .gate_bit_idx = 17 },
	LS2010_GATE(LS2010_CLK_PERIPH_I2C0_APB, "i2c0_apb_clk",
		    "periph_sys0_apb_clk", 0x004, 16),
	LS2010_GATE(LS2010_CLK_PERIPH_I2C1_APB, "i2c1_apb_clk",
		    "periph_sys0_apb_clk", 0x004, 17),
	LS2010_GATE(LS2010_CLK_PERIPH_I2C2_APB, "i2c2_apb_clk",
		    "periph_sys0_apb_clk", 0x004, 18),
	LS2010_GATE(LS2010_CLK_PERIPH_I2C3_APB, "i2c3_apb_clk",
		    "periph_sys0_apb_clk", 0x004, 19),
	LS2010_GATE(LS2010_CLK_PERIPH_I2C4_APB, "i2c4_apb_clk",
		    "periph_sys0_apb_clk", 0x004, 20),
	LS2010_GATE(LS2010_CLK_PERIPH_I2C5_APB, "i2c5_apb_clk",
		    "periph_sys0_apb_clk", 0x004, 21),
	LS2010_GATE(LS2010_CLK_PERIPH_I2C6_APB, "i2c6_apb_clk",
		    "periph_sys0_apb_clk", 0x004, 22),
	LS2010_GATE(LS2010_CLK_PERIPH_I2C7_APB, "i2c7_apb_clk",
		    "periph_sys0_apb_clk", 0x004, 23),
	LS2010_GATE(LS2010_CLK_PERIPH_I2C8_APB, "i2c8_apb_clk",
		    "periph_sys0_apb_clk", 0x004, 24),
	LS2010_GATE(LS2010_CLK_PERIPH_I2C9_APB, "i2c9_apb_clk",
		    "periph_sys0_apb_clk", 0x004, 25),
	LS2010_GATE(LS2010_CLK_PERIPH_I2C10_APB, "i2c10_apb_clk",
		    "periph_sys0_apb_clk", 0x004, 26),
	LS2010_GATE(LS2010_CLK_PERIPH_I2C11_APB, "i2c11_apb_clk",
		    "periph_sys0_apb_clk", 0x004, 27),
};

static const struct ls2010_clk_info ls2010_pipe_clk_info[] = {
	LS2010_FIXED(LS2010_CLK_PIPE_AHB, "pipe_ahb_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_APB, "apb_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_AXI, "pipe_axi_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_32K, "clk_cpll_32k_pipe", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH1_125_RX, "clk_sgeth1_125_rx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH1_125_TX, "clk_sgeth1_125_tx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH1_RX, "clk_sgeth1_rx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH1_TX, "clk_sgeth1_tx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH2_125_RX, "clk_sgeth2_125_rx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH2_125_TX, "clk_sgeth2_125_tx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH2_RX, "clk_sgeth2_rx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH2_TX, "clk_sgeth2_tx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_EMMC_CCLK_RX, "emmc_cclk_rx_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_EMMC_CCLK_TX, "emmc_cclk_tx_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_EMMC_CORE, "emmc_core_clk", LS2010_CLK_EMMC_CORE),
	LS2010_FIXED(LS2010_CLK_PIPE_EMMC_TM, "emmc_tm_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_PCIE0_AUX, "pcie0_auxclk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_PCIE0_PCLK, "pcie0_pclk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_PCIE1_AUX, "pcie1_auxclk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_PCIE1_PCLK, "pcie1_pclk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_PHY_LNK, "phy_lnk_clk_tx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_VP0_INT, "vp0_int_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_VP0_OUT, "vp0_out_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_VP0_VDAC, "vp0_vdac_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_VP1_INT, "vp1_int_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_VP1_OUT, "vp1_out_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_VP1_VDAC, "vp1_vdac_clk", 0),
};

static const struct ls2010_clk_domain_data ls2010_cpu0_data = {
	.clk_info = ls2010_cpu0_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_cpu0_clk_info),
	.nr_ids = LS2010_CLK_CPU0_I2C15_APB + 1,
	.name = "cpu0",
	.domain_idx = LS2010_DOMAIN_CPU0,
	.gate_base_index = 0,
};

static const struct ls2010_clk_domain_data ls2010_cpu1_data = {
	.clk_info = ls2010_cpu1_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_cpu1_clk_info),
	.nr_ids = LS2010_CLK_CPU1_PCIE2_PHY_APB + 1,
	.name = "cpu1",
	.domain_idx = LS2010_DOMAIN_CPU1,
	.gate_base_index = 1,
};

static const struct ls2010_clk_domain_data ls2010_ddr_data = {
	.clk_info = ls2010_ddr_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_ddr_clk_info),
	.nr_ids = LS2010_CLK_DDR_AXI_SRAM + 1,
	.name = "ddr",
	.domain_idx = LS2010_DOMAIN_DDR,
	.gate_base_index = 0,
};

static const struct ls2010_clk_domain_data ls2010_periph_data = {
	.clk_info = ls2010_periph_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_periph_clk_info),
	.nr_ids = LS2010_CLK_PERIPH_ETH1_AXI + 1,
	.name = "periph",
	.domain_idx = LS2010_DOMAIN_PERIPH,
	.gate_base_index = 1,
	.gate_base_offset = 0x28c,
};

static const struct ls2010_clk_domain_data ls2010_pipe_data = {
	.clk_info = ls2010_pipe_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_pipe_clk_info),
	.nr_ids = LS2010_CLK_PIPE_GRAPHIC2D_AXI + 1,
	.name = "pipe",
	.domain_idx = LS2010_DOMAIN_PIPE,
	.gate_base_index = 0,
};

static const struct ls2010_clk_reg_map ls2010_cpu0_reg_map[] = {
	[0]  = _NOREG(),
	[1]  = _NOREG(),
	[2]  = _NOREG(),
	[3]  = _NOREG(),
	[4]  = _MG_P(0x0c0, "clk_bpll_200m"),
	[5]  = _MG_P(0x0d4, "clk_bpll_200m"),
	[6]  = _NOREG(),
	[7]  = _NOREG(),
	[8]  = _MDG_P(0x028, 4, 0x02c, "clk_bpll_100m"),
	[9]  = _MDG_P(0x030, 4, 0x034, "clk_bpll_100m"),
	[10] = _MDG_P(0x078, 4, 0x07c, "clk_bpll_100m"),
	[11] = _MDG_P(0x080, 4, 0x084, "clk_bpll_100m"),
	[12] = _MDG_P(0x088, 4, 0x08c, "clk_bpll_100m"),
	[13] = _MDG_P(0x090, 4, 0x094, "clk_bpll_100m"),
	[14] = _MDG_P(0x098, 4, 0x09c, "clk_bpll_100m"),
	[15] = _MDG_P(0x0a0, 4, 0x0a4, "clk_bpll_100m"),
	[16] = _MDG_P(0x038, 4, 0x03c, "clk_bpll_100m"),
	[17] = _MDG_P(0x040, 4, 0x044, "clk_bpll_100m"),
	[18] = _MDG_P(0x048, 4, 0x04c, "clk_bpll_100m"),
	[19] = _MDG_P(0x050, 4, 0x054, "clk_bpll_100m"),
	[20] = _MDG_P(0x058, 4, 0x05c, "clk_bpll_100m"),
	[21] = _MDG_P(0x060, 4, 0x064, "clk_bpll_100m"),
	[22] = _MDG_P(0x068, 4, 0x06c, "clk_bpll_100m"),
	[23] = _MDG_P(0x070, 4, 0x074, "clk_bpll_100m"),
	[24] = _MCG(0x010, 9, 0x018),
	[25] = _MCG(0x01c, 9, 0x024),
	[26] = _MCG(0x0b8, 5, 0x0bc),
	[27] = _MCG(0x0b0, 5, 0x0b4),
	[28] = _MCG(0x0cc, 5, 0x0d0),
	[29] = _MCG(0x0c4, 5, 0x0c8),
	[30] = _MCG(0x0e0, 5, 0x0e4),
	[31] = _NOREG(),
	[32] = _MCG(0x108, 7, 0x110),
	[33] = _MCG(0x0fc, 5, 0x104),
	[34] = _MCG(0x0f0, 7, 0x0f8),
	[35] = _MCG(0x114, 7, 0x11c),
	[36] = _NOREG(),
	[37] = _NOREG(),
	[38] = _NOREG(),
	[39] = _NOREG(),
	[40] = _NOREG(),
	[41] = _NOREG(),
	[42] = _NOREG(),
	[43] = _NOREG(),
	[44] = _NOREG(),
	[45] = _NOREG(),
	[46] = _NOREG(),
};

static const struct ls2010_clk_reg_map ls2010_cpu1_reg_map[] = {
	[0]  = _NOREG(),
	[1]  = _NOREG(),
	[2]  = _MDGR(0x24, 7, 0x28, 6, 0x2c, NULL),
	[3]  = _MDGR(0x18, 7, 0x1c, 6, 0x20, NULL),
	[4]  = _MDGR(0x0c, 7, 0x10, 6, 0x14, NULL),
	[5]  = _MDGR(0x00, 7, 0x04, 6, 0x08, NULL),
	[6]  = _NOREG(),
	[7]  = _NOREG(),
	[8]  = _NOREG(),
	[9]  = _MDG_P(0x4c, 4, 0x54, "clk_xtal_25m"),
	[10] = _MCG(0x38, 9, 0x40),
	[11] = _MG_P(0x34, "clk_bpll_250m"),
	[12] = _NOREG(),
	[13] = _MDG_P(0x58, 4, 0x60, "clk_xtal_25m"),
	[14] = _MDG_P(0x64, 4, 0x6c, "clk_xtal_25m"),
	[15] = _MDG_P(0x70, 4, 0x78, "clk_xtal_25m"),

	[16] = _NOREG(),
	[17] = _NOREG(),
	[18] = _NOREG(),
	[19] = _NOREG(),
	[20] = _NOREG(),
	[21] = _NOREG(),
	[22] = _NOREG(),
	[23] = _NOREG(),
	[24] = _NOREG(),
	[25] = _NOREG(),
	[26] = _NOREG(),
	[27] = _NOREG(),
	[28] = _NOREG(),
	[29] = _NOREG(),
	[30] = _NOREG(),
	[31] = _NOREG(),
	[32] = _NOREG(),
	[33] = _NOREG(),
	[34] = _NOREG(),
	[35] = _NOREG(),
	[36] = _NOREG(),
	[37] = _NOREG(),
	[38] = _NOREG(),
	[39] = _NOREG(),
	[40] = _NOREG(),
	[41] = _NOREG(),
	[42] = _NOREG(),
	[43] = _NOREG(),
	[44] = _NOREG(),
	[45] = _NOREG(),
	[46] = _NOREG(),
	[47] = _NOREG(),
	[48] = _NOREG(),
	[49] = _NOREG(),
	[50] = _NOREG(),
	[51] = _NOREG(),
	[52] = _NOREG(),
	[53] = _NOREG(),
};

static const struct ls2010_clk_reg_map ls2010_ddr_reg_map[] = {
	[0] = _NOREG(),
	[1] = _MDGR(0x14, 9, 0x18, 4, 0x1c, NULL),
	[2] = _MDGR(0x20, 9, 0x24, 4, 0x28, NULL),
	[3] = _MCG(0x2c, 5, 0x30),
	[4] = _MDGR(0x08, 9, 0x0c, 4, 0x10, NULL),
	[5] = _MCG(0x00, 9, 0x04),
	[6] = _NOREG(),
	[7] = _NOREG(),
};

static const struct ls2010_clk_reg_map ls2010_periph_reg_map[] = {
	[0]  = _NOREG(),
	[1]  = _NOREG(),
	[2]  = _MDGR(0x0d4, 7, 0xd8, 4, 0xdc, NULL),
	[3]  = _MDGR(0x0bc, 7, 0xc0, 7, 0xc4, NULL),
	[4]  = _MDGR(0xa4, 9, 0xa8, 7, 0xac, NULL),
	[5]  = _MDGR(0xe0, 7, 0xe4, 4, 0xe8, NULL),
	[6]  = _MDGR(0xc8, 7, 0xcc, 7, 0xd0, NULL),
	[7]  = _MDGR(0xb0, 9, 0xb4, 7, 0xb8, NULL),
	[8]  = _NOREG(),
	[9]  = _NOREG(),
	[10] = _NOREG(),
	[11] = _NOREG(),
	[12] = _NOREG(),
	[13] = _NOREG(),
	[14] = _NOREG(),
	[15] = _NOREG(),
	[16] = _NOREG(),
	[17] = _NOREG(),
	[18] = _NOREG(),
	[19] = _NOREG(),
	[20] = _NOREG(),
	[21] = _NOREG(),
	[22] = _NOREG(),
	[23] = _NOREG(),
	[24] = _NOREG(),
	[25] = _MG_P(0x154, "clk_cpll_32k"),
	[46] = _NOREG(),
	[47] = _NOREG(),
	[52] = _NOREG(),
	[53] = _NOREG(),
	[54] = _NOREG(),
	[55] = _NOREG(),
	[56] = _NOREG(),
	[57] = _NOREG(),
	[58] = _NOREG(),
	[59] = _NOREG(),
	[60] = _NOREG(),
	[61] = _NOREG(),
	[62] = _NOREG(),
	[63] = _NOREG(),
	[64] = _NOREG(),
	[65] = _NOREG(),
};

static const struct ls2010_clk_reg_map ls2010_pipe_reg_map[] = {
	[0]  = _NOREG(),
	[1]  = _NOREG(),
	[2]  = _NOREG(),
	[3]  = _NOREG(),
	[4]  = _MDGR(0xcc, 7, 0xd0, 6, 0xd4, NULL),
	[5]  = _MDGR(0xc0, 7, 0xc4, 6, 0xc8, NULL),
	[6]  = _MDGR(0xb4, 7, 0xb8, 6, 0xbc, NULL),
	[7]  = _MDGR(0xa8, 7, 0xac, 6, 0xb0, NULL),
	[8]  = _MDGR(0xfc, 7, 0x100, 6, 0x104, NULL),
	[9]  = _MDGR(0xf0, 7, 0xf4, 6, 0xf8, NULL),
	[10] = _MDGR(0xe4, 7, 0xe8, 6, 0xec, NULL),
	[11] = _MDGR(0xd8, 7, 0xdc, 6, 0xe0, NULL),
	[12] = _MDGR(LS2010_EMMC_CCLK_RX_CLK_DEGLITCH_SW3, 7,
		     LS2010_EMMC_CCLK_RX_CLK_DIV0_DIV10, 10,
		     LS2010_EMMC_CCLK_RX_CLK_CG0, NULL),
	[13] = _MDGR(LS2010_EMMC_CCLK_TX_CLK_DEGLITCH_SW2, 5,
		     LS2010_EMMC_CCLK_TX_CLK_DIV0_DIV10, 10,
		     LS2010_EMMC_CCLK_TX_CLK_CG0, NULL),
	[14] = _MDGR(LS2010_EMMC_CORE_CLK_DEGLITCH_SW3, 7,
		     LS2010_EMMC_CORE_CLK_DIV0_DIV2, 2,
		     LS2010_EMMC_CORE_CLK_CG0, NULL),
	[15] = _MDGR(LS2010_EMMC_TM_CLK_DEGLITCH_SW3, 7,
		     LS2010_EMMC_TM_CLK_DIV0_DIV8, 8,
		     LS2010_EMMC_TM_CLK_CG0, NULL),
	[16] = _MCG(0x08, 9, 0x10),
	[17] = _MG_P(0x04, "clk_bpll_250m"),
	[18] = _MCG(0x1c, 9, 0x24),
	[19] = _MG_P(0x18, "clk_bpll_250m"),
	[20] = _MCG(0x108, 7, 0x10c),
	[21] = _MCG(0x28, 5, 0x30),
	[22] = _MCG(0x40, 5, 0x48),
	[23] = _MCG(0x34, 5, 0x3c),
	[24] = _MCG(0x4c, 5, 0x54),
	[25] = _MCG(0x64, 5, 0x6c),
	[26] = _MCG(0x58, 5, 0x60),
};

static const char * const lpc0_parents[] = {
	"clk_bpll_40m", "clk_bpll_50m", "clk_bpll_66m", "pad_lpc0_clk_int_i",
};

static const char * const lpc1_parents[] = {
	"clk_bpll_40m", "clk_bpll_50m", "clk_bpll_66m", "pad_lpc1_clk_int_i",
};

static const char * const ltpi0_scm_parents[] = {
	"clk_cpll_120m", "clk_bpll_200m",
};

static const char * const ltpi0_hpm_parents[] = {
	"clk_cpll_120m", "clk_bpll_200m",
};

static const char * const ltpi1_scm_parents[] = {
	"clk_cpll_120m", "clk_bpll_200m",
};

static const char * const ltpi1_hpm_parents[] = {
	"clk_cpll_120m", "clk_bpll_200m",
};

static const char * const otp_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m",
};

static const char * const sd_cclk_tx_parents[] = {
	"clk_xtal_25m", "clk_cpll_200m",
};

static const char * const sgeth0_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth0_pipe_clk",
};

static const char * const sgeth0_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth0_rx_clk",
};

static const char * const sgeth0_125_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth0_pipe_clk",
};

static const char * const sgeth0_125_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth0_rx_clk",
};

static const char * const sgeth1_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth1_pipe_clk",
};

static const char * const sgeth1_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth1_rx_clk",
};

static const char * const sgeth1_125_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth1_pipe_clk",
};

static const char * const sgeth1_125_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth1_rx_clk",
};

static const char * const sgeth2_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth2_pipe_clk",
};

static const char * const sgeth2_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth2_rx_clk",
};

static const char * const sgeth2_125_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth2_pipe_clk",
};

static const char * const sgeth2_125_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth2_rx_clk",
};

static const char * const eth0_rmii_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m", "pad_eth0_rmii_rclki_i",
};

static const char * const eth1_rmii_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m", "pad_eth1_rmii_rclki_i",
};

static const char * const eth0_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_125m", "pad_eth0_rmii_rclki_i",
};

static const char * const eth1_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_125m", "pad_eth1_rmii_rclki_i",
};

static const char * const eth0_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_100m", "clk_bpll_125m", "pad_eth0_rmii_rclki_i",
};

static const char * const eth1_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_100m", "clk_bpll_125m", "pad_eth1_rmii_rclki_i",
};

static const char * const sd_core_parents[] = {
	"clk_xtal_25m", "clk_bpll_125m", "clk_cpll_200m",
};

static const char * const sd_cclk_rx_parents[] = {
	"clk_xtal_25m", "clk_cpll_200m", "pad_sd_clk_i",
};

static const char * const sd_tm_parents[] = {
	"clk_bpll_20m", "clk_xtal_25m", "clk_bpll_50m",
};

static const char * const emmc_core_parents[] = {
	"clk_xtal_25m", "clk_bpll_125m", "clk_cpll_200m",
};

static const char * const emmc_tm_parents[] = {
	"clk_bpll_20m", "clk_xtal_25m", "clk_bpll_50m",
};

static const char * const emmc_cclk_rx_parents[] = {
	"clk_xtal_25m", "clk_cpll_200m", "pad_emmc_sd_clk_i",
};

static const char * const emmc_cclk_tx_parents[] = {
	"clk_xtal_25m", "clk_cpll_200m",
};

static const char * const phy_lnk_parents[] = {
	"clk_xtal_25m", "clk_cpll_300m", "phy_lnk_clk",
};

static const char * const vp0_int_parents[] = {
	"clk_bpll_166m", "clk_cpll_200m",
};

static const char * const vp1_int_parents[] = {
	"clk_bpll_166m", "clk_cpll_200m",
};

static const char * const vp0_vdac_parents[] = {
	"clk_xtal_25m", "clk_vpll_div0",
};

static const char * const vp1_vdac_parents[] = {
	"clk_xtal_25m", "clk_vpll_div0",
};

static const char * const vp0_out_parents[] = {
	"clk_xtal_25m", "clk_vpll_div0",
};

static const char * const vp1_out_parents[] = {
	"clk_xtal_25m", "clk_vpll_div0",
};

static const char * const ddrmc_parents[] = {
	"clk_xtal_25m", "clk_cpll_600m", "clk_dpll_666m", "clk_dpll_800m",
};

static const char * const ddrmc_d2_parents[] = {
	"clk_xtal_25m", "clk_cpll_600m", "clk_dpll_666m", "clk_dpll_800m",
};

static const char * const ddrphy_1x_in_parents[] = {
	"clk_xtal_25m", "clk_cpll_600m", "clk_dpll_666m", "clk_dpll_800m",
};

static const char * const ddrmc_ref_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m",
};

static const char * const ddrphy_4x_in_parents[] = {
	"clk_xtal_25m", "clk_cpll_600m", "clk_dpll_666m", "clk_dpll_800m",
};

static const char * const pcie0_aux_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m", "clk_bpll_250m", "phy_pcie0_pclk",
};

static const char * const pcie1_aux_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m", "clk_bpll_250m", "phy_pcie1_pclk",
};

static const char * const pcie2_aux_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m", "clk_bpll_250m", "phy_pcie2_pclk",
};

static const char * const * const ls2010_cpu0_mux_parents[] = {
	[24] = lpc0_parents,
	[25] = lpc1_parents,
	[26] = ltpi0_hpm_parents,
	[27] = ltpi0_scm_parents,
	[28] = ltpi1_hpm_parents,
	[29] = ltpi1_scm_parents,
	[30] = otp_parents,
	[32] = sd_cclk_rx_parents,
	[33] = sd_cclk_tx_parents,
	[34] = sd_core_parents,
	[35] = sd_tm_parents,
};

static const u8 ls2010_cpu0_mux_num_parents[] = {
	[24] = ARRAY_SIZE(lpc0_parents),
	[25] = ARRAY_SIZE(lpc1_parents),
	[26] = ARRAY_SIZE(ltpi0_hpm_parents),
	[27] = ARRAY_SIZE(ltpi0_scm_parents),
	[28] = ARRAY_SIZE(ltpi1_hpm_parents),
	[29] = ARRAY_SIZE(ltpi1_scm_parents),
	[30] = ARRAY_SIZE(otp_parents),
	[32] = ARRAY_SIZE(sd_cclk_rx_parents),
	[33] = ARRAY_SIZE(sd_cclk_tx_parents),
	[34] = ARRAY_SIZE(sd_core_parents),
	[35] = ARRAY_SIZE(sd_tm_parents),
};

static const char * const * const ls2010_cpu1_mux_parents[] = {
	[2] = sgeth0_125_rx_parents,
	[3] = sgeth0_125_tx_parents,
	[4] = sgeth0_rx_parents,
	[5] = sgeth0_tx_parents,
	[10] = pcie2_aux_parents,
};

static const u8 ls2010_cpu1_mux_num_parents[] = {
	[2] = ARRAY_SIZE(sgeth0_125_rx_parents),
	[3] = ARRAY_SIZE(sgeth0_125_tx_parents),
	[4] = ARRAY_SIZE(sgeth0_rx_parents),
	[5] = ARRAY_SIZE(sgeth0_tx_parents),
	[10] = ARRAY_SIZE(pcie2_aux_parents),
};

static const char * const * const ls2010_ddr_mux_parents[] = {
	[1] = ddrmc_parents,
	[2] = ddrmc_d2_parents,
	[3] = ddrmc_ref_parents,
	[4] = ddrphy_1x_in_parents,
	[5] = ddrphy_4x_in_parents,
};

static const u8 ls2010_ddr_mux_num_parents[] = {
	[1] = ARRAY_SIZE(ddrmc_parents),
	[2] = ARRAY_SIZE(ddrmc_d2_parents),
	[3] = ARRAY_SIZE(ddrmc_ref_parents),
	[4] = ARRAY_SIZE(ddrphy_1x_in_parents),
	[5] = ARRAY_SIZE(ddrphy_4x_in_parents),
};

static const char * const * const ls2010_periph_mux_parents[] = {
	[2]  = eth0_rmii_parents,
	[3]  = eth0_rx_parents,
	[4]  = eth0_tx_parents,
	[5]  = eth1_rmii_parents,
	[6]  = eth1_rx_parents,
	[7]  = eth1_tx_parents,
};

static const u8 ls2010_periph_mux_num_parents[] = {
	[2]  = ARRAY_SIZE(eth0_rmii_parents),
	[3]  = ARRAY_SIZE(eth0_rx_parents),
	[4]  = ARRAY_SIZE(eth0_tx_parents),
	[5]  = ARRAY_SIZE(eth1_rmii_parents),
	[6]  = ARRAY_SIZE(eth1_rx_parents),
	[7]  = ARRAY_SIZE(eth1_tx_parents),
};

static const char * const * const ls2010_pipe_mux_parents[] = {
	[4]  = sgeth1_125_rx_parents,
	[5]  = sgeth1_125_tx_parents,
	[6]  = sgeth1_rx_parents,
	[7]  = sgeth1_tx_parents,
	[8]  = sgeth2_125_rx_parents,
	[9]  = sgeth2_125_tx_parents,
	[10] = sgeth2_rx_parents,
	[11] = sgeth2_tx_parents,
	[12] = emmc_cclk_rx_parents,
	[13] = emmc_cclk_tx_parents,
	[14] = emmc_core_parents,
	[15] = emmc_tm_parents,
	[16] = pcie0_aux_parents,
	[18] = pcie1_aux_parents,
	[20] = phy_lnk_parents,
	[21] = vp0_int_parents,
	[22] = vp0_out_parents,
	[23] = vp0_vdac_parents,
	[24] = vp1_int_parents,
	[25] = vp1_out_parents,
	[26] = vp1_vdac_parents,
};

static const u8 ls2010_pipe_mux_num_parents[] = {
	[4]  = ARRAY_SIZE(sgeth1_125_rx_parents),
	[5]  = ARRAY_SIZE(sgeth1_125_tx_parents),
	[6]  = ARRAY_SIZE(sgeth1_rx_parents),
	[7]  = ARRAY_SIZE(sgeth1_tx_parents),
	[8]  = ARRAY_SIZE(sgeth2_125_rx_parents),
	[9]  = ARRAY_SIZE(sgeth2_125_tx_parents),
	[10] = ARRAY_SIZE(sgeth2_rx_parents),
	[11] = ARRAY_SIZE(sgeth2_tx_parents),
	[12] = ARRAY_SIZE(emmc_cclk_rx_parents),
	[13] = ARRAY_SIZE(emmc_cclk_tx_parents),
	[14] = ARRAY_SIZE(emmc_core_parents),
	[15] = ARRAY_SIZE(emmc_tm_parents),
	[16] = ARRAY_SIZE(pcie0_aux_parents),
	[18] = ARRAY_SIZE(pcie1_aux_parents),
	[20] = ARRAY_SIZE(phy_lnk_parents),
	[21] = ARRAY_SIZE(vp0_int_parents),
	[22] = ARRAY_SIZE(vp0_out_parents),
	[23] = ARRAY_SIZE(vp0_vdac_parents),
	[24] = ARRAY_SIZE(vp1_int_parents),
	[25] = ARRAY_SIZE(vp1_out_parents),
	[26] = ARRAY_SIZE(vp1_vdac_parents),
};

static const struct {
	const char *name;
	unsigned int div;
} ls2010_bpll_outputs[] = {
	{ "clk_bpll_1000m", 4   },
	{ "clk_bpll_500m",  8   },
	{ "clk_bpll_333m",  12  },
	{ "clk_bpll_250m",  16  },
	{ "clk_bpll_200m",  20  },
	{ "clk_bpll_166m",  24  },
	{ "clk_bpll_125m",  32  },
	{ "clk_bpll_100m",  40  },
	{ "clk_bpll_66m",   60  },
	{ "clk_bpll_50m",   80  },
	{ "clk_bpll_40m",   100 },
	{ "clk_bpll_20m",   200 },
};

static const struct {
	const char *name;
	unsigned long rate;
} ls2010_apll_outputs[] = {
	{ "clk_apll_800m", 800 * LS2010_HZ_PER_MHZ },
};

static const struct {
	const char *name;
	unsigned long rate;
} ls2010_cpll_outputs[] = {
	{ "clk_cpll_1200m", 1200 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_600m",  600 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_500m",  500 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_400m",  400 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_300m",  300 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_250m",  250 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_200m",  200 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_150m",  150 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_120m",  120 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_100m",  100 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_80m",   80 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_60m",   60 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_40m",   40 * LS2010_HZ_PER_MHZ },
	{ "clk_cpll_32k",   LS2010_CLK_32K },
	{ "clk_cpll_24m",   24 * LS2010_HZ_PER_MHZ },
};

static const struct {
	const char *name;
	unsigned long rate;
} ls2010_dpll_outputs[] = {
	{ "clk_dpll_800m",  800 * LS2010_HZ_PER_MHZ },
	{ "clk_dpll_666m",  667 * LS2010_HZ_PER_MHZ },
	{ "clk_dpll_600m",  600 * LS2010_HZ_PER_MHZ },
	{ "clk_dpll_400m",  400 * LS2010_HZ_PER_MHZ },
	{ "clk_dpll_300m",  300 * LS2010_HZ_PER_MHZ },
	{ "clk_dpll_200m",  200 * LS2010_HZ_PER_MHZ },
	{ "clk_dpll_150m",  150 * LS2010_HZ_PER_MHZ },
	{ "clk_dpll_120m",  120 * LS2010_HZ_PER_MHZ },
	{ "clk_dpll_100m",  100 * LS2010_HZ_PER_MHZ },
	{ "clk_dpll_80m",   80 * LS2010_HZ_PER_MHZ },
	{ "clk_dpll_60m",   60 * LS2010_HZ_PER_MHZ },
	{ "clk_dpll_40m",   40 * LS2010_HZ_PER_MHZ },
	{ "clk_dpll_32k",   LS2010_CLK_32K },
	{ "clk_dpll_24m",   24 * LS2010_HZ_PER_MHZ },
};

static const struct {
	const char *name;
	unsigned long rate;
} ls2010_vpll_outputs[] = {
	{ "clk_vpll_div0", 1000 * LS2010_HZ_PER_MHZ },
};

static const struct {
	const char *name;
	unsigned long rate;
} ls2010_pll_vcos[] = {
	{ "apll_vco", 1600 * LS2010_HZ_PER_MHZ },
	{ "bpll_vco", 4000 * LS2010_HZ_PER_MHZ },
	{ "cpll_vco", 2400 * LS2010_HZ_PER_MHZ },
	{ "dpll_vco", 1600 * LS2010_HZ_PER_MHZ },
	{ "vpll_vco", 4000 * LS2010_HZ_PER_MHZ },
};

#define LS2010_TRACKED_CLKS_MAX		512

struct ls2010_tracked_clk {
	const char *name;
	struct clk *clk;
};

static struct ls2010_tracked_clk ls2010_tracked_clks[LS2010_TRACKED_CLKS_MAX];
static unsigned int ls2010_tracked_clk_count;

static struct clk *ls2010_lookup_tracked_clk(const char *name)
{
	unsigned int i;

	for (i = 0; i < ls2010_tracked_clk_count; i++) {
		if (!strcmp(ls2010_tracked_clks[i].name, name)) {
			return ls2010_tracked_clks[i].clk;
		}
	}

	return NULL;
}

static int ls2010_track_clk(const char *name, struct clk *clk)
{
	if (ls2010_lookup_tracked_clk(name)) {
		return 0;
	}
	if (ls2010_tracked_clk_count >= ARRAY_SIZE(ls2010_tracked_clks)) {
		return -ENOSPC;
	}

	ls2010_tracked_clks[ls2010_tracked_clk_count].name = name;
	ls2010_tracked_clks[ls2010_tracked_clk_count].clk = clk;
	ls2010_tracked_clk_count++;
	return 0;
}

static int ls2010_add_fixed_clk(const char *name, unsigned long rate)
{
	struct clk *c;

	if (ls2010_lookup_tracked_clk(name)) {
		return 0;
	}

	c = clk_register_fixed_rate(NULL, name, rate);
	if (IS_ERR(c)) {
		return PTR_ERR(c);
	}

	return ls2010_track_clk(name, c);
}

static int ls2010_add_factor_clk(const char *name, const char *parent,
				 unsigned int div)
{
	struct clk *c;

	if (ls2010_lookup_tracked_clk(name)) {
		return 0;
	}

	c = clk_register_fixed_factor(NULL, name, parent, 0, 1, div);
	if (IS_ERR(c)) {
		return PTR_ERR(c);
	}

	return ls2010_track_clk(name, c);
}

static int ls2010_register_pll_outputs(void)
{
	unsigned int i;
	int ret;

	ret = ls2010_add_fixed_clk("clk_xtal_25m", 25000000);
	if (ret) {
		return ret;
	}

	ret = ls2010_add_fixed_clk("pad_emmc_sd_clk_i", 25000000);
	if (ret) {
		return ret;
	}
	ret = ls2010_add_fixed_clk("pad_eth0_rmii_rclki_i",
				   125 * LS2010_HZ_PER_MHZ);
	if (ret) {
		return ret;
	}
	ret = ls2010_add_fixed_clk("pad_eth1_rmii_rclki_i",
				   125 * LS2010_HZ_PER_MHZ);
	if (ret) {
		return ret;
	}
	ret = ls2010_add_fixed_clk("sgeth0_pipe_clk", 125 * LS2010_HZ_PER_MHZ);
	if (ret) {
		return ret;
	}
	ret = ls2010_add_fixed_clk("sgeth0_rx_clk", 125 * LS2010_HZ_PER_MHZ);
	if (ret) {
		return ret;
	}
	ret = ls2010_add_fixed_clk("sgeth1_pipe_clk", 125 * LS2010_HZ_PER_MHZ);
	if (ret) {
		return ret;
	}
	ret = ls2010_add_fixed_clk("sgeth1_rx_clk", 125 * LS2010_HZ_PER_MHZ);
	if (ret) {
		return ret;
	}
	ret = ls2010_add_fixed_clk("sgeth2_pipe_clk", 125 * LS2010_HZ_PER_MHZ);
	if (ret) {
		return ret;
	}
	ret = ls2010_add_fixed_clk("sgeth2_rx_clk", 125 * LS2010_HZ_PER_MHZ);
	if (ret) {
		return ret;
	}

	for (i = 0; i < ARRAY_SIZE(ls2010_pll_vcos); i++) {
		ret = ls2010_add_fixed_clk(ls2010_pll_vcos[i].name,
					   ls2010_pll_vcos[i].rate);
		if (ret) {
			return ret;
		}
	}

	for (i = 0; i < ARRAY_SIZE(ls2010_bpll_outputs); i++) {
		ret = ls2010_add_factor_clk(ls2010_bpll_outputs[i].name,
					    "bpll_vco",
					    ls2010_bpll_outputs[i].div);
		if (ret) {
			return ret;
		}
	}

	for (i = 0; i < ARRAY_SIZE(ls2010_apll_outputs); i++) {
		ret = ls2010_add_fixed_clk(ls2010_apll_outputs[i].name,
					   ls2010_apll_outputs[i].rate);
		if (ret) {
			return ret;
		}
	}

	for (i = 0; i < ARRAY_SIZE(ls2010_cpll_outputs); i++) {
		ret = ls2010_add_fixed_clk(ls2010_cpll_outputs[i].name,
					   ls2010_cpll_outputs[i].rate);
		if (ret) {
			return ret;
		}
	}

	for (i = 0; i < ARRAY_SIZE(ls2010_dpll_outputs); i++) {
		ret = ls2010_add_fixed_clk(ls2010_dpll_outputs[i].name,
					   ls2010_dpll_outputs[i].rate);
		if (ret) {
			return ret;
		}
	}

	for (i = 0; i < ARRAY_SIZE(ls2010_vpll_outputs); i++) {
		ret = ls2010_add_fixed_clk(ls2010_vpll_outputs[i].name,
					   ls2010_vpll_outputs[i].rate);
		if (ret) {
			return ret;
		}
	}

	return 0;
}

static char *ls2010_clk_alloc_name(const char *name, const char *suffix)
{
	size_t len = strlen(name) + strlen(suffix) + 1;
	char *buf = malloc(len);

	if (!buf) {
		return NULL;
	}

	snprintf(buf, len, "%s%s", name, suffix);
	return buf;
}

static int ls2010_register_clock(struct ls2010_clk_priv *priv,
				 const struct ls2010_clk_info *info,
				 const struct ls2010_clk_reg_map *rmap,
				 const char * const *mux_parents,
				 u8 mux_num_parents)
{
	const char *name = info->name;
	unsigned long global_id;
	struct clk *c;
	char *mux_name = NULL;
	char *div_name = NULL;
	const char *mname;
	const char *parent = NULL;
	bool names_published = false;
	int ret;

	global_id = ls2010_id_trans(priv->domain->domain_idx, info->id);

	if (info->gate_reg_offset) {
		c = clk_register_gate(NULL, name, info->parent_name,
				      CLK_SET_RATE_PARENT,
				      (info->gate_on_base ?
				       priv->base : priv->gate_base) +
				      info->gate_reg_offset,
				      info->gate_bit_idx, 0, NULL);
		if (IS_ERR(c)) {
			return PTR_ERR(c);
		}
		ret = ls2010_track_clk(name, c);
		if (ret) {
			return ret;
		}
		clk_dm(global_id, c);
		return 0;
	}

	if (rmap->mux_width) {
		bool has_div = rmap->div_width;
		bool has_gate = rmap->cg_off;
		bool need_suffix = has_div || has_gate;

		if (need_suffix) {
			mux_name = ls2010_clk_alloc_name(name, "_mux");
			if (!mux_name) {
				return -ENOMEM;
			}
			mname = mux_name;
		} else {
			mname = name;
		}

		c = clk_register_mux(NULL, mname, mux_parents,
				     mux_num_parents, 0,
				     priv->base + rmap->mux_off, 0,
				     rmap->mux_width, CLK_MUX_INDEX_BIT);
		if (IS_ERR(c)) {
			ret = PTR_ERR(c);
			goto err_free_names;
		}
		if (need_suffix) {
			names_published = true;
		}

		if (!need_suffix) {
			ret = ls2010_track_clk(name, c);
			if (ret) {
				return ret;
			}
			clk_dm(global_id, c);
			return 0;
		}

		parent = mux_name;

		if (has_div) {
			div_name = ls2010_clk_alloc_name(name, "_div");
			if (!div_name) {
				ret = -ENOMEM;
				goto err_free_names;
			}
			c = clk_register_divider(NULL, div_name, parent, 0,
						 priv->base + rmap->div_off,
						 0, rmap->div_width,
						 0);
			if (IS_ERR(c)) {
				ret = PTR_ERR(c);
				goto err_free_names;
			}

			if (!has_gate) {
				ret = ls2010_track_clk(name, c);
				if (ret) {
					return ret;
				}
				clk_dm(global_id, c);
				return 0;
			}
			parent = div_name;
		}

		if (has_gate) {
			c = clk_register_gate(NULL, name, parent,
					      CLK_SET_RATE_PARENT,
					      priv->base + rmap->cg_off,
					      0, 0, NULL);
			if (IS_ERR(c)) {
				ret = PTR_ERR(c);
				goto err_free_names;
			}
			ret = ls2010_track_clk(name, c);
			if (ret) {
				return ret;
			}
			clk_dm(global_id, c);
			return 0;
		}
	} else if (rmap->div_width) {
		const char *div_parent = rmap->parent_name;

		if (rmap->cg_off) {
			div_name = ls2010_clk_alloc_name(name, "_div");
			if (!div_name) {
				ret = -ENOMEM;
				goto err_free_names;
			}
			c = clk_register_divider(NULL, div_name, div_parent, 0,
						 priv->base + rmap->div_off,
						 0, rmap->div_width,
						 0);
			if (IS_ERR(c)) {
				ret = PTR_ERR(c);
				goto err_free_names;
			}
			names_published = true;

			c = clk_register_gate(NULL, name, div_name,
					      CLK_SET_RATE_PARENT,
					      priv->base + rmap->cg_off,
					      0, 0, NULL);
			if (IS_ERR(c)) {
				return PTR_ERR(c);
			}
			ret = ls2010_track_clk(name, c);
			if (ret) {
				return ret;
			}
			clk_dm(global_id, c);
			return 0;
		}

		c = clk_register_divider(NULL, name, div_parent, 0,
					 priv->base + rmap->div_off,
					 0, rmap->div_width,
					 0);
		if (IS_ERR(c)) {
			return PTR_ERR(c);
		}
		ret = ls2010_track_clk(name, c);
		if (ret) {
			return ret;
		}
		clk_dm(global_id, c);
		return 0;
	} else if (rmap->cg_off) {
		c = clk_register_gate(NULL, name, rmap->parent_name,
				      CLK_SET_RATE_PARENT,
				      priv->base + rmap->cg_off,
				      0, 0, NULL);
		if (IS_ERR(c)) {
			return PTR_ERR(c);
		}
		ret = ls2010_track_clk(name, c);
		if (ret) {
			return ret;
		}
		clk_dm(global_id, c);
		return 0;
	} else {
		c = clk_register_fixed_rate(NULL, name, info->fixed_rate);
		if (IS_ERR(c)) {
			return PTR_ERR(c);
		}
		ret = ls2010_track_clk(name, c);
		if (ret) {
			return ret;
		}
		clk_dm(global_id, c);
		return 0;
	}

	return 0;

err_free_names:
	/* U-Boot device_bind stores name pointers without copying them, so a
	 * name referenced by an already registered clock must stay allocated.
	 */
	if (!names_published) {
		free(mux_name);
		free(div_name);
	}
	return ret;
}

static int ls2010_domain_init(struct udevice *dev)
{
	struct ls2010_clk_priv *priv = dev_get_priv(dev);
	const struct ls2010_clk_domain_data *domain = priv->domain;
	const struct ls2010_clk_reg_map *reg_map = priv->reg_map;
	const char * const * const *mux_parents_tbl = NULL;
	const u8 *mux_num_parents_tbl = NULL;
	unsigned int i;
	int ret;

	switch (domain->domain_idx) {
	case LS2010_DOMAIN_CPU0:
		mux_parents_tbl = ls2010_cpu0_mux_parents;
		mux_num_parents_tbl = ls2010_cpu0_mux_num_parents;
		break;
	case LS2010_DOMAIN_CPU1:
		mux_parents_tbl = ls2010_cpu1_mux_parents;
		mux_num_parents_tbl = ls2010_cpu1_mux_num_parents;
		break;
	case LS2010_DOMAIN_DDR:
		mux_parents_tbl = ls2010_ddr_mux_parents;
		mux_num_parents_tbl = ls2010_ddr_mux_num_parents;
		break;
	case LS2010_DOMAIN_PERIPH:
		mux_parents_tbl = ls2010_periph_mux_parents;
		mux_num_parents_tbl = ls2010_periph_mux_num_parents;
		break;
	case LS2010_DOMAIN_PIPE:
		mux_parents_tbl = ls2010_pipe_mux_parents;
		mux_num_parents_tbl = ls2010_pipe_mux_num_parents;
		break;
	}

	ret = ls2010_register_pll_outputs();
	if (ret) {
		return ret;
	}

	for (i = 0; i < domain->nr_clks; i++) {
		const struct ls2010_clk_info *clk = &domain->clk_info[i];
		const struct ls2010_clk_reg_map *rmap;
		const char * const *mparents = NULL;
		u8 mnum = 0;

		if (!clk->name || (clk->flags & LS2010_CLK_SKIP)) {
			continue;
		}

		if (ls2010_lookup_tracked_clk(clk->name)) {
			continue;
		}

		rmap = (reg_map && i < priv->reg_map_count) ?
		       &reg_map[i] : NULL;

		if (rmap && rmap->mux_width && mux_parents_tbl) {
			mparents = mux_parents_tbl[i];
			mnum = mux_num_parents_tbl ?
			       mux_num_parents_tbl[i] : 0;
		}

		if (!rmap) {

			unsigned long gid;
			struct clk *c;

			gid = ls2010_id_trans(domain->domain_idx, clk->id);
			c = clk_register_fixed_rate(NULL, clk->name,
						    clk->fixed_rate);
			if (IS_ERR(c)) {
				return PTR_ERR(c);
			}
			ret = ls2010_track_clk(clk->name, c);
			if (ret) {
				return ret;
			}
			clk_dm(gid, c);
			continue;
		}

		ret = ls2010_register_clock(priv, clk, rmap,
					    mparents, mnum);
		if (ret) {
			debug("LS2010 %s: failed to register clk %u (%s): %d\n",
			      domain->name, clk->id, clk->name, ret);
			return ret;
		}
	}

	if (domain->domain_idx == LS2010_DOMAIN_PIPE &&
	    priv->subgate_base) {
		struct clk *c;

		if (!ls2010_lookup_tracked_clk("emmc_axi_clk")) {
			c = clk_register_gate(NULL, "emmc_axi_clk", "pipe_axi_clk",
					      CLK_SET_RATE_PARENT,
					      priv->subgate_base +
					      priv->subgate_axi_off, 16, 0,
					      NULL);
			if (IS_ERR(c)) {
				return PTR_ERR(c);
			}
			ret = ls2010_track_clk("emmc_axi_clk", c);
			if (ret) {
				return ret;
			}
			clk_dm(LS2010_PIPE_ID_TRANS(LS2010_CLK_PIPE_EMMC_AXI), c);
		}

		if (!ls2010_lookup_tracked_clk("emmc_ahb_clk")) {
			c = clk_register_gate(NULL, "emmc_ahb_clk", "pipe_ahb_clk",
					      CLK_SET_RATE_PARENT,
					      priv->subgate_base +
					      priv->subgate_ahb_off, 12, 0,
					      NULL);
			if (IS_ERR(c)) {
				return PTR_ERR(c);
			}
			ret = ls2010_track_clk("emmc_ahb_clk", c);
			if (ret) {
				return ret;
			}
			clk_dm(LS2010_PIPE_ID_TRANS(LS2010_CLK_PIPE_EMMC_AHB), c);
		}
	}

	return 0;
}

static int ls2010_clk_probe(struct udevice *dev)
{
	struct ls2010_clk_priv *priv = dev_get_priv(dev);
	const struct ls2010_clk_domain_data *domain;

	domain = (const void *)dev_get_driver_data(dev);
	if (!domain) {
		return -ENODEV;
	}

	priv->domain = domain;
	priv->base = dev_read_addr_name_ptr(dev, "base");
	if (!priv->base) {
		log_err("clk-ls2010: missing base reg\n");
		return -EINVAL;
	}

	priv->subgate_base = dev_read_addr_name_ptr(dev, "subgate");
	if (domain->gate_base_index) {
		if (!priv->subgate_base) {
			log_err("clk-ls2010: missing subgate reg\n");
			return -EINVAL;
		}
		priv->gate_base = priv->subgate_base + domain->gate_base_offset;
	} else {
		priv->gate_base = priv->base + domain->gate_base_offset;
	}

	priv->subgate_axi_off = LS2010_PIPE_SYS_CFG_REG1;
	priv->subgate_ahb_off = LS2010_PIPE_SYS_CFG_REG3;

	if (domain->domain_idx == LS2010_DOMAIN_PIPE &&
	    priv->subgate_base) {
		u32 lock = readl(priv->base + LS2010_PIPE_SYS_CFG_LOCK);

		if (lock & LS2010_PIPE_SYS_CFG_LOCKED) {
			log_info("clk-ls2010: eMMC sub-gates via pipe_sys_cfg (lock=1)\n");
			priv->subgate_base = priv->base;
			priv->subgate_axi_off = LS2010_PIPE_SYS_CFG_REG1_LOCK;
			priv->subgate_ahb_off = LS2010_PIPE_SYS_CFG_REG3_LOCK;
		}
	}

	switch (domain->domain_idx) {
	case LS2010_DOMAIN_CPU0:
		priv->reg_map = ls2010_cpu0_reg_map;
		priv->reg_map_count = ARRAY_SIZE(ls2010_cpu0_reg_map);
		break;
	case LS2010_DOMAIN_CPU1:
		priv->reg_map = ls2010_cpu1_reg_map;
		priv->reg_map_count = ARRAY_SIZE(ls2010_cpu1_reg_map);
		break;
	case LS2010_DOMAIN_DDR:
		priv->reg_map = ls2010_ddr_reg_map;
		priv->reg_map_count = ARRAY_SIZE(ls2010_ddr_reg_map);
		break;
	case LS2010_DOMAIN_PERIPH:
		priv->reg_map = ls2010_periph_reg_map;
		priv->reg_map_count = ARRAY_SIZE(ls2010_periph_reg_map);
		break;
	case LS2010_DOMAIN_PIPE:
		priv->reg_map = ls2010_pipe_reg_map;
		priv->reg_map_count = ARRAY_SIZE(ls2010_pipe_reg_map);
		break;
	default:
		return -ENODEV;
	}

	/* CCF has no unregister; clock registration is idempotent across probes. */
	return ls2010_domain_init(dev);
}

static int ls2010_clk_of_xlate(struct clk *clk,
			       struct ofnode_phandle_args *args)
{
	struct udevice *dev = clk->dev;
	struct ls2010_clk_priv *priv = dev_get_priv(dev);
	unsigned int id;

	if (args->args_count > 1) {
		debug("Invalid args_count: %d\n", args->args_count);
		return -EINVAL;
	}

	id = args->args_count ? args->args[0] : 0;

	if (id >= priv->domain->nr_ids) {
		debug("%s: ID %u out of range for domain %s (max %u)\n",
		      __func__, id, priv->domain->name,
		      priv->domain->nr_ids - 1);
		return -EINVAL;
	}

	clk->id = CLK_ID(clk->dev,
			 ls2010_id_trans(priv->domain->domain_idx, id));
	clk->data = 0;
	return 0;
}

int ls2010_clk_mux_set_parent(struct clk *clk, const char *parent_name)
{
	struct clk *c;
	struct clk *pclk;
	const struct clk_ops *ops;
	int ret;

	ret = clk_get_by_id(clk->id, &c);
	if (ret) {
		return ret;
	}

	while (c && c->dev) {
		ops = (const struct clk_ops *)device_get_ops(c->dev);
		if (ops && ops->set_parent) {
			break;
		}
		c = c->dev->parent ? dev_get_clk_ptr(c->dev->parent) : NULL;
	}
	if (!c || !c->dev) {
		return -ENODEV;
	}

	pclk = ls2010_lookup_tracked_clk(parent_name);
	if (!pclk) {
		return -ENODEV;
	}

	ret = clk_set_parent(c, pclk);
	if (ret) {
		return ret;
	}

	c->rate = 0;
	return 0;
}



static ulong ls2010_ccf_clk_set_rate(struct clk *clk, unsigned long rate)
{
	struct clk *c;
	int err = clk_get_by_id(clk->id, &c);

	if (err) {
		return err;
	}

	while (c && c->dev) {
		const struct clk_ops *ops = device_get_ops(c->dev);

		if (!ops) {
			return -ENOSYS;
		}
		if (ops->set_rate) {
			return clk_set_rate(c, rate);
		}
		c = c->dev->parent ? dev_get_clk_ptr(c->dev->parent) : NULL;
	}

	return -ENOSYS;
}

static const struct clk_ops ls2010_clk_ops = {
	.get_rate  = ccf_clk_get_rate,
	.set_rate  = ls2010_ccf_clk_set_rate,
	.set_parent = ccf_clk_set_parent,
	.enable    = ccf_clk_enable,
	.disable   = ccf_clk_disable,
	.of_xlate  = ls2010_clk_of_xlate,
};

static const struct udevice_id ls2010_cpu0_clk_ids[] = {
	{ .compatible = "linkedsemi,ls2010-cpu0-clk",
	  .data = (ulong)&ls2010_cpu0_data },
	{ }
};

U_BOOT_DRIVER(linkedsemi_ls2010_cpu0_clk) = {
	.name = "linkedsemi_ls2010_cpu0_clk",
	.id = UCLASS_CLK,
	.of_match = ls2010_cpu0_clk_ids,
	.probe = ls2010_clk_probe,
	.ops = &ls2010_clk_ops,
	.priv_auto = sizeof(struct ls2010_clk_priv),
};

static const struct udevice_id ls2010_cpu1_clk_ids[] = {
	{ .compatible = "linkedsemi,ls2010-cpu1-clk",
	  .data = (ulong)&ls2010_cpu1_data },
	{ }
};

U_BOOT_DRIVER(linkedsemi_ls2010_cpu1_clk) = {
	.name = "linkedsemi_ls2010_cpu1_clk",
	.id = UCLASS_CLK,
	.of_match = ls2010_cpu1_clk_ids,
	.probe = ls2010_clk_probe,
	.ops = &ls2010_clk_ops,
	.priv_auto = sizeof(struct ls2010_clk_priv),
};

static const struct udevice_id ls2010_ddr_clk_ids[] = {
	{ .compatible = "linkedsemi,ls2010-ddr-clk",
	  .data = (ulong)&ls2010_ddr_data },
	{ }
};

U_BOOT_DRIVER(linkedsemi_ls2010_ddr_clk) = {
	.name = "linkedsemi_ls2010_ddr_clk",
	.id = UCLASS_CLK,
	.of_match = ls2010_ddr_clk_ids,
	.probe = ls2010_clk_probe,
	.ops = &ls2010_clk_ops,
	.priv_auto = sizeof(struct ls2010_clk_priv),
};

static const struct udevice_id ls2010_periph_clk_ids[] = {
	{ .compatible = "linkedsemi,ls2010-periph-clk",
	  .data = (ulong)&ls2010_periph_data },
	{ }
};

U_BOOT_DRIVER(linkedsemi_ls2010_periph_clk) = {
	.name = "linkedsemi_ls2010_periph_clk",
	.id = UCLASS_CLK,
	.of_match = ls2010_periph_clk_ids,
	.probe = ls2010_clk_probe,
	.ops = &ls2010_clk_ops,
	.priv_auto = sizeof(struct ls2010_clk_priv),
};

static const struct udevice_id ls2010_pipe_clk_ids[] = {
	{ .compatible = "linkedsemi,ls2010-pipe-clk",
	  .data = (ulong)&ls2010_pipe_data },
	{ }
};

U_BOOT_DRIVER(linkedsemi_ls2010_pipe_clk) = {
	.name = "linkedsemi_ls2010_pipe_clk",
	.id = UCLASS_CLK,
	.of_match = ls2010_pipe_clk_ids,
	.probe = ls2010_clk_probe,
	.ops = &ls2010_clk_ops,
	.priv_auto = sizeof(struct ls2010_clk_priv),
};
