// SPDX-License-Identifier: GPL-2.0
#include <asm/io.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <dm/pinctrl.h>
#include <linux/err.h>
#include <regmap.h>
#include <syscon.h>
#include <linux/bitops.h>
#include <linux/types.h>

#define LS_ANA_PAD_IE_2			0x13C
#define LS_ANA_PAD_IE_5			0x148
#define LS_ANA_GPYZEEFF_IE		0x14C
#define LS_ANA_GPYZEEFF_PU		0x1C0
#define LS_ANA_GPYZEEFF_PD		0x1E4
#define LS_ANA_I2C_MUX_SEL		0x2C8

#define LS_ANA_GPYZEEFF_IE_MASK	0x0fff0000
#define LS_ANA_GPYZEEFF_PU_MASK	0x0ffe0000
#define LS_ANA_GPYZEEFF_PD_MASK	0x00010000
#define LS_ANA_GPYZEEFF_DS_MASK	0x0fff0000
#define LS_ANA_GPYZEEFF_SCHMITT	0x298
#define LS_ANA_GPYZEEFF_SLEW		0x2bc

#define LS_FUNC1_JTAGMS_EN		0x40
#define LS_FUNC2_JTAGMS_EN		0x64
#define LS_JTAGMS_MASK			GENMASK(4, 0)

#define LS_PAD_IE_ABCD			0x134
#define LS_PAD_REG(type_base, reg_group)	((type_base) + (reg_group) * 0x4)
#define LS_DS0_BASE			0x1f0
#define LS_DS_REG(bit, grp)		(LS_DS0_BASE + (bit) * 0x24 + (grp) * 0x4)

static const u32 ls_funcN_base[5] = { 0x20, 0x44, 0x68, 0x88, 0xa8 };
#define LS_FUNC_REG(n, reg_idx)	(ls_funcN_base[(n) - 1] + (reg_idx) * 0x4)

struct ls_pin_data {
	u8 func;
	u8 reg_idx;
	u8 bit;
	u16 ie_reg;
	u8 ie_bit;
};

#define LS_GROUP_FLAG_JTAG_GPIO		BIT(0)
#define LS_GROUP_FLAG_JTAG_MJTAG	BIT(1)
#define LS_GROUP_FLAG_JTAG_IDLE		BIT(2)
#define LS_FUNC_FLAG_I2C		BIT(0)
#define LS_FUNC_FLAG_EMMC		BIT(1)
#define LS_FUNC_FLAG_RGMII0		BIT(2)

struct ls2010_pinctrl_priv;
struct ls_pingroup;
struct ls_pin_function;

struct ls_pingroup {
	const char *name;
	const unsigned int *pins;
	unsigned int npins;
	const struct ls_pin_data *mux;
	unsigned int nmux;
	u8 i2c_mux_bit;
	u8 i2c_mux_val;
	u32 flags;
	int (*apply)(struct udevice *dev, const struct ls_pingroup *grp,
		     const struct ls_pin_function *fn);
};

struct ls_pin_function {
	const char *name;
	const struct ls_pingroup * const *groups;
	unsigned int ngroups;
	s8 ip;
	u32 flags;
	u8 i2c_bus;
	int (*apply)(struct udevice *dev, const struct ls_pingroup *grp,
		     const struct ls_pin_function *fn);
};

struct ls2010_pinctrl_priv {
	struct regmap *ana;
};

static int ls2010_emmc_apply(struct udevice *dev, const struct ls_pingroup *grp,
			     const struct ls_pin_function *fn);
static int ls2010_rgmii0_apply(struct udevice *dev, const struct ls_pingroup *grp,
			       const struct ls_pin_function *fn);
static int ls2010_i2c_apply(struct udevice *dev, const struct ls_pingroup *grp,
			    const struct ls_pin_function *fn);
static int ls2010_jtag_apply(struct udevice *dev, const struct ls_pingroup *grp,
			     const struct ls_pin_function *fn);

static const unsigned int ls_jtagms_pins[] = { 241, 242, 243, 244, 245 };

static const struct ls_pin_data ls_jtagms_mux_gpio[] = {
	{ .func = 1, .reg_idx = 8, .bit = 0 },
	{ .func = 1, .reg_idx = 8, .bit = 1 },
	{ .func = 1, .reg_idx = 8, .bit = 2 },
	{ .func = 1, .reg_idx = 8, .bit = 3 },
	{ .func = 1, .reg_idx = 8, .bit = 4 },
};
static const struct ls_pin_data ls_jtagms_mux_mjtag[] = {
	{ .func = 2, .reg_idx = 8, .bit = 0 },
	{ .func = 2, .reg_idx = 8, .bit = 1 },
	{ .func = 2, .reg_idx = 8, .bit = 2 },
	{ .func = 2, .reg_idx = 8, .bit = 3 },
	{ .func = 2, .reg_idx = 8, .bit = 4 },
};

static const struct ls_pingroup ls_jtagms_gpio_group = {
	.name = "jtagms_gpio",
	.pins = ls_jtagms_pins,
	.npins = ARRAY_SIZE(ls_jtagms_pins),
	.mux = ls_jtagms_mux_gpio,
	.nmux = ARRAY_SIZE(ls_jtagms_mux_gpio),
	.i2c_mux_bit = 0xff,
	.flags = LS_GROUP_FLAG_JTAG_GPIO,
	.apply = ls2010_jtag_apply,
};
static const struct ls_pingroup ls_jtagms_mjtag_group = {
	.name = "jtagms_mjtag",
	.pins = ls_jtagms_pins,
	.npins = ARRAY_SIZE(ls_jtagms_pins),
	.mux = ls_jtagms_mux_mjtag,
	.nmux = ARRAY_SIZE(ls_jtagms_mux_mjtag),
	.i2c_mux_bit = 0xff,
	.flags = LS_GROUP_FLAG_JTAG_MJTAG,
	.apply = ls2010_jtag_apply,
};

static const struct ls_pingroup ls_jtagms_idle_group = {
	.name = "jtagms_idle",
	.pins = ls_jtagms_pins,
	.npins = ARRAY_SIZE(ls_jtagms_pins),
	.i2c_mux_bit = 0xff,
	.flags = LS_GROUP_FLAG_JTAG_IDLE,
	.apply = ls2010_jtag_apply,
};

static const unsigned int ls_i2c0_scl_pins[] = { 164 };
static const unsigned int ls_i2c0_sda_pins[] = { 165 };
static const unsigned int ls_i2c1_scl_pins[] = { 166 };
static const unsigned int ls_i2c1_sda_pins[] = { 167 };

static const unsigned int ls_i2c2_scl_pins[] = { 168 };
static const unsigned int ls_i2c2_sda_pins[] = { 169 };
static const unsigned int ls_i2c3_scl_pins[] = { 170 };
static const unsigned int ls_i2c3_sda_pins[] = { 171 };

static const unsigned int ls_i2c4_scl_pins[] = { 172 };
static const unsigned int ls_i2c4_sda_pins[] = { 173 };
static const unsigned int ls_i2c5_scl_pins[] = { 174 };
static const unsigned int ls_i2c5_sda_pins[] = { 175 };
static const unsigned int ls_i2c6_scl_pins[] = { 176 };
static const unsigned int ls_i2c6_sda_pins[] = { 177 };
static const unsigned int ls_i2c7_scl_pins[] = { 178 };
static const unsigned int ls_i2c7_sda_pins[] = { 179 };

static const unsigned int ls_i2c8_scl_pins[] = { 180 };
static const unsigned int ls_i2c8_sda_pins[] = { 181 };
static const unsigned int ls_i2c9_scl_pins[] = { 182 };
static const unsigned int ls_i2c9_sda_pins[] = { 183 };
static const unsigned int ls_i2c10_scl_pins[] = { 184 };
static const unsigned int ls_i2c10_sda_pins[] = { 185 };
static const unsigned int ls_can0_tx_pins[] = { 184 };
static const unsigned int ls_can0_rx_pins[] = { 185 };
static const unsigned int ls_i2c11_scl_pins[] = { 186 };
static const unsigned int ls_i2c11_sda_pins[] = { 187 };

static const unsigned int ls_i2c12_scl_pins[] = { 60 };
static const unsigned int ls_i2c12_sda_pins[] = { 61 };
static const unsigned int ls_i2c13_scl_pins[] = { 62 };
static const unsigned int ls_i2c13_sda_pins[] = { 63 };
static const unsigned int ls_i2c14_scl_pins[] = { 64 };
static const unsigned int ls_i2c14_sda_pins[] = { 65 };
static const unsigned int ls_i2c15_scl_pins[] = { 66 };
static const unsigned int ls_i2c15_sda_pins[] = { 67 };

static const unsigned int ls_i2c0_scl1_pins[] = { 0 };
static const unsigned int ls_i2c0_sda1_pins[] = { 1 };
static const unsigned int ls_i2c1_scl1_pins[] = { 2 };
static const unsigned int ls_i2c1_sda1_pins[] = { 3 };
static const unsigned int ls_i2c2_scl1_pins[] = { 4 };
static const unsigned int ls_i2c2_sda1_pins[] = { 5 };
static const unsigned int ls_i2c3_scl1_pins[] = { 6 };
static const unsigned int ls_i2c3_sda1_pins[] = { 7 };

static const unsigned int ls_i2c4_scl1_pins[] = { 239 };
static const unsigned int ls_i2c4_sda1_pins[] = { 240 };

static const unsigned int ls_i2c8_scl1_pins[] = { 84 };
static const unsigned int ls_i2c8_sda1_pins[] = { 85 };
static const unsigned int ls_i2c9_scl1_pins[] = { 86 };
static const unsigned int ls_i2c9_sda1_pins[] = { 87 };
static const unsigned int ls_i2c10_scl1_pins[] = { 88 };
static const unsigned int ls_i2c10_sda1_pins[] = { 89 };
static const unsigned int ls_i2c11_scl1_pins[] = { 90 };
static const unsigned int ls_i2c11_sda1_pins[] = { 91 };

static const unsigned int ls_i2c12_scl1_pins[] = { 49 };
static const unsigned int ls_i2c12_sda1_pins[] = { 51 };
static const unsigned int ls_i2c13_scl1_pins[] = { 52 };
static const unsigned int ls_i2c13_sda1_pins[] = { 53 };
static const unsigned int ls_i2c14_scl1_pins[] = { 54 };
static const unsigned int ls_i2c14_sda1_pins[] = { 55 };

static const unsigned int ls_i2c15_scl1_pins[] = { 56 };
static const unsigned int ls_i2c15_sda1_pins[] = { 57 };

static const unsigned int ls_i3c_hv0_scl_pins[] = { 84 };
static const unsigned int ls_i3c_hv0_sda_pins[] = { 85 };
static const unsigned int ls_i3c_hv1_scl_pins[] = { 86 };
static const unsigned int ls_i3c_hv1_sda_pins[] = { 87 };
static const unsigned int ls_i3c_hv2_scl_pins[] = { 88 };
static const unsigned int ls_i3c_hv2_sda_pins[] = { 89 };
static const unsigned int ls_i3c_hv3_scl_pins[] = { 90 };
static const unsigned int ls_i3c_hv3_sda_pins[] = { 91 };

static const unsigned int ls_i3c4_scl_pins[] = { 68 };
static const unsigned int ls_i3c4_sda_pins[] = { 69 };
static const unsigned int ls_i3c5_scl_pins[] = { 70 };
static const unsigned int ls_i3c5_sda_pins[] = { 71 };
static const unsigned int ls_i3c6_scl_pins[] = { 72 };
static const unsigned int ls_i3c6_sda_pins[] = { 73 };
static const unsigned int ls_i3c7_scl_pins[] = { 74 };
static const unsigned int ls_i3c7_sda_pins[] = { 75 };

static const unsigned int ls_i3c8_scl_pins[] = { 76 };
static const unsigned int ls_i3c8_sda_pins[] = { 77 };
static const unsigned int ls_i3c9_scl_pins[] = { 78 };
static const unsigned int ls_i3c9_sda_pins[] = { 79 };
static const unsigned int ls_i3c10_scl_pins[] = { 80 };
static const unsigned int ls_i3c10_sda_pins[] = { 81 };
static const unsigned int ls_i3c11_scl_pins[] = { 82 };
static const unsigned int ls_i3c11_sda_pins[] = { 83 };

static const unsigned int ls_i3c12_scl_pins[] = { 60 };
static const unsigned int ls_i3c12_sda_pins[] = { 61 };
static const unsigned int ls_i3c13_scl_pins[] = { 62 };
static const unsigned int ls_i3c13_sda_pins[] = { 63 };
static const unsigned int ls_i3c14_scl_pins[] = { 64 };
static const unsigned int ls_i3c14_sda_pins[] = { 65 };
static const unsigned int ls_i3c15_scl_pins[] = { 66 };
static const unsigned int ls_i3c15_sda_pins[] = { 67 };

static const unsigned int ls_spi0_sck_pins[] = { 100 };
static const unsigned int ls_spi0_mosi_pins[] = { 101 };
static const unsigned int ls_spi0_miso_pins[] = { 102 };
static const unsigned int ls_spi0_cs0_pins[] = { 218 };

static const unsigned int ls_spi1_sck_pins[] = { 108 };
static const unsigned int ls_spi1_mosi_pins[] = { 109 };
static const unsigned int ls_spi1_miso_pins[] = { 110 };
static const unsigned int ls_spi1_cs0_pins[] = { 219 };

static const unsigned int ls_spi2_cs0_pins[] = { 116 };
static const unsigned int ls_spi2_sck_pins[] = { 117 };
static const unsigned int ls_spi2_mosi_pins[] = { 118 };
static const unsigned int ls_spi2_miso_pins[] = { 119 };

static const struct ls_pin_data ls_i2c0_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 8 },
};
static const struct ls_pin_data ls_i2c0_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 9 },
};
static const struct ls_pin_data ls_i2c1_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 10 },
};
static const struct ls_pin_data ls_i2c1_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 11 },
};

static const struct ls_pin_data ls_i2c2_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 12 },
};
static const struct ls_pin_data ls_i2c2_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 13 },
};
static const struct ls_pin_data ls_i2c3_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 14 },
};
static const struct ls_pin_data ls_i2c3_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 15 },
};

static const struct ls_pin_data ls_i2c4_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 16 },
};
static const struct ls_pin_data ls_i2c4_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 17 },
};
static const struct ls_pin_data ls_i2c5_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 18 },
};
static const struct ls_pin_data ls_i2c5_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 19 },
};
static const struct ls_pin_data ls_i2c6_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 20 },
};
static const struct ls_pin_data ls_i2c6_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 21 },
};
static const struct ls_pin_data ls_i2c7_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 22 },
};
static const struct ls_pin_data ls_i2c7_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 23 },
};

static const struct ls_pin_data ls_i2c8_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 24 },
};
static const struct ls_pin_data ls_i2c8_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 25 },
};
static const struct ls_pin_data ls_i2c9_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 26 },
};
static const struct ls_pin_data ls_i2c9_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 27 },
};
static const struct ls_pin_data ls_i2c10_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 28 },
};
static const struct ls_pin_data ls_i2c10_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 29 },
};
static const struct ls_pin_data ls_can0_tx_mux[] = {
	{ .func = 2, .reg_idx = 5, .bit = 28 },
};
static const struct ls_pin_data ls_can0_rx_mux[] = {
	{ .func = 2, .reg_idx = 5, .bit = 29,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 5), .ie_bit = 29 },
};
static const struct ls_pin_data ls_i2c11_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 30 },
};
static const struct ls_pin_data ls_i2c11_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 31 },
};

static const struct ls_pin_data ls_i2c12_scl_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 0 },
};
static const struct ls_pin_data ls_i2c12_sda_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 1 },
};
static const struct ls_pin_data ls_i2c13_scl_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 2 },
};
static const struct ls_pin_data ls_i2c13_sda_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 3 },
};
static const struct ls_pin_data ls_i2c14_scl_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 4 },
};
static const struct ls_pin_data ls_i2c14_sda_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 5 },
};
static const struct ls_pin_data ls_i2c15_scl_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 6 },
};
static const struct ls_pin_data ls_i2c15_sda_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 7 },
};

static const struct ls_pin_data ls_i2c0_scl1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 0 },
};
static const struct ls_pin_data ls_i2c0_sda1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 1 },
};
static const struct ls_pin_data ls_i2c1_scl1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 2 },
};
static const struct ls_pin_data ls_i2c1_sda1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 3 },
};
static const struct ls_pin_data ls_i2c2_scl1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 4 },
};
static const struct ls_pin_data ls_i2c2_sda1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 5 },
};
static const struct ls_pin_data ls_i2c3_scl1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 6 },
};
static const struct ls_pin_data ls_i2c3_sda1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 7 },
};

static const struct ls_pin_data ls_i2c4_scl1_mux[] = {
	{ .func = 2, .reg_idx = 6, .bit = 26 },
};
static const struct ls_pin_data ls_i2c4_sda1_mux[] = {
	{ .func = 2, .reg_idx = 6, .bit = 27 },
};

static const struct ls_pin_data ls_i2c8_scl1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 24 },
};
static const struct ls_pin_data ls_i2c8_sda1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 25 },
};
static const struct ls_pin_data ls_i2c9_scl1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 26 },
};
static const struct ls_pin_data ls_i2c9_sda1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 27 },
};
static const struct ls_pin_data ls_i2c10_scl1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 28 },
};
static const struct ls_pin_data ls_i2c10_sda1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 29 },
};
static const struct ls_pin_data ls_i2c11_scl1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 30 },
};
static const struct ls_pin_data ls_i2c11_sda1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 31 },
};

static const struct ls_pin_data ls_i2c12_scl1_mux[] = {
	{ .func = 4, .reg_idx = 1, .bit = 17 },
};
static const struct ls_pin_data ls_i2c12_sda1_mux[] = {
	{ .func = 4, .reg_idx = 1, .bit = 19 },
};
static const struct ls_pin_data ls_i2c13_scl1_mux[] = {
	{ .func = 4, .reg_idx = 1, .bit = 20 },
};
static const struct ls_pin_data ls_i2c13_sda1_mux[] = {
	{ .func = 4, .reg_idx = 1, .bit = 21 },
};
static const struct ls_pin_data ls_i2c14_scl1_mux[] = {
	{ .func = 4, .reg_idx = 1, .bit = 22 },
};
static const struct ls_pin_data ls_i2c14_sda1_mux[] = {
	{ .func = 4, .reg_idx = 1, .bit = 23 },
};

static const struct ls_pin_data ls_i2c15_scl1_mux[] = {
	{ .func = 2, .reg_idx = 1, .bit = 24 },
};
static const struct ls_pin_data ls_i2c15_sda1_mux[] = {
	{ .func = 2, .reg_idx = 1, .bit = 25 },
};

static const struct ls_pin_data ls_i3c_hv0_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 24 },
};
static const struct ls_pin_data ls_i3c_hv0_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 25 },
};
static const struct ls_pin_data ls_i3c_hv1_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 26 },
};
static const struct ls_pin_data ls_i3c_hv1_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 27 },
};
static const struct ls_pin_data ls_i3c_hv2_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 28 },
};
static const struct ls_pin_data ls_i3c_hv2_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 29 },
};
static const struct ls_pin_data ls_i3c_hv3_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 30 },
};
static const struct ls_pin_data ls_i3c_hv3_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 31 },
};
static const struct ls_pin_data ls_i3c4_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 8 },
};
static const struct ls_pin_data ls_i3c4_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 9 },
};
static const struct ls_pin_data ls_i3c5_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 10 },
};
static const struct ls_pin_data ls_i3c5_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 11 },
};
static const struct ls_pin_data ls_i3c6_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 12 },
};
static const struct ls_pin_data ls_i3c6_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 13 },
};
static const struct ls_pin_data ls_i3c7_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 14 },
};
static const struct ls_pin_data ls_i3c7_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 15 },
};
static const struct ls_pin_data ls_i3c8_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 16 },
};
static const struct ls_pin_data ls_i3c8_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 17 },
};
static const struct ls_pin_data ls_i3c9_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 18 },
};
static const struct ls_pin_data ls_i3c9_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 19 },
};
static const struct ls_pin_data ls_i3c10_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 20 },
};
static const struct ls_pin_data ls_i3c10_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 21 },
};
static const struct ls_pin_data ls_i3c11_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 22 },
};
static const struct ls_pin_data ls_i3c11_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 23 },
};
static const struct ls_pin_data ls_i3c12_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 0 },
};
static const struct ls_pin_data ls_i3c12_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 1 },
};
static const struct ls_pin_data ls_i3c13_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 2 },
};
static const struct ls_pin_data ls_i3c13_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 3 },
};
static const struct ls_pin_data ls_i3c14_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 4 },
};
static const struct ls_pin_data ls_i3c14_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 5 },
};
static const struct ls_pin_data ls_i3c15_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 6 },
};
static const struct ls_pin_data ls_i3c15_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 7 },
};

static const struct ls_pin_data ls_spi0_sck_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 8 },
};
static const struct ls_pin_data ls_spi0_mosi_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 9 },
};
static const struct ls_pin_data ls_spi0_miso_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 10 },
};
static const struct ls_pin_data ls_spi0_cs0_mux[] = {
	{ .func = 1, .reg_idx = 7, .bit = 14 },
};

static const struct ls_pin_data ls_spi1_sck_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 16 },
};
static const struct ls_pin_data ls_spi1_mosi_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 17 },
};
static const struct ls_pin_data ls_spi1_miso_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 18 },
};
static const struct ls_pin_data ls_spi1_cs0_mux[] = {
	{ .func = 1, .reg_idx = 7, .bit = 15 },
};

static const struct ls_pin_data ls_spi2_cs0_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 24 },
};
static const struct ls_pin_data ls_spi2_sck_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 25 },
};
static const struct ls_pin_data ls_spi2_mosi_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 26 },
};
static const struct ls_pin_data ls_spi2_miso_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 27 },
};

static const unsigned int ls_peci_pins[] = { 220, 221 };
static const struct ls_pin_data ls_peci_mux[] = {
	{ .func = 1, .reg_idx = 7, .bit = 16 },
	{ .func = 1, .reg_idx = 7, .bit = 17 },
};

#define LS_PIN_GROUP_FLAGS(groupname, _flags)				\
	{								\
		.name = #groupname,					\
		.pins = ls_##groupname##_pins,				\
		.npins = ARRAY_SIZE(ls_##groupname##_pins),		\
		.mux = ls_##groupname##_mux,				\
		.nmux = ARRAY_SIZE(ls_##groupname##_mux),		\
		.i2c_mux_bit = 0xff,					\
		.flags = (_flags),					\
	}

#define LS_PIN_GROUP(groupname) LS_PIN_GROUP_FLAGS(groupname, 0)

#define LS_PWM_TACH_GROUP(_name, _pin, _func, _reg, _bit)		\
	static const unsigned int ls_##_name##_pins[] = { _pin };		\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = _func, .reg_idx = _reg, .bit = _bit },	\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

#define LS_TACH_GROUP(_name, _pin)					\
	static const unsigned int ls_##_name##_pins[] = { _pin };		\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = 1, .reg_idx = 0, .bit = _pin,			\
		  .ie_reg = LS_PAD_IE_ABCD, .ie_bit = _pin },		\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

LS_PWM_TACH_GROUP(pwm0, 24, 1, 0, 24);
LS_PWM_TACH_GROUP(pwm1, 25, 1, 0, 25);
LS_PWM_TACH_GROUP(pwm2, 26, 1, 0, 26);
LS_PWM_TACH_GROUP(pwm3, 27, 1, 0, 27);
LS_PWM_TACH_GROUP(pwm4, 28, 1, 0, 28);
LS_PWM_TACH_GROUP(pwm5, 29, 1, 0, 29);
LS_PWM_TACH_GROUP(pwm6, 30, 1, 0, 30);
LS_PWM_TACH_GROUP(pwm7, 31, 1, 0, 31);
LS_PWM_TACH_GROUP(pwm8, 50, 3, 1, 18);
LS_PWM_TACH_GROUP(pwm9, 51, 3, 1, 19);
LS_PWM_TACH_GROUP(pwm10, 52, 3, 1, 20);
LS_PWM_TACH_GROUP(pwm11, 53, 3, 1, 21);
LS_PWM_TACH_GROUP(pwm12, 54, 3, 1, 22);
LS_PWM_TACH_GROUP(pwm13, 55, 3, 1, 23);
LS_PWM_TACH_GROUP(pwm14, 56, 3, 1, 24);
LS_PWM_TACH_GROUP(pwm15, 57, 3, 1, 25);
LS_TACH_GROUP(tach0, 8);
LS_TACH_GROUP(tach1, 9);
LS_TACH_GROUP(tach2, 10);
LS_TACH_GROUP(tach3, 11);
LS_TACH_GROUP(tach4, 12);
LS_TACH_GROUP(tach5, 13);
LS_TACH_GROUP(tach6, 14);
LS_TACH_GROUP(tach7, 15);
LS_TACH_GROUP(tach8, 16);
LS_TACH_GROUP(tach9, 17);
LS_TACH_GROUP(tach10, 18);
LS_TACH_GROUP(tach11, 19);
LS_TACH_GROUP(tach12, 20);
LS_TACH_GROUP(tach13, 21);
LS_TACH_GROUP(tach14, 22);
LS_TACH_GROUP(tach15, 23);

#undef LS_PWM_TACH_GROUP
#undef LS_TACH_GROUP

#define LS_I2C_GROUP(groupname, muxbit, muxval)			\
	{								\
		.name = #groupname,					\
		.pins = ls_##groupname##_pins,				\
		.npins = ARRAY_SIZE(ls_##groupname##_pins),		\
		.mux = ls_##groupname##_mux,				\
		.nmux = ARRAY_SIZE(ls_##groupname##_mux),		\
		.i2c_mux_bit = muxbit,					\
		.i2c_mux_val = muxval,					\
	}

static const struct ls_pingroup ls_i2c0_scl_group = LS_I2C_GROUP(i2c0_scl, 0, 1);
static const struct ls_pingroup ls_i2c0_sda_group = LS_I2C_GROUP(i2c0_sda, 0, 1);
static const struct ls_pingroup ls_i2c1_scl_group = LS_I2C_GROUP(i2c1_scl, 1, 1);
static const struct ls_pingroup ls_i2c1_sda_group = LS_I2C_GROUP(i2c1_sda, 1, 1);

static const struct ls_pingroup ls_i2c0_scl1_group = LS_I2C_GROUP(i2c0_scl1, 0, 0);
static const struct ls_pingroup ls_i2c0_sda1_group = LS_I2C_GROUP(i2c0_sda1, 0, 0);
static const struct ls_pingroup ls_i2c1_scl1_group = LS_I2C_GROUP(i2c1_scl1, 1, 0);
static const struct ls_pingroup ls_i2c1_sda1_group = LS_I2C_GROUP(i2c1_sda1, 1, 0);

static const struct ls_pingroup ls_i2c2_scl_group = LS_I2C_GROUP(i2c2_scl, 2, 1);
static const struct ls_pingroup ls_i2c2_sda_group = LS_I2C_GROUP(i2c2_sda, 2, 1);
static const struct ls_pingroup ls_i2c3_scl_group = LS_I2C_GROUP(i2c3_scl, 3, 1);
static const struct ls_pingroup ls_i2c3_sda_group = LS_I2C_GROUP(i2c3_sda, 3, 1);

static const struct ls_pingroup ls_i2c2_scl1_group = LS_I2C_GROUP(i2c2_scl1, 2, 0);
static const struct ls_pingroup ls_i2c2_sda1_group = LS_I2C_GROUP(i2c2_sda1, 2, 0);
static const struct ls_pingroup ls_i2c3_scl1_group = LS_I2C_GROUP(i2c3_scl1, 3, 0);
static const struct ls_pingroup ls_i2c3_sda1_group = LS_I2C_GROUP(i2c3_sda1, 3, 0);

static const struct ls_pingroup ls_i2c4_scl_group = LS_I2C_GROUP(i2c4_scl, 4, 1);
static const struct ls_pingroup ls_i2c4_sda_group = LS_I2C_GROUP(i2c4_sda, 4, 1);

static const struct ls_pingroup ls_i2c4_scl1_group = LS_I2C_GROUP(i2c4_scl1, 4, 0);
static const struct ls_pingroup ls_i2c4_sda1_group = LS_I2C_GROUP(i2c4_sda1, 4, 0);

static const struct ls_pingroup ls_i2c5_scl_group = LS_I2C_GROUP(i2c5_scl, 5, 1);
static const struct ls_pingroup ls_i2c5_sda_group = LS_I2C_GROUP(i2c5_sda, 5, 1);
static const struct ls_pingroup ls_i2c6_scl_group = LS_I2C_GROUP(i2c6_scl, 6, 1);
static const struct ls_pingroup ls_i2c6_sda_group = LS_I2C_GROUP(i2c6_sda, 6, 1);
static const struct ls_pingroup ls_i2c7_scl_group = LS_I2C_GROUP(i2c7_scl, 7, 1);
static const struct ls_pingroup ls_i2c7_sda_group = LS_I2C_GROUP(i2c7_sda, 7, 1);

static const unsigned int ls_i2c5_smba_pins[] = { 189 };
static const struct ls_pin_data ls_i2c5_smba_mux[] = {
	{ .func = 2, .reg_idx = 6, .bit = 1,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 6), .ie_bit = 1 },
};
static const struct ls_pingroup ls_i2c5_smba_group = LS_PIN_GROUP(i2c5_smba);

static const struct ls_pingroup ls_i2c8_scl_group = LS_I2C_GROUP(i2c8_scl, 8, 1);
static const struct ls_pingroup ls_i2c8_sda_group = LS_I2C_GROUP(i2c8_sda, 8, 1);
static const struct ls_pingroup ls_i2c9_scl_group = LS_I2C_GROUP(i2c9_scl, 9, 1);
static const struct ls_pingroup ls_i2c9_sda_group = LS_I2C_GROUP(i2c9_sda, 9, 1);
static const struct ls_pingroup ls_i2c10_scl_group = LS_I2C_GROUP(i2c10_scl, 10, 1);
static const struct ls_pingroup ls_i2c10_sda_group = LS_I2C_GROUP(i2c10_sda, 10, 1);
static const struct ls_pingroup ls_i2c11_scl_group = LS_I2C_GROUP(i2c11_scl, 11, 1);
static const struct ls_pingroup ls_i2c11_sda_group = LS_I2C_GROUP(i2c11_sda, 11, 1);

static const struct ls_pingroup ls_i2c8_scl1_group = LS_I2C_GROUP(i2c8_scl1, 8, 0);
static const struct ls_pingroup ls_i2c8_sda1_group = LS_I2C_GROUP(i2c8_sda1, 8, 0);
static const struct ls_pingroup ls_i2c9_scl1_group = LS_I2C_GROUP(i2c9_scl1, 9, 0);
static const struct ls_pingroup ls_i2c9_sda1_group = LS_I2C_GROUP(i2c9_sda1, 9, 0);
static const struct ls_pingroup ls_i2c10_scl1_group = LS_I2C_GROUP(i2c10_scl1, 10, 0);
static const struct ls_pingroup ls_i2c10_sda1_group = LS_I2C_GROUP(i2c10_sda1, 10, 0);

static const struct ls_pingroup ls_can0_tx_group = LS_PIN_GROUP(can0_tx);
static const struct ls_pingroup ls_can0_rx_group = LS_PIN_GROUP(can0_rx);
static const struct ls_pingroup ls_i2c11_scl1_group = LS_I2C_GROUP(i2c11_scl1, 11, 0);
static const struct ls_pingroup ls_i2c11_sda1_group = LS_I2C_GROUP(i2c11_sda1, 11, 0);

static const struct ls_pingroup ls_i2c12_scl_group = LS_I2C_GROUP(i2c12_scl, 12, 1);
static const struct ls_pingroup ls_i2c12_sda_group = LS_I2C_GROUP(i2c12_sda, 12, 1);
static const struct ls_pingroup ls_i2c13_scl_group = LS_I2C_GROUP(i2c13_scl, 13, 1);
static const struct ls_pingroup ls_i2c13_sda_group = LS_I2C_GROUP(i2c13_sda, 13, 1);
static const struct ls_pingroup ls_i2c14_scl_group = LS_I2C_GROUP(i2c14_scl, 14, 1);
static const struct ls_pingroup ls_i2c14_sda_group = LS_I2C_GROUP(i2c14_sda, 14, 1);
static const struct ls_pingroup ls_i2c15_scl_group = LS_I2C_GROUP(i2c15_scl, 15, 1);
static const struct ls_pingroup ls_i2c15_sda_group = LS_I2C_GROUP(i2c15_sda, 15, 1);

static const struct ls_pingroup ls_i2c12_scl1_group = LS_I2C_GROUP(i2c12_scl1, 12, 0);
static const struct ls_pingroup ls_i2c12_sda1_group = LS_I2C_GROUP(i2c12_sda1, 12, 0);
static const struct ls_pingroup ls_i2c13_scl1_group = LS_I2C_GROUP(i2c13_scl1, 13, 0);
static const struct ls_pingroup ls_i2c13_sda1_group = LS_I2C_GROUP(i2c13_sda1, 13, 0);
static const struct ls_pingroup ls_i2c14_scl1_group = LS_I2C_GROUP(i2c14_scl1, 14, 0);
static const struct ls_pingroup ls_i2c14_sda1_group = LS_I2C_GROUP(i2c14_sda1, 14, 0);
static const struct ls_pingroup ls_i2c15_scl1_group = LS_I2C_GROUP(i2c15_scl1, 15, 0);
static const struct ls_pingroup ls_i2c15_sda1_group = LS_I2C_GROUP(i2c15_sda1, 15, 0);
static const struct ls_pingroup ls_spi0_sck_group = LS_PIN_GROUP(spi0_sck);
static const struct ls_pingroup ls_spi0_mosi_group = LS_PIN_GROUP(spi0_mosi);
static const struct ls_pingroup ls_spi0_miso_group = LS_PIN_GROUP(spi0_miso);
static const struct ls_pingroup ls_spi0_cs0_group = LS_PIN_GROUP(spi0_cs0);
static const struct ls_pingroup ls_peci_group = LS_PIN_GROUP(peci);

static const struct ls_pingroup ls_spi1_sck_group = LS_PIN_GROUP(spi1_sck);
static const struct ls_pingroup ls_spi1_mosi_group = LS_PIN_GROUP(spi1_mosi);
static const struct ls_pingroup ls_spi1_miso_group = LS_PIN_GROUP(spi1_miso);
static const struct ls_pingroup ls_spi1_cs0_group = LS_PIN_GROUP(spi1_cs0);

static const struct ls_pingroup ls_spi2_cs0_group = LS_PIN_GROUP(spi2_cs0);
static const struct ls_pingroup ls_spi2_sck_group = LS_PIN_GROUP(spi2_sck);
static const struct ls_pingroup ls_spi2_mosi_group = LS_PIN_GROUP(spi2_mosi);
static const struct ls_pingroup ls_spi2_miso_group = LS_PIN_GROUP(spi2_miso);

static const struct ls_pingroup ls_i3c_hv0_scl_group = LS_PIN_GROUP(i3c_hv0_scl);
static const struct ls_pingroup ls_i3c_hv0_sda_group = LS_PIN_GROUP(i3c_hv0_sda);
static const struct ls_pingroup ls_i3c_hv1_scl_group = LS_PIN_GROUP(i3c_hv1_scl);
static const struct ls_pingroup ls_i3c_hv1_sda_group = LS_PIN_GROUP(i3c_hv1_sda);
static const struct ls_pingroup ls_i3c_hv2_scl_group = LS_PIN_GROUP(i3c_hv2_scl);
static const struct ls_pingroup ls_i3c_hv2_sda_group = LS_PIN_GROUP(i3c_hv2_sda);
static const struct ls_pingroup ls_i3c_hv3_scl_group = LS_PIN_GROUP(i3c_hv3_scl);
static const struct ls_pingroup ls_i3c_hv3_sda_group = LS_PIN_GROUP(i3c_hv3_sda);
static const struct ls_pingroup ls_i3c4_scl_group = LS_PIN_GROUP(i3c4_scl);
static const struct ls_pingroup ls_i3c4_sda_group = LS_PIN_GROUP(i3c4_sda);
static const struct ls_pingroup ls_i3c5_scl_group = LS_PIN_GROUP(i3c5_scl);
static const struct ls_pingroup ls_i3c5_sda_group = LS_PIN_GROUP(i3c5_sda);
static const struct ls_pingroup ls_i3c6_scl_group = LS_PIN_GROUP(i3c6_scl);
static const struct ls_pingroup ls_i3c6_sda_group = LS_PIN_GROUP(i3c6_sda);
static const struct ls_pingroup ls_i3c7_scl_group = LS_PIN_GROUP(i3c7_scl);
static const struct ls_pingroup ls_i3c7_sda_group = LS_PIN_GROUP(i3c7_sda);
static const struct ls_pingroup ls_i3c8_scl_group = LS_PIN_GROUP(i3c8_scl);
static const struct ls_pingroup ls_i3c8_sda_group = LS_PIN_GROUP(i3c8_sda);
static const struct ls_pingroup ls_i3c9_scl_group = LS_PIN_GROUP(i3c9_scl);
static const struct ls_pingroup ls_i3c9_sda_group = LS_PIN_GROUP(i3c9_sda);
static const struct ls_pingroup ls_i3c10_scl_group = LS_PIN_GROUP(i3c10_scl);
static const struct ls_pingroup ls_i3c10_sda_group = LS_PIN_GROUP(i3c10_sda);
static const struct ls_pingroup ls_i3c11_scl_group = LS_PIN_GROUP(i3c11_scl);
static const struct ls_pingroup ls_i3c11_sda_group = LS_PIN_GROUP(i3c11_sda);
static const struct ls_pingroup ls_i3c12_scl_group = LS_PIN_GROUP(i3c12_scl);
static const struct ls_pingroup ls_i3c12_sda_group = LS_PIN_GROUP(i3c12_sda);
static const struct ls_pingroup ls_i3c13_scl_group = LS_PIN_GROUP(i3c13_scl);
static const struct ls_pingroup ls_i3c13_sda_group = LS_PIN_GROUP(i3c13_sda);
static const struct ls_pingroup ls_i3c14_scl_group = LS_PIN_GROUP(i3c14_scl);
static const struct ls_pingroup ls_i3c14_sda_group = LS_PIN_GROUP(i3c14_sda);
static const struct ls_pingroup ls_i3c15_scl_group = LS_PIN_GROUP(i3c15_scl);
static const struct ls_pingroup ls_i3c15_sda_group = LS_PIN_GROUP(i3c15_sda);

static const unsigned int ls_vga_hs_pins[] = { 146 };
static const unsigned int ls_vga_vs_pins[] = { 147 };

static const struct ls_pin_data ls_vga_hs_mux[] = {
	{ .func = 1, .reg_idx = 4, .bit = 22 },
};
static const struct ls_pin_data ls_vga_vs_mux[] = {
	{ .func = 1, .reg_idx = 4, .bit = 23 },
};

static const struct ls_pingroup ls_vga_hs_group = LS_PIN_GROUP(vga_hs);
static const struct ls_pingroup ls_vga_vs_group = LS_PIN_GROUP(vga_vs);

static const unsigned int ls_sgpm0_pins[] = { 204, 205, 206, 207, 208 };
static const unsigned int ls_sgpm1_pins[] = { 209, 210, 211, 58, 59 };

static const struct ls_pin_data ls_sgpm0_mux[] = {
	{ .func = 1, .reg_idx = 7, .bit = 0 },
	{ .func = 1, .reg_idx = 7, .bit = 1 },
	{ .func = 1, .reg_idx = 7, .bit = 2 },
	{ .func = 1, .reg_idx = 7, .bit = 3 },
	{ .func = 1, .reg_idx = 7, .bit = 4 },
};

static const struct ls_pin_data ls_sgpm1_mux[] = {
	{ .func = 1, .reg_idx = 7, .bit = 5 },
	{ .func = 1, .reg_idx = 7, .bit = 6 },
	{ .func = 1, .reg_idx = 7, .bit = 7 },
	{ .func = 1, .reg_idx = 1, .bit = 26 },
	{ .func = 1, .reg_idx = 1, .bit = 27 },
};

static const struct ls_pingroup ls_sgpm0_group = LS_PIN_GROUP(sgpm0);
static const struct ls_pingroup ls_sgpm1_group = LS_PIN_GROUP(sgpm1);

static const unsigned int ls_sgpio_mon0_pins[] = { 204, 205, 207, 208 };
static const struct ls_pin_data ls_sgpio_mon0_mux[] = {
	{ .func = 2, .reg_idx = 7, .bit = 0,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 0 },
	{ .func = 2, .reg_idx = 7, .bit = 1,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 1 },
	{ .func = 2, .reg_idx = 7, .bit = 3,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 3 },
	{ .func = 2, .reg_idx = 7, .bit = 4,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 4 },
};

static const unsigned int ls_sgpio_mon1_pins[] = { 209, 210, 58, 59 };
static const struct ls_pin_data ls_sgpio_mon1_mux[] = {
	{ .func = 4, .reg_idx = 7, .bit = 5,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 5 },
	{ .func = 4, .reg_idx = 7, .bit = 6,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 6 },
	{ .func = 4, .reg_idx = 1, .bit = 26,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 1), .ie_bit = 26 },
	{ .func = 4, .reg_idx = 1, .bit = 27,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 1), .ie_bit = 27 },
};

static const struct ls_pingroup ls_sgpio_mon0_group = LS_PIN_GROUP(sgpio_mon0);
static const struct ls_pingroup ls_sgpio_mon1_group = LS_PIN_GROUP(sgpio_mon1);

#define LS_RMII1_GROUP(_name, _pin, _reg, _bit)				\
	static const unsigned int ls_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = 1, .reg_idx = _reg, .bit = _bit },		\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

#define LS_RMII1_IE_GROUP(_name, _pin, _reg, _bit)			\
	static const unsigned int ls_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = 1, .reg_idx = _reg, .bit = _bit,		\
		  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, _reg),		\
		  .ie_bit = _bit },					\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

LS_RMII1_IE_GROUP(rmii1_ref_clk, 148, 4, 24);
LS_RMII1_IE_GROUP(rmii1_rxd0,    150, 4, 26);
LS_RMII1_IE_GROUP(rmii1_rxd1,    151, 4, 27);
LS_RMII1_IE_GROUP(rmii1_crs_dv,  152, 4, 28);
LS_RMII1_GROUP(rmii1_txen,       155, 4, 31);
LS_RMII1_GROUP(rmii1_txd0,       156, 5,  0);
LS_RMII1_GROUP(rmii1_txd1,       157, 5,  1);

#undef LS_RMII1_IE_GROUP
#undef LS_RMII1_GROUP

#define LS_RGMII0_GROUP(_name, _pin, _bit)				\
	static const unsigned int ls_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = 1, .reg_idx = 4, .bit = _bit },		\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

#define LS_RGMII0_IE_GROUP(_name, _pin, _bit)				\
	static const unsigned int ls_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = 1, .reg_idx = 4, .bit = _bit,		\
		  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 4),		\
		  .ie_bit = _bit },					\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

LS_RGMII0_IE_GROUP(rgmii0_rxck,  132,  8);
LS_RGMII0_IE_GROUP(rgmii0_rxctl, 133,  9);
LS_RGMII0_IE_GROUP(rgmii0_rxd0,  134, 10);
LS_RGMII0_IE_GROUP(rgmii0_rxd1,  135, 11);
LS_RGMII0_IE_GROUP(rgmii0_rxd2,  136, 12);
LS_RGMII0_IE_GROUP(rgmii0_rxd3,  137, 13);
LS_RGMII0_GROUP(rgmii0_txck,     138, 14);
LS_RGMII0_GROUP(rgmii0_txctl,    139, 15);
LS_RGMII0_GROUP(rgmii0_txd0,     140, 16);
LS_RGMII0_GROUP(rgmii0_txd1,     141, 17);
LS_RGMII0_GROUP(rgmii0_txd2,     142, 18);
LS_RGMII0_GROUP(rgmii0_txd3,     143, 19);
LS_RGMII0_GROUP(mdc0,            144, 20);
LS_RGMII0_IE_GROUP(mdio0,        145, 21);

#undef LS_RGMII0_IE_GROUP
#undef LS_RGMII0_GROUP

static const unsigned int ls_mdio2_pins[] = { 124 };
static const struct ls_pin_data ls_mdio2_mux[] = {
	{ .func = 1, .reg_idx = 4, .bit = 0,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 4), .ie_bit = 0 },
};
static const struct ls_pingroup ls_mdio2_group = LS_PIN_GROUP(mdio2);

static const unsigned int ls_mdc2_pins[] = { 125 };
static const struct ls_pin_data ls_mdc2_mux[] = {
	{ .func = 1, .reg_idx = 4, .bit = 1 },
};
static const struct ls_pingroup ls_mdc2_group = LS_PIN_GROUP(mdc2);

#define LS_GENERIC_GROUP(_name, _pin, _func, _reg, _bit)		\
	static const unsigned int ls_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = _func, .reg_idx = _reg, .bit = _bit },	\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

#define LS_GENERIC_IE_GROUP(_name, _pin, _func, _reg, _bit)		\
	static const unsigned int ls_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = _func, .reg_idx = _reg, .bit = _bit,		\
		  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, _reg),		\
		  .ie_bit = _bit },					\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

LS_GENERIC_GROUP(espi0_ck,  96, 1, 3, 4);
LS_GENERIC_GROUP(espi0_cs,  97, 1, 3, 5);
LS_GENERIC_GROUP(espi0_d0,  92, 1, 3, 0);
LS_GENERIC_GROUP(espi0_d1,  93, 1, 3, 1);
LS_GENERIC_GROUP(espi0_d2,  94, 1, 3, 2);
LS_GENERIC_GROUP(espi0_d3,  95, 1, 3, 3);
LS_GENERIC_GROUP(espi0_rst, 99, 1, 3, 7);
LS_GENERIC_GROUP(espi0_alt, 98, 1, 3, 6);

LS_GENERIC_IE_GROUP(rgmii1_rxck,  148, 1, 4, 24);
LS_GENERIC_IE_GROUP(rgmii1_rxctl, 149, 1, 4, 25);
LS_GENERIC_IE_GROUP(rgmii1_rxd0,  150, 1, 4, 26);
LS_GENERIC_IE_GROUP(rgmii1_rxd1,  151, 1, 4, 27);
LS_GENERIC_IE_GROUP(rgmii1_rxd2,  152, 1, 4, 28);
LS_GENERIC_IE_GROUP(rgmii1_rxd3,  153, 1, 4, 29);
LS_GENERIC_GROUP(rgmii1_txck,     154, 1, 4, 30);
LS_GENERIC_GROUP(rgmii1_txctl,    155, 1, 4, 31);
LS_GENERIC_GROUP(rgmii1_txd0,     156, 1, 5, 0);
LS_GENERIC_GROUP(rgmii1_txd1,     157, 1, 5, 1);
LS_GENERIC_GROUP(rgmii1_txd2,     158, 1, 5, 2);
LS_GENERIC_GROUP(rgmii1_txd3,     159, 1, 5, 3);
LS_GENERIC_GROUP(mdc1,            160, 1, 5, 4);
LS_GENERIC_IE_GROUP(mdio1,        161, 1, 5, 5);

LS_GENERIC_IE_GROUP(sd0_clk,  0, 3, 0, 0);
LS_GENERIC_IE_GROUP(sd0_cdn,  1, 3, 0, 1);
LS_GENERIC_IE_GROUP(sd0_cmd,  2, 3, 0, 2);
LS_GENERIC_IE_GROUP(sd0_dat0, 4, 3, 0, 4);
LS_GENERIC_IE_GROUP(sd0_dat1, 5, 3, 0, 5);
LS_GENERIC_IE_GROUP(sd0_dat2, 6, 3, 0, 6);
LS_GENERIC_IE_GROUP(sd0_dat3, 7, 3, 0, 7);

LS_GENERIC_GROUP(sgpm0_ck,  204, 1, 7, 0);
LS_GENERIC_GROUP(sgpm0_ld,  205, 1, 7, 1);
LS_GENERIC_GROUP(sgpm0_ldr, 206, 1, 7, 2);
LS_GENERIC_GROUP(sgpm0_o,   207, 1, 7, 3);
LS_GENERIC_GROUP(sgpm0_i,   208, 1, 7, 4);

LS_GENERIC_GROUP(sgpm1_ck,  209, 1, 7, 5);
LS_GENERIC_GROUP(sgpm1_ld,  210, 1, 7, 6);
LS_GENERIC_GROUP(sgpm1_ldr, 211, 1, 7, 7);
LS_GENERIC_GROUP(sgpm1_o,   58,  1, 1, 26);
LS_GENERIC_GROUP(sgpm1_i,   59,  1, 1, 27);

LS_GENERIC_GROUP(wdtrst0, 50,  2, 1, 18);
LS_GENERIC_GROUP(wdtrst1, 51,  2, 1, 19);
LS_GENERIC_GROUP(wdtrst2, 52,  2, 1, 20);
LS_GENERIC_GROUP(wdtrst3, 53,  2, 1, 21);
LS_GENERIC_GROUP(wdtrst4, 209, 2, 7, 5);
LS_GENERIC_GROUP(wdtrst5, 210, 2, 7, 6);
LS_GENERIC_GROUP(wdtrst6, 211, 2, 7, 7);
LS_GENERIC_GROUP(wdtrst7, 58,  2, 1, 26);

#undef LS_GENERIC_IE_GROUP
#undef LS_GENERIC_GROUP

#define LS_EMMC_GROUP(_name, _pin, _func, _bit)				\
	static const unsigned int ls_emmc_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_emmc_##_name##_mux[] = {	\
		{ .func = _func, .reg_idx = 6, .bit = _bit,		\
		  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 6),		\
		  .ie_bit = _bit },					\
	};								\
	static const struct ls_pingroup ls_emmc_##_name##_group =	\
		LS_PIN_GROUP(emmc_##_name)

LS_EMMC_GROUP(clk,  229, 1, 16);
LS_EMMC_GROUP(cmd,  230, 1, 17);
LS_EMMC_GROUP(dat0, 231, 1, 18);
LS_EMMC_GROUP(dat1, 232, 1, 19);
LS_EMMC_GROUP(dat2, 233, 1, 20);
LS_EMMC_GROUP(dat3, 234, 1, 21);
LS_EMMC_GROUP(dat4, 237, 2, 24);
LS_EMMC_GROUP(dat5, 238, 2, 25);
LS_EMMC_GROUP(dat6, 239, 1, 26);
LS_EMMC_GROUP(dat7, 240, 1, 27);

static const unsigned int ls_emmc_cdn_pins[] = { 235, 236 };
static const struct ls_pin_data ls_emmc_cdn_mux[] = {
	{ .func = 1, .reg_idx = 6, .bit = 22,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 6), .ie_bit = 22 },
	{ .func = 1, .reg_idx = 6, .bit = 23,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 6), .ie_bit = 23 },
};
static const struct ls_pingroup ls_emmc_cdn_group = LS_PIN_GROUP(emmc_cdn);

static const unsigned int ls_emmc_rst_n_pins[] = { 131 };
static const struct ls_pin_data ls_emmc_rst_n_mux[] = {
	{ .func = 2, .reg_idx = 4, .bit = 7 },
};
static const struct ls_pingroup ls_emmc_rst_n_group =
	LS_PIN_GROUP(emmc_rst_n);

#undef LS_EMMC_GROUP

#undef LS_PIN_GROUP

static const struct ls_pingroup *ls_pingroups[] = {
	&ls_jtagms_gpio_group,
	&ls_jtagms_mjtag_group,
	&ls_jtagms_idle_group,
	&ls_i2c0_scl_group,
	&ls_i2c0_sda_group,
	&ls_i2c0_scl1_group,
	&ls_i2c0_sda1_group,
	&ls_i2c1_scl_group,
	&ls_i2c1_sda_group,
	&ls_i2c1_scl1_group,
	&ls_i2c1_sda1_group,
	&ls_i2c2_scl_group,
	&ls_i2c2_sda_group,
	&ls_i2c2_scl1_group,
	&ls_i2c2_sda1_group,
	&ls_i2c3_scl_group,
	&ls_i2c3_sda_group,
	&ls_i2c3_scl1_group,
	&ls_i2c3_sda1_group,
	&ls_i2c4_scl_group,
	&ls_i2c4_sda_group,
	&ls_i2c4_scl1_group,
	&ls_i2c4_sda1_group,
	&ls_i2c5_scl_group,
	&ls_i2c5_sda_group,
	&ls_i2c5_smba_group,
	&ls_i2c6_scl_group,
	&ls_i2c6_sda_group,
	&ls_i2c7_scl_group,
	&ls_i2c7_sda_group,
	&ls_i2c8_scl_group,
	&ls_i2c8_sda_group,
	&ls_i2c8_scl1_group,
	&ls_i2c8_sda1_group,
	&ls_i2c9_scl_group,
	&ls_i2c9_sda_group,
	&ls_i2c9_scl1_group,
	&ls_i2c9_sda1_group,
	&ls_i2c10_scl_group,
	&ls_i2c10_sda_group,
	&ls_i2c10_scl1_group,
	&ls_i2c10_sda1_group,
	&ls_can0_tx_group,
	&ls_can0_rx_group,
	&ls_i2c11_scl_group,
	&ls_i2c11_sda_group,
	&ls_i2c11_scl1_group,
	&ls_i2c11_sda1_group,
	&ls_i2c12_scl_group,
	&ls_i2c12_sda_group,
	&ls_i2c12_scl1_group,
	&ls_i2c12_sda1_group,
	&ls_i2c13_scl_group,
	&ls_i2c13_sda_group,
	&ls_i2c13_scl1_group,
	&ls_i2c13_sda1_group,
	&ls_i2c14_scl_group,
	&ls_i2c14_sda_group,
	&ls_i2c14_scl1_group,
	&ls_i2c14_sda1_group,
	&ls_i2c15_scl_group,
	&ls_i2c15_sda_group,
	&ls_i2c15_scl1_group,
	&ls_i2c15_sda1_group,
	&ls_spi0_sck_group,
	&ls_spi0_mosi_group,
	&ls_spi0_miso_group,
	&ls_spi0_cs0_group,
	&ls_spi1_sck_group,
	&ls_spi1_mosi_group,
	&ls_spi1_miso_group,
	&ls_spi1_cs0_group,
	&ls_spi2_cs0_group,
	&ls_spi2_sck_group,
	&ls_spi2_mosi_group,
	&ls_spi2_miso_group,
	&ls_vga_hs_group,
	&ls_vga_vs_group,
	&ls_sgpm0_group,
	&ls_sgpm1_group,
	&ls_sgpio_mon0_group,
	&ls_sgpio_mon1_group,
	&ls_rmii1_ref_clk_group, &ls_rmii1_rxd0_group,
	&ls_rmii1_rxd1_group,	&ls_rmii1_crs_dv_group,
	&ls_rmii1_txen_group,	&ls_rmii1_txd0_group,
	&ls_rmii1_txd1_group,
	&ls_rgmii0_rxck_group,	&ls_rgmii0_rxctl_group,
	&ls_rgmii0_rxd0_group,	&ls_rgmii0_rxd1_group,
	&ls_rgmii0_rxd2_group,	&ls_rgmii0_rxd3_group,
	&ls_rgmii0_txck_group,	&ls_rgmii0_txctl_group,
	&ls_rgmii0_txd0_group,	&ls_rgmii0_txd1_group,
	&ls_rgmii0_txd2_group,	&ls_rgmii0_txd3_group,
	&ls_mdc0_group,		&ls_mdio0_group,
	&ls_mdio2_group,		&ls_mdc2_group,
	&ls_espi0_ck_group,	&ls_espi0_cs_group,
	&ls_espi0_d0_group,	&ls_espi0_d1_group,
	&ls_espi0_d2_group,	&ls_espi0_d3_group,
	&ls_espi0_rst_group,	&ls_espi0_alt_group,
	&ls_rgmii1_rxck_group,	&ls_rgmii1_rxctl_group,
	&ls_rgmii1_rxd0_group,	&ls_rgmii1_rxd1_group,
	&ls_rgmii1_rxd2_group,	&ls_rgmii1_rxd3_group,
	&ls_rgmii1_txck_group,	&ls_rgmii1_txctl_group,
	&ls_rgmii1_txd0_group,	&ls_rgmii1_txd1_group,
	&ls_rgmii1_txd2_group,	&ls_rgmii1_txd3_group,
	&ls_mdc1_group,		&ls_mdio1_group,
	&ls_sd0_clk_group,	&ls_sd0_cdn_group,
	&ls_sd0_cmd_group,	&ls_sd0_dat0_group,
	&ls_sd0_dat1_group,	&ls_sd0_dat2_group,
	&ls_sd0_dat3_group,
	&ls_sgpm0_ck_group,	&ls_sgpm0_ld_group,
	&ls_sgpm0_ldr_group,	&ls_sgpm0_o_group,
	&ls_sgpm0_i_group,
	&ls_sgpm1_ck_group,	&ls_sgpm1_ld_group,
	&ls_sgpm1_ldr_group,	&ls_sgpm1_o_group,
	&ls_sgpm1_i_group,
	&ls_wdtrst0_group,	&ls_wdtrst1_group,
	&ls_wdtrst2_group,	&ls_wdtrst3_group,
	&ls_wdtrst4_group,	&ls_wdtrst5_group,
	&ls_wdtrst6_group,	&ls_wdtrst7_group,
	&ls_emmc_clk_group,	&ls_emmc_cmd_group,
	&ls_emmc_dat0_group,	&ls_emmc_dat1_group,
	&ls_emmc_dat2_group,	&ls_emmc_dat3_group,
	&ls_emmc_dat4_group,	&ls_emmc_dat5_group,
	&ls_emmc_dat6_group,	&ls_emmc_dat7_group,
	&ls_emmc_cdn_group,	&ls_emmc_rst_n_group,

	&ls_peci_group,
	&ls_i3c_hv0_scl_group,	&ls_i3c_hv0_sda_group,
	&ls_i3c_hv1_scl_group,	&ls_i3c_hv1_sda_group,
	&ls_i3c_hv2_scl_group,	&ls_i3c_hv2_sda_group,
	&ls_i3c_hv3_scl_group,	&ls_i3c_hv3_sda_group,
	&ls_i3c4_scl_group,	&ls_i3c4_sda_group,
	&ls_i3c5_scl_group,	&ls_i3c5_sda_group,
	&ls_i3c6_scl_group,	&ls_i3c6_sda_group,
	&ls_i3c7_scl_group,	&ls_i3c7_sda_group,
	&ls_i3c8_scl_group,	&ls_i3c8_sda_group,
	&ls_i3c9_scl_group,	&ls_i3c9_sda_group,
	&ls_i3c10_scl_group,	&ls_i3c10_sda_group,
	&ls_i3c11_scl_group,	&ls_i3c11_sda_group,
	&ls_i3c12_scl_group,	&ls_i3c12_sda_group,
	&ls_i3c13_scl_group,	&ls_i3c13_sda_group,
	&ls_i3c14_scl_group,	&ls_i3c14_sda_group,
	&ls_i3c15_scl_group,	&ls_i3c15_sda_group,
	&ls_pwm0_group,		&ls_pwm1_group,		&ls_pwm2_group,
	&ls_pwm3_group,		&ls_pwm4_group,		&ls_pwm5_group,
	&ls_pwm6_group,		&ls_pwm7_group,		&ls_pwm8_group,
	&ls_pwm9_group,		&ls_pwm10_group,	&ls_pwm11_group,
	&ls_pwm12_group,	&ls_pwm13_group,	&ls_pwm14_group,
	&ls_pwm15_group,	&ls_tach0_group,	&ls_tach1_group,
	&ls_tach2_group,	&ls_tach3_group,	&ls_tach4_group,
	&ls_tach5_group,	&ls_tach6_group,	&ls_tach7_group,
	&ls_tach8_group,	&ls_tach9_group,	&ls_tach10_group,
	&ls_tach11_group,	&ls_tach12_group,	&ls_tach13_group,
	&ls_tach14_group,	&ls_tach15_group,
};

static const struct ls_pingroup * const ls_gpio_func_groups[] = {
	&ls_jtagms_gpio_group
};
static const struct ls_pingroup * const ls_mjtag_func_groups[] = {
	&ls_jtagms_mjtag_group
};
static const struct ls_pingroup * const ls_jtagms_idle_func_groups[] = {
	&ls_jtagms_idle_group
};
static const struct ls_pingroup * const ls_i2c0_func_groups[] = {
	&ls_i2c0_scl_group,
	&ls_i2c0_sda_group,
	&ls_i2c0_scl1_group,
	&ls_i2c0_sda1_group
};
static const struct ls_pingroup * const ls_i2c1_func_groups[] = {
	&ls_i2c1_scl_group,
	&ls_i2c1_sda_group,
	&ls_i2c1_scl1_group,
	&ls_i2c1_sda1_group
};
static const struct ls_pingroup * const ls_i2c2_func_groups[] = {
	&ls_i2c2_scl_group,
	&ls_i2c2_sda_group,
	&ls_i2c2_scl1_group,
	&ls_i2c2_sda1_group
};
static const struct ls_pingroup * const ls_i2c3_func_groups[] = {
	&ls_i2c3_scl_group,
	&ls_i2c3_sda_group,
	&ls_i2c3_scl1_group,
	&ls_i2c3_sda1_group
};
static const struct ls_pingroup * const ls_i2c4_func_groups[] = {
	&ls_i2c4_scl_group,
	&ls_i2c4_sda_group,
	&ls_i2c4_scl1_group,
	&ls_i2c4_sda1_group
};
static const struct ls_pingroup * const ls_i2c5_func_groups[] = {
	&ls_i2c5_scl_group,
	&ls_i2c5_sda_group,
	&ls_i2c5_smba_group
};
static const struct ls_pingroup * const ls_i2c6_func_groups[] = {
	&ls_i2c6_scl_group,
	&ls_i2c6_sda_group
};
static const struct ls_pingroup * const ls_i2c7_func_groups[] = {
	&ls_i2c7_scl_group,
	&ls_i2c7_sda_group
};
static const struct ls_pingroup * const ls_i2c8_func_groups[] = {
	&ls_i2c8_scl_group,
	&ls_i2c8_sda_group,
	&ls_i2c8_scl1_group,
	&ls_i2c8_sda1_group
};
static const struct ls_pingroup * const ls_i2c9_func_groups[] = {
	&ls_i2c9_scl_group,
	&ls_i2c9_sda_group,
	&ls_i2c9_scl1_group,
	&ls_i2c9_sda1_group
};
static const struct ls_pingroup * const ls_i2c10_func_groups[] = {
	&ls_i2c10_scl_group,
	&ls_i2c10_sda_group,
	&ls_i2c10_scl1_group,
	&ls_i2c10_sda1_group
};
static const struct ls_pingroup * const ls_can0_func_groups[] = {
	&ls_can0_tx_group,
	&ls_can0_rx_group
};
static const struct ls_pingroup * const ls_i2c11_func_groups[] = {
	&ls_i2c11_scl_group,
	&ls_i2c11_sda_group,
	&ls_i2c11_scl1_group,
	&ls_i2c11_sda1_group
};
static const struct ls_pingroup * const ls_i2c12_func_groups[] = {
	&ls_i2c12_scl_group,
	&ls_i2c12_sda_group,
	&ls_i2c12_scl1_group,
	&ls_i2c12_sda1_group
};
static const struct ls_pingroup * const ls_i2c13_func_groups[] = {
	&ls_i2c13_scl_group,
	&ls_i2c13_sda_group,
	&ls_i2c13_scl1_group,
	&ls_i2c13_sda1_group
};
static const struct ls_pingroup * const ls_i2c14_func_groups[] = {
	&ls_i2c14_scl_group,
	&ls_i2c14_sda_group,
	&ls_i2c14_scl1_group,
	&ls_i2c14_sda1_group
};
static const struct ls_pingroup * const ls_i2c15_func_groups[] = {
	&ls_i2c15_scl_group,
	&ls_i2c15_sda_group,
	&ls_i2c15_scl1_group,
	&ls_i2c15_sda1_group
};
static const struct ls_pingroup * const ls_spi0_func_groups[] = {
	&ls_spi0_sck_group,
	&ls_spi0_mosi_group,
	&ls_spi0_miso_group,
	&ls_spi0_cs0_group
};
static const struct ls_pingroup * const ls_spi1_func_groups[] = {
	&ls_spi1_sck_group,
	&ls_spi1_mosi_group,
	&ls_spi1_miso_group,
	&ls_spi1_cs0_group
};
static const struct ls_pingroup * const ls_spi2_func_groups[] = {
	&ls_spi2_sck_group,
	&ls_spi2_mosi_group,
	&ls_spi2_miso_group,
	&ls_spi2_cs0_group
};
static const struct ls_pingroup * const ls_vga_func_groups[] = {
	&ls_vga_hs_group,
	&ls_vga_vs_group
};
static const struct ls_pingroup * const ls_sgpm0_func_groups[] = {
	&ls_sgpm0_ck_group,
	&ls_sgpm0_ld_group,
	&ls_sgpm0_ldr_group,
	&ls_sgpm0_o_group,
	&ls_sgpm0_i_group
};
static const struct ls_pingroup * const ls_sgpm1_func_groups[] = {
	&ls_sgpm1_ck_group,
	&ls_sgpm1_ld_group,
	&ls_sgpm1_ldr_group,
	&ls_sgpm1_o_group,
	&ls_sgpm1_i_group
};
static const struct ls_pingroup * const ls_espi0_func_groups[] = {
	&ls_espi0_ck_group,
	&ls_espi0_cs_group,
	&ls_espi0_d0_group,
	&ls_espi0_d1_group,
	&ls_espi0_d2_group,
	&ls_espi0_d3_group,
	&ls_espi0_rst_group,
	&ls_espi0_alt_group
};
static const struct ls_pingroup * const ls_rgmii1_func_groups[] = {
	&ls_rgmii1_rxck_group,
	&ls_rgmii1_rxctl_group,
	&ls_rgmii1_rxd0_group,
	&ls_rgmii1_rxd1_group,
	&ls_rgmii1_rxd2_group,
	&ls_rgmii1_rxd3_group,
	&ls_rgmii1_txck_group,
	&ls_rgmii1_txctl_group,
	&ls_rgmii1_txd0_group,
	&ls_rgmii1_txd1_group,
	&ls_rgmii1_txd2_group,
	&ls_rgmii1_txd3_group,
	&ls_mdc1_group,
	&ls_mdio1_group
};
static const struct ls_pingroup * const ls_sd0_func_groups[] = {
	&ls_sd0_cmd_group,
	&ls_sd0_clk_group,
	&ls_sd0_dat0_group,
	&ls_sd0_dat1_group,
	&ls_sd0_dat2_group,
	&ls_sd0_dat3_group,
	&ls_sd0_cdn_group
};
static const struct ls_pingroup * const ls_wdtrst0_func_groups[] = {
	&ls_wdtrst0_group
};
static const struct ls_pingroup * const ls_wdtrst1_func_groups[] = {
	&ls_wdtrst1_group
};
static const struct ls_pingroup * const ls_wdtrst2_func_groups[] = {
	&ls_wdtrst2_group
};
static const struct ls_pingroup * const ls_wdtrst3_func_groups[] = {
	&ls_wdtrst3_group
};
static const struct ls_pingroup * const ls_wdtrst4_func_groups[] = {
	&ls_wdtrst4_group
};
static const struct ls_pingroup * const ls_wdtrst5_func_groups[] = {
	&ls_wdtrst5_group
};
static const struct ls_pingroup * const ls_wdtrst6_func_groups[] = {
	&ls_wdtrst6_group
};
static const struct ls_pingroup * const ls_wdtrst7_func_groups[] = {
	&ls_wdtrst7_group
};
static const struct ls_pingroup * const ls_sgpio_mon0_func_groups[] = {
	&ls_sgpio_mon0_group
};
static const struct ls_pingroup * const ls_sgpio_mon1_func_groups[] = {
	&ls_sgpio_mon1_group
};
static const struct ls_pingroup * const ls_rmii1_func_groups[] = {
	&ls_rmii1_ref_clk_group,
	&ls_rmii1_rxd0_group,
	&ls_rmii1_rxd1_group,
	&ls_rmii1_crs_dv_group,
	&ls_rmii1_txen_group,
	&ls_rmii1_txd0_group,
	&ls_rmii1_txd1_group
};
static const struct ls_pingroup * const ls_rgmii0_func_groups[] = {
	&ls_rgmii0_rxck_group,
	&ls_rgmii0_rxctl_group,
	&ls_rgmii0_rxd0_group,
	&ls_rgmii0_rxd1_group,
	&ls_rgmii0_rxd2_group,
	&ls_rgmii0_rxd3_group,
	&ls_rgmii0_txck_group,
	&ls_rgmii0_txctl_group,
	&ls_rgmii0_txd0_group,
	&ls_rgmii0_txd1_group,
	&ls_rgmii0_txd2_group,
	&ls_rgmii0_txd3_group,
	&ls_mdc0_group,
	&ls_mdio0_group
};
static const struct ls_pingroup * const ls_mdio2_func_groups[] = {
	&ls_mdc2_group,
	&ls_mdio2_group
};
static const struct ls_pingroup * const ls_emmc_func_groups[] = {
	&ls_emmc_clk_group,
	&ls_emmc_cmd_group,
	&ls_emmc_dat0_group,
	&ls_emmc_dat1_group,
	&ls_emmc_dat2_group,
	&ls_emmc_dat3_group,
	&ls_emmc_dat4_group,
	&ls_emmc_dat5_group,
	&ls_emmc_dat6_group,
	&ls_emmc_dat7_group,
	&ls_emmc_cdn_group,
	&ls_emmc_rst_n_group
};

#define LS_PWM_TACH_FUNC(_name)						\
	{								\
		.name = #_name,						\
		.groups = ls_##_name##_func_groups,			\
		.ngroups = ARRAY_SIZE(ls_##_name##_func_groups),	\
		.ip = -1,						\
	}

static const struct ls_pingroup * const ls_peci_func_groups[] = {
	&ls_peci_group
};

static const struct ls_pingroup * const ls_i3c_hv0_func_groups[] = {
	&ls_i3c_hv0_scl_group,
	&ls_i3c_hv0_sda_group
};
static const struct ls_pingroup * const ls_i3c_hv1_func_groups[] = {
	&ls_i3c_hv1_scl_group,
	&ls_i3c_hv1_sda_group
};
static const struct ls_pingroup * const ls_i3c_hv2_func_groups[] = {
	&ls_i3c_hv2_scl_group,
	&ls_i3c_hv2_sda_group
};
static const struct ls_pingroup * const ls_i3c_hv3_func_groups[] = {
	&ls_i3c_hv3_scl_group,
	&ls_i3c_hv3_sda_group
};
static const struct ls_pingroup * const ls_i3c4_func_groups[] = {
	&ls_i3c4_scl_group,
	&ls_i3c4_sda_group
};
static const struct ls_pingroup * const ls_i3c5_func_groups[] = {
	&ls_i3c5_scl_group,
	&ls_i3c5_sda_group
};
static const struct ls_pingroup * const ls_i3c6_func_groups[] = {
	&ls_i3c6_scl_group,
	&ls_i3c6_sda_group
};
static const struct ls_pingroup * const ls_i3c7_func_groups[] = {
	&ls_i3c7_scl_group,
	&ls_i3c7_sda_group
};
static const struct ls_pingroup * const ls_i3c8_func_groups[] = {
	&ls_i3c8_scl_group,
	&ls_i3c8_sda_group
};
static const struct ls_pingroup * const ls_i3c9_func_groups[] = {
	&ls_i3c9_scl_group,
	&ls_i3c9_sda_group
};
static const struct ls_pingroup * const ls_i3c10_func_groups[] = {
	&ls_i3c10_scl_group,
	&ls_i3c10_sda_group
};
static const struct ls_pingroup * const ls_i3c11_func_groups[] = {
	&ls_i3c11_scl_group,
	&ls_i3c11_sda_group
};
static const struct ls_pingroup * const ls_i3c12_func_groups[] = {
	&ls_i3c12_scl_group,
	&ls_i3c12_sda_group
};
static const struct ls_pingroup * const ls_i3c13_func_groups[] = {
	&ls_i3c13_scl_group,
	&ls_i3c13_sda_group
};
static const struct ls_pingroup * const ls_i3c14_func_groups[] = {
	&ls_i3c14_scl_group,
	&ls_i3c14_sda_group
};
static const struct ls_pingroup * const ls_i3c15_func_groups[] = {
	&ls_i3c15_scl_group,
	&ls_i3c15_sda_group
};
static const struct ls_pingroup * const ls_pwm0_func_groups[] = {
	&ls_pwm0_group
};
static const struct ls_pingroup * const ls_pwm1_func_groups[] = {
	&ls_pwm1_group
};
static const struct ls_pingroup * const ls_pwm2_func_groups[] = {
	&ls_pwm2_group
};
static const struct ls_pingroup * const ls_pwm3_func_groups[] = {
	&ls_pwm3_group
};
static const struct ls_pingroup * const ls_pwm4_func_groups[] = {
	&ls_pwm4_group
};
static const struct ls_pingroup * const ls_pwm5_func_groups[] = {
	&ls_pwm5_group
};
static const struct ls_pingroup * const ls_pwm6_func_groups[] = {
	&ls_pwm6_group
};
static const struct ls_pingroup * const ls_pwm7_func_groups[] = {
	&ls_pwm7_group
};
static const struct ls_pingroup * const ls_pwm8_func_groups[] = {
	&ls_pwm8_group
};
static const struct ls_pingroup * const ls_pwm9_func_groups[] = {
	&ls_pwm9_group
};
static const struct ls_pingroup * const ls_pwm10_func_groups[] = {
	&ls_pwm10_group
};
static const struct ls_pingroup * const ls_pwm11_func_groups[] = {
	&ls_pwm11_group
};
static const struct ls_pingroup * const ls_pwm12_func_groups[] = {
	&ls_pwm12_group
};
static const struct ls_pingroup * const ls_pwm13_func_groups[] = {
	&ls_pwm13_group
};
static const struct ls_pingroup * const ls_pwm14_func_groups[] = {
	&ls_pwm14_group
};
static const struct ls_pingroup * const ls_pwm15_func_groups[] = {
	&ls_pwm15_group
};
static const struct ls_pingroup * const ls_tach0_func_groups[] = {
	&ls_tach0_group
};
static const struct ls_pingroup * const ls_tach1_func_groups[] = {
	&ls_tach1_group
};
static const struct ls_pingroup * const ls_tach2_func_groups[] = {
	&ls_tach2_group
};
static const struct ls_pingroup * const ls_tach3_func_groups[] = {
	&ls_tach3_group
};
static const struct ls_pingroup * const ls_tach4_func_groups[] = {
	&ls_tach4_group
};
static const struct ls_pingroup * const ls_tach5_func_groups[] = {
	&ls_tach5_group
};
static const struct ls_pingroup * const ls_tach6_func_groups[] = {
	&ls_tach6_group
};
static const struct ls_pingroup * const ls_tach7_func_groups[] = {
	&ls_tach7_group
};
static const struct ls_pingroup * const ls_tach8_func_groups[] = {
	&ls_tach8_group
};
static const struct ls_pingroup * const ls_tach9_func_groups[] = {
	&ls_tach9_group
};
static const struct ls_pingroup * const ls_tach10_func_groups[] = {
	&ls_tach10_group
};
static const struct ls_pingroup * const ls_tach11_func_groups[] = {
	&ls_tach11_group
};
static const struct ls_pingroup * const ls_tach12_func_groups[] = {
	&ls_tach12_group
};
static const struct ls_pingroup * const ls_tach13_func_groups[] = {
	&ls_tach13_group
};
static const struct ls_pingroup * const ls_tach14_func_groups[] = {
	&ls_tach14_group
};
static const struct ls_pingroup * const ls_tach15_func_groups[] = {
	&ls_tach15_group
};

static const struct ls_pin_function ls_functions[] = {
	{
		.name = "gpio",
		.groups = ls_gpio_func_groups,
		.ngroups = ARRAY_SIZE(ls_gpio_func_groups),
		.ip = -1,
	},
	{
		.name = "mjtag",
		.groups = ls_mjtag_func_groups,
		.ngroups = ARRAY_SIZE(ls_mjtag_func_groups),
		.ip = -1,
	},
	{
		.name = "jtagms_idle",
		.groups = ls_jtagms_idle_func_groups,
		.ngroups = ARRAY_SIZE(ls_jtagms_idle_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c0",
		.groups = ls_i2c0_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c0_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 0,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c1",
		.groups = ls_i2c1_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c1_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 1,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c2",
		.groups = ls_i2c2_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c2_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 2,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c3",
		.groups = ls_i2c3_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c3_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 3,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c4",
		.groups = ls_i2c4_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c4_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 4,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c5",
		.groups = ls_i2c5_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c5_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 5,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c6",
		.groups = ls_i2c6_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c6_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 6,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c7",
		.groups = ls_i2c7_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c7_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 7,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c8",
		.groups = ls_i2c8_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c8_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 8,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c9",
		.groups = ls_i2c9_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c9_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 9,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c10",
		.groups = ls_i2c10_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c10_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 10,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "can0",
		.groups = ls_can0_func_groups,
		.ngroups = ARRAY_SIZE(ls_can0_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c11",
		.groups = ls_i2c11_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c11_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 11,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c12",
		.groups = ls_i2c12_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c12_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 12,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c13",
		.groups = ls_i2c13_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c13_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 13,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c14",
		.groups = ls_i2c14_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c14_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 14,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "i2c15",
		.groups = ls_i2c15_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c15_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_I2C,
		.i2c_bus = 15,
		.apply = ls2010_i2c_apply,
	},
	{
		.name = "spi0",
		.groups = ls_spi0_func_groups,
		.ngroups = ARRAY_SIZE(ls_spi0_func_groups),
		.ip = -1,
	},
	{
		.name = "spi1",
		.groups = ls_spi1_func_groups,
		.ngroups = ARRAY_SIZE(ls_spi1_func_groups),
		.ip = -1,
	},
	{
		.name = "spi2",
		.groups = ls_spi2_func_groups,
		.ngroups = ARRAY_SIZE(ls_spi2_func_groups),
		.ip = -1,
	},
	{
		.name = "vga",
		.groups = ls_vga_func_groups,
		.ngroups = ARRAY_SIZE(ls_vga_func_groups),
		.ip = -1,
	},
	{
		.name = "sgpm0",
		.groups = ls_sgpm0_func_groups,
		.ngroups = ARRAY_SIZE(ls_sgpm0_func_groups),
		.ip = -1,
	},
	{
		.name = "sgpm1",
		.groups = ls_sgpm1_func_groups,
		.ngroups = ARRAY_SIZE(ls_sgpm1_func_groups),
		.ip = -1,
	},
	{
		.name = "sgpio_mon0",
		.groups = ls_sgpio_mon0_func_groups,
		.ngroups = ARRAY_SIZE(ls_sgpio_mon0_func_groups),
		.ip = -1,
	},
	{
		.name = "sgpio_mon1",
		.groups = ls_sgpio_mon1_func_groups,
		.ngroups = ARRAY_SIZE(ls_sgpio_mon1_func_groups),
		.ip = -1,
	},
	{
		.name = "rmii1",
		.groups = ls_rmii1_func_groups,
		.ngroups = ARRAY_SIZE(ls_rmii1_func_groups),
		.ip = -1,
	},
	{
		.name = "rgmii0",
		.groups = ls_rgmii0_func_groups,
		.ngroups = ARRAY_SIZE(ls_rgmii0_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_RGMII0,
		.apply = ls2010_rgmii0_apply,
	},
	{
		.name = "mdio2",
		.groups = ls_mdio2_func_groups,
		.ngroups = ARRAY_SIZE(ls_mdio2_func_groups),
		.ip = -1,
	},
	{
		.name = "espi0",
		.groups = ls_espi0_func_groups,
		.ngroups = ARRAY_SIZE(ls_espi0_func_groups),
		.ip = -1,
	},
	{
		.name = "rgmii1",
		.groups = ls_rgmii1_func_groups,
		.ngroups = ARRAY_SIZE(ls_rgmii1_func_groups),
		.ip = -1,
	},
	{
		.name = "sd0",
		.groups = ls_sd0_func_groups,
		.ngroups = ARRAY_SIZE(ls_sd0_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst0",
		.groups = ls_wdtrst0_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst0_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst1",
		.groups = ls_wdtrst1_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst1_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst2",
		.groups = ls_wdtrst2_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst2_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst3",
		.groups = ls_wdtrst3_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst3_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst4",
		.groups = ls_wdtrst4_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst4_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst5",
		.groups = ls_wdtrst5_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst5_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst6",
		.groups = ls_wdtrst6_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst6_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst7",
		.groups = ls_wdtrst7_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst7_func_groups),
		.ip = -1,
	},
	{
		.name = "emmc",
		.groups = ls_emmc_func_groups,
		.ngroups = ARRAY_SIZE(ls_emmc_func_groups),
		.ip = -1,
		.flags = LS_FUNC_FLAG_EMMC,
		.apply = ls2010_emmc_apply,
	},

	{
		.name = "peci",
		.groups = ls_peci_func_groups,
		.ngroups = ARRAY_SIZE(ls_peci_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c_hv0",
		.groups = ls_i3c_hv0_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c_hv0_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c_hv1",
		.groups = ls_i3c_hv1_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c_hv1_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c_hv2",
		.groups = ls_i3c_hv2_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c_hv2_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c_hv3",
		.groups = ls_i3c_hv3_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c_hv3_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c4",
		.groups = ls_i3c4_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c4_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c5",
		.groups = ls_i3c5_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c5_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c6",
		.groups = ls_i3c6_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c6_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c7",
		.groups = ls_i3c7_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c7_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c8",
		.groups = ls_i3c8_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c8_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c9",
		.groups = ls_i3c9_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c9_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c10",
		.groups = ls_i3c10_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c10_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c11",
		.groups = ls_i3c11_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c11_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c12",
		.groups = ls_i3c12_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c12_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c13",
		.groups = ls_i3c13_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c13_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c14",
		.groups = ls_i3c14_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c14_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c15",
		.groups = ls_i3c15_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c15_func_groups),
		.ip = -1,
	},
	LS_PWM_TACH_FUNC(pwm0),
	LS_PWM_TACH_FUNC(pwm1),
	LS_PWM_TACH_FUNC(pwm2),
	LS_PWM_TACH_FUNC(pwm3),
	LS_PWM_TACH_FUNC(pwm4),
	LS_PWM_TACH_FUNC(pwm5),
	LS_PWM_TACH_FUNC(pwm6),
	LS_PWM_TACH_FUNC(pwm7),
	LS_PWM_TACH_FUNC(pwm8),
	LS_PWM_TACH_FUNC(pwm9),
	LS_PWM_TACH_FUNC(pwm10),
	LS_PWM_TACH_FUNC(pwm11),
	LS_PWM_TACH_FUNC(pwm12),
	LS_PWM_TACH_FUNC(pwm13),
	LS_PWM_TACH_FUNC(pwm14),
	LS_PWM_TACH_FUNC(pwm15),
	LS_PWM_TACH_FUNC(tach0),
	LS_PWM_TACH_FUNC(tach1),
	LS_PWM_TACH_FUNC(tach2),
	LS_PWM_TACH_FUNC(tach3),
	LS_PWM_TACH_FUNC(tach4),
	LS_PWM_TACH_FUNC(tach5),
	LS_PWM_TACH_FUNC(tach6),
	LS_PWM_TACH_FUNC(tach7),
	LS_PWM_TACH_FUNC(tach8),
	LS_PWM_TACH_FUNC(tach9),
	LS_PWM_TACH_FUNC(tach10),
	LS_PWM_TACH_FUNC(tach11),
	LS_PWM_TACH_FUNC(tach12),
	LS_PWM_TACH_FUNC(tach13),
	LS_PWM_TACH_FUNC(tach14),
	LS_PWM_TACH_FUNC(tach15),
};

static int ls2010_emmc_apply(struct udevice *dev, const struct ls_pingroup *grp,
			     const struct ls_pin_function *fn)
{
	struct ls2010_pinctrl_priv *priv = dev_get_priv(dev);
	int b;
	int ret;

	if (!(fn->flags & LS_FUNC_FLAG_EMMC))
		return -EINVAL;

	ret = regmap_update_bits(priv->ana, LS_ANA_GPYZEEFF_IE,
				 LS_ANA_GPYZEEFF_IE_MASK,
				 LS_ANA_GPYZEEFF_IE_MASK);
	if (ret)
		return ret;
	ret = regmap_update_bits(priv->ana, LS_ANA_GPYZEEFF_PU,
				 LS_ANA_GPYZEEFF_PU_MASK,
				 LS_ANA_GPYZEEFF_PU_MASK);
	if (ret)
		return ret;
	ret = regmap_update_bits(priv->ana, LS_ANA_GPYZEEFF_PD,
				 LS_ANA_GPYZEEFF_PD_MASK,
				 LS_ANA_GPYZEEFF_PD_MASK);
	if (ret)
		return ret;

	for (b = 0; b < 3; b++) {
		ret = regmap_update_bits(priv->ana, LS_DS_REG(b, 6),
					 LS_ANA_GPYZEEFF_DS_MASK,
					 LS_ANA_GPYZEEFF_DS_MASK);
		if (ret)
			return ret;
	}

	ret = regmap_update_bits(priv->ana, LS_ANA_GPYZEEFF_SLEW,
				 LS_ANA_GPYZEEFF_DS_MASK,
				 LS_ANA_GPYZEEFF_DS_MASK);
	if (ret)
		return ret;
	return regmap_update_bits(priv->ana, LS_ANA_GPYZEEFF_SCHMITT,
				  LS_ANA_GPYZEEFF_DS_MASK, 0);
}

static int ls2010_rgmii0_apply(struct udevice *dev, const struct ls_pingroup *grp,
			       const struct ls_pin_function *fn)
{
	struct ls2010_pinctrl_priv *priv = dev_get_priv(dev);
	int b;
	int ret;

	if (!(fn->flags & LS_FUNC_FLAG_RGMII0))
		return -EINVAL;

	ret = regmap_update_bits(priv->ana, 0xfc, 0x003fc000, 0);
	if (ret)
		return ret;
	for (b = 0; b < 4; b++) {
		ret = regmap_update_bits(priv->ana, LS_DS_REG(b, 4),
					 0x003fff00, 0x003fff00);
		if (ret)
			return ret;
	}
	return 0;
}

static int ls2010_i2c_apply(struct udevice *dev, const struct ls_pingroup *grp,
			    const struct ls_pin_function *fn)
{
	struct ls2010_pinctrl_priv *priv = dev_get_priv(dev);
	u32 mask;
	int bus = fn->i2c_bus;
	int ret;

	if (!(fn->flags & LS_FUNC_FLAG_I2C) || bus > 15)
		return -EINVAL;

	if (grp->i2c_mux_bit != 0xff) {
		mask = BIT(grp->i2c_mux_bit);
		ret = regmap_update_bits(priv->ana, LS_ANA_I2C_MUX_SEL, mask,
					 grp->i2c_mux_val ? mask : 0);
		if (ret)
			return ret;
	}

	if (bus <= 11) {
		mask = 3u << (2 * bus + 8);
		ret = regmap_update_bits(priv->ana, LS_ANA_PAD_IE_5, mask, mask);
	} else {
		mask = 3u << (2 * (bus - 12));
		ret = regmap_update_bits(priv->ana, LS_ANA_PAD_IE_2, mask, mask);
	}
	if (ret)
		return ret;

	mask = BIT(bus);
	return regmap_update_bits(priv->ana, LS_ANA_I2C_MUX_SEL, mask, mask);
}

static int ls2010_jtag_apply(struct udevice *dev, const struct ls_pingroup *grp,
			     const struct ls_pin_function *fn)
{
	struct ls2010_pinctrl_priv *priv = dev_get_priv(dev);
	int ret;

	if (grp->flags & LS_GROUP_FLAG_JTAG_MJTAG) {
		ret = regmap_update_bits(priv->ana, LS_FUNC2_JTAGMS_EN,
					 LS_JTAGMS_MASK, LS_JTAGMS_MASK);
		if (ret)
			return ret;
		return regmap_update_bits(priv->ana, LS_FUNC1_JTAGMS_EN,
					  LS_JTAGMS_MASK, 0);
	}
	if (grp->flags & LS_GROUP_FLAG_JTAG_GPIO) {
		ret = regmap_update_bits(priv->ana, LS_FUNC1_JTAGMS_EN,
					 LS_JTAGMS_MASK, LS_JTAGMS_MASK);
		if (ret)
			return ret;
		return regmap_update_bits(priv->ana, LS_FUNC2_JTAGMS_EN,
					  LS_JTAGMS_MASK, 0);
	}
	return 0;
}

static int ls2010_apply_pin_mux(struct ls2010_pinctrl_priv *priv,
				const struct ls_pin_data *pd)
{
	int n;
	int ret;

	if (pd->func < 1 || pd->func > 5)
		return -EINVAL;
	if (pd->reg_idx == 8)
		return -EINVAL;

	for (n = 1; n <= 5; n++) {
		u32 off = LS_FUNC_REG(n, pd->reg_idx);
		u32 mask = BIT(pd->bit);
		u32 val = n == pd->func ? mask : 0;

		ret = regmap_update_bits(priv->ana, off, mask, val);
		if (ret)
			return ret;
	}
	if (pd->ie_reg) {
		u32 mask = BIT(pd->ie_bit);

		ret = regmap_update_bits(priv->ana, pd->ie_reg, mask, mask);
		if (ret)
			return ret;
	}
	return 0;
}

static int ls2010_get_groups_count(struct udevice *dev)
{
	return ARRAY_SIZE(ls_pingroups);
}

static const char *ls2010_get_group_name(struct udevice *dev,
					 unsigned int selector)
{
	if (selector >= ARRAY_SIZE(ls_pingroups))
		return NULL;
	return ls_pingroups[selector]->name;
}

static int ls2010_get_functions_count(struct udevice *dev)
{
	return ARRAY_SIZE(ls_functions);
}

static const char *ls2010_get_function_name(struct udevice *dev,
					    unsigned int selector)
{
	if (selector >= ARRAY_SIZE(ls_functions))
		return NULL;
	return ls_functions[selector].name;
}

static int ls2010_pinmux_group_set(struct udevice *dev,
				   unsigned int group_selector,
				   unsigned int func_selector)
{
	struct ls2010_pinctrl_priv *priv = dev_get_priv(dev);
	const struct ls_pingroup *grp;
	const struct ls_pin_function *fn;
	unsigned int i;
	bool owned = false;
	int ret;

	if (group_selector >= ARRAY_SIZE(ls_pingroups))
		return -EINVAL;
	if (func_selector >= ARRAY_SIZE(ls_functions))
		return -EINVAL;

	grp = ls_pingroups[group_selector];
	fn = &ls_functions[func_selector];

	for (i = 0; i < fn->ngroups; i++) {
		if (fn->groups[i] == grp) {
			owned = true;
			break;
		}
	}
	if (!owned) {
		dev_dbg(dev, "group %s not owned by func %s\n",
			grp->name, fn->name);
		return -EINVAL;
	}

	if (grp->apply) {
		ret = grp->apply(dev, grp, fn);
		if (ret)
			return ret;
		if (grp->flags & (LS_GROUP_FLAG_JTAG_GPIO |
				  LS_GROUP_FLAG_JTAG_MJTAG |
				  LS_GROUP_FLAG_JTAG_IDLE))
			return 0;
	}

	for (i = 0; i < grp->nmux; i++) {
		ret = ls2010_apply_pin_mux(priv, &grp->mux[i]);
		if (ret)
			return ret;
	}

	if (fn->apply)
		return fn->apply(dev, grp, fn);
	return 0;
}

static int ls2010_pinctrl_set_state(struct udevice *dev,
				    struct udevice *config)
{
	return pinctrl_generic_set_state(dev, config);
}

static int ls2010_pinctrl_probe(struct udevice *dev)
{
	struct ls2010_pinctrl_priv *priv = dev_get_priv(dev);

	if (dev_read_addr_name(dev, "cpu1-sys") == FDT_ADDR_T_NONE ||
	    dev_read_addr_name(dev, "cpu0-sys") == FDT_ADDR_T_NONE) {
		dev_err(dev, "missing cpu sys regs\n");
		return -EINVAL;
	}

	priv->ana = syscon_regmap_lookup_by_phandle(dev, "linkedsemi,ana-sys");
	if (IS_ERR(priv->ana)) {
		int ret = PTR_ERR(priv->ana);

		dev_err(dev, "failed to get ana syscon: %d\n", ret);
		return ret;
	}

	dev_dbg(dev, "probed: groups=%d functions=%d\n",
		(int)ARRAY_SIZE(ls_pingroups), (int)ARRAY_SIZE(ls_functions));
	return 0;
}

static const struct pinctrl_ops ls2010_pinctrl_ops = {
	.set_state           = ls2010_pinctrl_set_state,
	.get_groups_count    = ls2010_get_groups_count,
	.get_group_name      = ls2010_get_group_name,
	.get_functions_count = ls2010_get_functions_count,
	.get_function_name   = ls2010_get_function_name,
	.pinmux_group_set    = ls2010_pinmux_group_set,
};

static const struct udevice_id ls2010_pinctrl_ids[] = {
	{ .compatible = "linkedsemi,ls2010-pinctrl" },
	{ }
};

U_BOOT_DRIVER(pinctrl_ls2010) = {
	.name		= "ls2010_pinctrl",
	.id		= UCLASS_PINCTRL,
	.of_match	= ls2010_pinctrl_ids,
	.ops		= &ls2010_pinctrl_ops,
	.priv_auto	= sizeof(struct ls2010_pinctrl_priv),
	.probe		= ls2010_pinctrl_probe,
};
