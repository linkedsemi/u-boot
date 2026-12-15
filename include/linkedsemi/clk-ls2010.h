// SPDX-License-Identifier: GPL-2.0+
#ifndef __LINKEDSEMI_CLK_LS2010_H
#define __LINKEDSEMI_CLK_LS2010_H

#include <linux/types.h>

struct clk;

bool ls2010_clk_is_fpga_platform(void);

int ls2010_clk_mux_set_parent(struct clk *clk, const char *parent_name);

int ls2010_emmc_clk_mux_set_parent(struct clk *clk, const char *parent_name);

void ls2010_emmc_tx_inv_set(struct clk *clk);

void ls2010_emmc_rst_deassert(struct clk *clk);

void ls2010_emmc_stable_set(struct clk *clk);

void ls2010_emmc_card_override_set(struct clk *clk);

void ls2010_emmc_subgate_verify(struct clk *axi, struct clk *ahb);

#endif
