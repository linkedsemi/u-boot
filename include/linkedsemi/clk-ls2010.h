// SPDX-License-Identifier: GPL-2.0+
#ifndef __LINKEDSEMI_CLK_LS2010_H
#define __LINKEDSEMI_CLK_LS2010_H

#include <linux/types.h>

struct clk;

int ls2010_clk_mux_set_parent(struct clk *clk, const char *parent_name);

#endif
