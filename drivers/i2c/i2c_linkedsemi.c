// SPDX-License-Identifier: GPL-2.0+

#include <dm.h>
#include <errno.h>
#include <i2c.h>
#include <clk.h>
#include <dm/pinctrl.h>
#include <reset.h>
#include <time.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/err.h>

#define LS2010_I2C_CR1			0x00
#define LS2010_I2C_CR2			0x04
#define LS2010_I2C_TIMINGR		0x10
#define LS2010_I2C_SR			0x18
#define LS2010_I2C_CFR			0x1c
#define LS2010_I2C_RXDR			0x24
#define LS2010_I2C_TXDR			0x28
#define LS2010_I2C_ICR			0x40

#define LS2010_I2C_CR1_PE		BIT(0)
#define LS2010_I2C_CR1_ALERTEN		BIT(22)
#define LS2010_I2C_CR1_TXFTH_4		(0x4UL << 24)
#define LS2010_I2C_CR1_ENABLE		(LS2010_I2C_CR1_PE | \
					 LS2010_I2C_CR1_ALERTEN | \
					 LS2010_I2C_CR1_TXFTH_4)

#define LS2010_I2C_CR2_RD_WRN		BIT(10)
#define LS2010_I2C_CR2_START		BIT(13)
#define LS2010_I2C_CR2_STOP		BIT(14)
#define LS2010_I2C_CR2_NBYTES_SHIFT	16

#define LS2010_I2C_SR_TXE		BIT(0)
#define LS2010_I2C_SR_RXNE		BIT(2)
#define LS2010_I2C_SR_NACKF		BIT(4)
#define LS2010_I2C_SR_STOPF		BIT(5)
#define LS2010_I2C_SR_BUSY		BIT(15)
#define LS2010_I2C_SR_TC		BIT(6)
#define LS2010_I2C_SR_BERR		BIT(8)
#define LS2010_I2C_SR_ARLO		BIT(9)
#define LS2010_I2C_SR_OVR		BIT(10)
#define LS2010_I2C_SR_PECERR		BIT(11)
#define LS2010_I2C_SR_TIMEOUT		BIT(12)
#define LS2010_I2C_SR_ERR_MASK		(LS2010_I2C_SR_NACKF | \
					 LS2010_I2C_SR_BERR | \
					 LS2010_I2C_SR_ARLO | \
					 LS2010_I2C_SR_OVR | \
					 LS2010_I2C_SR_PECERR | \
					 LS2010_I2C_SR_TIMEOUT)

#define LS2010_I2C_TIMINGR_PRESC_SHIFT	28
#define LS2010_I2C_TIMINGR_SCLDEL_SHIFT	20
#define LS2010_I2C_TIMINGR_SDADEL_SHIFT	16
#define LS2010_I2C_TIMINGR_SCLH_SHIFT	8

#define LS2010_I2C_SCL_OVERHEAD_NS	200
#define LS2010_I2C_TICK_OFFSET		3
#define LS2010_I2C_MAX_NBYTES		255
#define LS2010_I2C_FIFO_DEPTH		8
#define LS2010_I2C_TIMEOUT_MS		200
#define LS2010_I2C_DEFAULT_SPEED	100000

struct ls2010_i2c_priv {
	void __iomem *base;
	struct clk clk;
	struct reset_ctl rst;
	u32 clk_freq;
	u32 timingr;
	bool clk_enabled;
	bool has_rst;
};

static int ls2010_i2c_calc_timing(u32 clk_freq, u32 bus_freq, u32 *timingr)
{
	u64 tick_num;
	u32 period_ns;
	u32 prescalar = 0;
	u32 total;
	int scll;
	int sclh;
	int scldel;
	int sdadel;
	u64 tick_ps;
	u32 min_low_ps;
	u32 fall_ps;
	u32 reg;

	if (!clk_freq || !bus_freq) {
		return -EINVAL;
	}

	period_ns = 1000000000U / bus_freq;
	if (period_ns <= LS2010_I2C_SCL_OVERHEAD_NS) {
		return -EINVAL;
	}

	tick_num = (u64)(period_ns - LS2010_I2C_SCL_OVERHEAD_NS) * clk_freq;

	do {
		prescalar += 2;
		if (prescalar > 16) {
			return -EINVAL;
		}
		total = tick_num / ((u64)prescalar * 1000000000ULL);
	} while (total > 256);

	if (total < 16) {
		return -EINVAL;
	}

	total = (tick_num + (u64)prescalar * 1000000000ULL / 2) /
		((u64)prescalar * 1000000000ULL);

	scll = total / 2;
	sclh = (int)total - LS2010_I2C_TICK_OFFSET - scll;
	if (scll < 1) {
		scll = 1;
	}
	if (sclh < 0) {
		sclh = 0;
	}

	if (bus_freq <= 100000) {
		min_low_ps = 4700000U;
	} else if (bus_freq <= 400000) {
		min_low_ps = 1300000U;
	} else {
		min_low_ps = 500000U;
	}

	tick_ps = (u64)prescalar * 1000000000000ULL / clk_freq;
	fall_ps = (u32)((u64)LS2010_I2C_SCL_OVERHEAD_NS * 1000 / 3);
	while (sclh > 0 &&
	       ((u64)scll + 1) * tick_ps + fall_ps < min_low_ps) {
		scll++;
		sclh--;
	}

	scldel = scll / 3;
	if (scldel > 15) {
		scldel = 15;
	} else if (scldel < 5) {
		scldel = 5;
	}
	sdadel = scldel - 4;
	if (sdadel > 10) {
		sdadel = 10;
	} else if (sdadel < 1) {
		sdadel = 1;
	}
	if (scldel <= sdadel + 5) {
		scldel = sdadel + 5;
	}

	if (scll > 255 || sclh > 255 || scldel > 15 || sdadel > 15) {
		return -EINVAL;
	}

	reg = ((prescalar - 1) << LS2010_I2C_TIMINGR_PRESC_SHIFT) |
	      ((u32)scldel << LS2010_I2C_TIMINGR_SCLDEL_SHIFT) |
	      ((u32)sdadel << LS2010_I2C_TIMINGR_SDADEL_SHIFT) |
	      ((u32)sclh << LS2010_I2C_TIMINGR_SCLH_SHIFT) |
	      (u32)scll;
	*timingr = reg;

	return 0;
}


static void ls2010_i2c_hw_init(struct ls2010_i2c_priv *priv)
{
	void __iomem *base = priv->base;
	u32 i;

	writel(0, base + LS2010_I2C_CR1);
	udelay(1);
	writel(priv->timingr, base + LS2010_I2C_TIMINGR);
	writel(0xffffffff, base + LS2010_I2C_CFR);
	writel(0xffffffff, base + LS2010_I2C_ICR);
	for (i = 0; i < LS2010_I2C_FIFO_DEPTH; i++) {
		if (!(readl(base + LS2010_I2C_SR) & LS2010_I2C_SR_RXNE)) {
			break;
		}
		(void)readb(base + LS2010_I2C_RXDR);
	}

	writel(LS2010_I2C_CR1_ENABLE, base + LS2010_I2C_CR1);
}

static int ls2010_i2c_wait(struct ls2010_i2c_priv *priv, u32 mask, u32 *status)
{
	ulong start = get_timer(0);
	u32 sr;

	do {
		sr = readl(priv->base + LS2010_I2C_SR);
		if (sr & (mask | LS2010_I2C_SR_ERR_MASK)) {
			*status = sr;
			return 0;
		}
		udelay(1);
	} while (get_timer(start) <= LS2010_I2C_TIMEOUT_MS);

	*status = sr;
	return -ETIMEDOUT;
}

static int ls2010_i2c_status_err(u32 sr)
{
	if (!(sr & LS2010_I2C_SR_ERR_MASK)) {
		return 0;
	}
	if (sr & LS2010_I2C_SR_NACKF) {
		return -EREMOTEIO;
	}
	if (sr & LS2010_I2C_SR_TIMEOUT) {
		return -ETIMEDOUT;
	}
	return -EIO;
}

static int ls2010_i2c_abort(struct ls2010_i2c_priv *priv)
{
	void __iomem *base = priv->base;
	ulong start;
	u32 sr;

	writel(0xffffffff, base + LS2010_I2C_CFR);
	writel(0xffffffff, base + LS2010_I2C_ICR);
	writel(readl(base + LS2010_I2C_CR2) | LS2010_I2C_CR2_STOP,
	       base + LS2010_I2C_CR2);
	start = get_timer(0);
	do {
		sr = readl(base + LS2010_I2C_SR);
		if ((sr & LS2010_I2C_SR_STOPF) && !(sr & LS2010_I2C_SR_BUSY)) {
			return 0;
		}
		udelay(1);
	} while (get_timer(start) <= LS2010_I2C_TIMEOUT_MS);

	return -ETIMEDOUT;
}

static int ls2010_i2c_xfer(struct udevice *bus, struct i2c_msg *msg, int nmsgs)
{
	struct ls2010_i2c_priv *priv = dev_get_priv(bus);
	void __iomem *base = priv->base;
	int i;
	int j;
	int ret;
	int abort_ret;
	u32 sr;

	if (!msg || nmsgs < 1) {
		return -EINVAL;
	}

	for (i = 0; i < nmsgs; i++) {
		if (msg[i].addr > 0x7f) {
			return -EINVAL;
		}
		if (msg[i].flags & ~I2C_M_RD) {
			return -EPROTO;
		}
		if (msg[i].len > LS2010_I2C_MAX_NBYTES) {
			return -EINVAL;
		}
		if (nmsgs > 1 && !msg[i].len) {
			return -EINVAL;
		}
		if (msg[i].len && !msg[i].buf) {
			return -EINVAL;
		}
	}

	ls2010_i2c_hw_init(priv);

	for (i = 0; i < nmsgs; i++) {
		struct i2c_msg *m = &msg[i];
		bool read = !!(m->flags & I2C_M_RD);
		bool last = (i == nmsgs - 1);
		u32 cr2;

		cr2 = ((u32)m->addr << 1) | LS2010_I2C_CR2_START;
		if (read) {
			cr2 |= LS2010_I2C_CR2_RD_WRN;
		}
		if (m->len) {
			cr2 |= (u32)m->len << LS2010_I2C_CR2_NBYTES_SHIFT;
		}

		if (!m->len) {
			cr2 |= LS2010_I2C_CR2_STOP;
			writel(cr2, base + LS2010_I2C_CR2);
			ret = ls2010_i2c_wait(priv, LS2010_I2C_SR_STOPF, &sr);
			if (ret) {
				goto err;
			}
			ret = ls2010_i2c_status_err(sr);
			if (ret) {
				goto err;
			}
			break;
		}

		writel(cr2, base + LS2010_I2C_CR2);

		if (read) {
			for (j = 0; j < m->len; j++) {
				ret = ls2010_i2c_wait(priv, LS2010_I2C_SR_RXNE,
						      &sr);
				if (ret) {
					goto err;
				}
				ret = ls2010_i2c_status_err(sr);
				if (ret) {
					goto err;
				}
				m->buf[j] = readb(base + LS2010_I2C_RXDR);
			}
		} else {
			for (j = 0; j < m->len; j++) {
				ret = ls2010_i2c_wait(priv, LS2010_I2C_SR_TXE,
						      &sr);
				if (ret) {
					goto err;
				}
				ret = ls2010_i2c_status_err(sr);
				if (ret) {
					goto err;
				}
				writeb(m->buf[j], base + LS2010_I2C_TXDR);
			}
		}

		ret = ls2010_i2c_wait(priv, LS2010_I2C_SR_TC, &sr);
		if (ret) {
			goto err;
		}
		ret = ls2010_i2c_status_err(sr);
		if (ret) {
			goto err;
		}
		writel(LS2010_I2C_SR_TC, base + LS2010_I2C_ICR);

		if (last) {
			writel(readl(base + LS2010_I2C_CR2) |
			       LS2010_I2C_CR2_STOP, base + LS2010_I2C_CR2);
			ret = ls2010_i2c_wait(priv, LS2010_I2C_SR_STOPF, &sr);
			if (ret) {
				goto err;
			}
			ret = ls2010_i2c_status_err(sr);
			if (ret) {
				goto err;
			}
		}
	}

	writel(0xffffffff, base + LS2010_I2C_CFR);
	writel(0xffffffff, base + LS2010_I2C_ICR);

	return 0;

err:
	abort_ret = ls2010_i2c_abort(priv);
	if (abort_ret) {
		pr_err("ls2010: i2c abort failed: %d\n", abort_ret);
	}
	return ret;
}

static int ls2010_i2c_set_bus_speed(struct udevice *bus, unsigned int speed)
{
	struct ls2010_i2c_priv *priv = dev_get_priv(bus);
	u32 timingr;
	int ret;

	ret = ls2010_i2c_calc_timing(priv->clk_freq, speed, &timingr);
	if (ret) {
		return ret;
	}

	priv->timingr = timingr;
	ls2010_i2c_hw_init(priv);

	return 0;
}

static int ls2010_i2c_probe(struct udevice *dev)
{
	struct ls2010_i2c_priv *priv = dev_get_priv(dev);
	unsigned long long rate;
	u32 speed;
	u32 timingr;
	int ret;
	int cleanup_ret;

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base) {
		return -EINVAL;
	}

	ret = pinctrl_select_state(dev, "default");
	if (ret) {
		return ret;
	}

	ret = clk_get_by_name(dev, "apb", &priv->clk);
	if (ret) {
		return ret;
	}
	ret = clk_enable(&priv->clk);
	if (ret) {
		return ret;
	}
	priv->clk_enabled = true;

	rate = (unsigned long long)clk_get_rate(&priv->clk);
	if (!rate || rate > 0xffffffffULL) {
		ret = -EINVAL;
		goto err_clk;
	}
	priv->clk_freq = (u32)rate;

	ret = reset_get_by_name(dev, "i2c", &priv->rst);
	if (ret) {
		goto err_clk;
	}
	priv->has_rst = true;

	ret = reset_assert(&priv->rst);
	if (ret) {
		goto err_reset;
	}
	udelay(10);
	ret = reset_deassert(&priv->rst);
	if (ret) {
		goto err_reset;
	}
	udelay(10);

	speed = dev_read_u32_default(dev, "clock-frequency",
				     LS2010_I2C_DEFAULT_SPEED);
	ret = ls2010_i2c_calc_timing(priv->clk_freq, speed, &timingr);
	if (ret) {
		goto err_reset;
	}
	priv->timingr = timingr;

	ls2010_i2c_hw_init(priv);

	return 0;

err_reset:
	if (priv->has_rst) {
		cleanup_ret = reset_assert(&priv->rst);
		if (cleanup_ret) {
			pr_err("ls2010: i2c reset assert cleanup failed: %d\n",
			       cleanup_ret);
		}
		cleanup_ret = reset_free(&priv->rst);
		if (cleanup_ret) {
			pr_err("ls2010: i2c reset free cleanup failed: %d\n",
			       cleanup_ret);
		}
		priv->has_rst = false;
	}
err_clk:
	if (priv->clk_enabled) {
		cleanup_ret = clk_disable(&priv->clk);
		if (cleanup_ret) {
			pr_err("ls2010: i2c clock disable cleanup failed: %d\n",
			       cleanup_ret);
		}
		priv->clk_enabled = false;
	}
	return ret;
}

static int ls2010_i2c_remove(struct udevice *dev)
{
	struct ls2010_i2c_priv *priv = dev_get_priv(dev);
	int ret;
	int err = 0;

	if (priv->has_rst) {
		ret = reset_assert(&priv->rst);
		if (ret) {
			pr_err("ls2010: i2c reset assert failed: %d\n", ret);
			err = ret;
		}
		ret = reset_free(&priv->rst);
		if (ret) {
			pr_err("ls2010: i2c reset free failed: %d\n", ret);
			if (!err) {
				err = ret;
			}
		}
		priv->has_rst = false;
	}

	if (priv->clk_enabled) {
		ret = clk_disable(&priv->clk);
		if (ret) {
			pr_err("ls2010: i2c clock disable failed: %d\n", ret);
			if (!err) {
				err = ret;
			}
		}
		priv->clk_enabled = false;
	}

	return err;
}

static const struct dm_i2c_ops ls2010_i2c_ops = {
	.xfer		= ls2010_i2c_xfer,
	.set_bus_speed	= ls2010_i2c_set_bus_speed,
};

static const struct udevice_id ls2010_i2c_ids[] = {
	{ .compatible = "linkedsemi,ls2010-i2c" },
	{ }
};

U_BOOT_DRIVER(i2c_linkedsemi) = {
	.name = "i2c_linkedsemi",
	.id = UCLASS_I2C,
	.of_match = ls2010_i2c_ids,
	.probe = ls2010_i2c_probe,
	.remove = ls2010_i2c_remove,
	.priv_auto = sizeof(struct ls2010_i2c_priv),
	.ops = &ls2010_i2c_ops,
};
