


#include <asm/gpio.h>
#include <asm/io.h>
#include <div64.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <linkedsemi/gpio-linkedsemi.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <regmap.h>
#include <syscon.h>



#define LS_GPIO_O		0x0c8
#define LS_GPIO_OE		0x0ec
#define LS_GPIO_I		0x110
#define LS_GPIO_IE		0x134
#define LS_GPIO_ODE		0x17c
#define LS_GPIO_PU_BASE		0x1a0
#define LS_GPIO_PD_BASE		0x1cc
#define LS_GPIO_AIO_AE		0x514
#define LS_GPIO_AIO_GRP		8
#define LS_GPIO_AIO_BIT0	5
#define LS_GPIO_AIO_NR		8
#define LS_GPIO_AIO_AE_BIT0	16


#define LS_INTR_SEL		0x2d0
#define LS_INTR0_MSK_BASE	0x2d4
#define LS_INTR0_CLR_BASE	0x31c
#define LS_INTR0_RAW_BASE	0x364
#define LS_INTR0_STT_BASE	0x3ac


#define LS_INTR1_MSK_BASE	0x3f4
#define LS_INTR1_CLR_BASE	0x43c


#define LS_EXTI1_BASE		0xF00
#define LS_EXTI2_BASE		0xE00
#define LS_EXTI3_BASE		0xD00
#define LS_EXTI4_BASE		0xC00


#define LS_EXTI_EIER		0x00	
#define LS_EXTI_EIDR		0x04	
#define LS_EXTI_EIVS		0x08	
#define LS_EXTI_ERIF		0x0c	
#define LS_EXTIEIFM		0x10	
#define LS_EXTI_EICR		0x14	
#define LS_EXTI_ERTS		0x18	
#define LS_EXTI_EFTS		0x1c	
#define LS_EXTI_ESWI		0x20	
#define LS_EXTI_EDTE		0x24	
#define LS_EXTI_EDB		0x28	
#define LS_EXTI_EDBC		0x2c	
#define LS_EXTI_EICFG0		0x30	
#define LS_EXTI_EICFG1		0x34	


#define LS_EXTI_LINE_MASK	GENMASK(19, 0)


#define LS_EXTI_DBC_CNT_MASK	GENMASK(5, 0)
#define LS_EXTI_DBC_PRE_MASK	GENMASK(23, 8)
#define LS_EXTI_DBC_CNT_MAX	0x3f	
#define LS_EXTI_DBC_PRE_MAX	0xffff	


#define LS_PINMUX_APB_CFG_OFF	0x20
#define LS_PINMUX_APB_CLK	BIT(14)


#define LS_EXTI_PCLK_HZ		6250000


#define LS_USEC_PER_SEC		1000000ULL
#define LS_NSEC_PER_SEC		1000000000ULL

#define LS_EXTI_NR_LINES	16	
#define LS_EXTI_NR_BLOCKS	4	
#define LS_INTR0_NR_REGS	19	

#define LS_GRP_STRIDE		0x4
#define LS_GPIO_NR_GROUPS	9
#define LS_GPIO_NPINS		254


#define LS_GRP2_PU_IL		0x1a8
#define LS_GRP2_PU_J		0x1ac
#define LS_GRP2_PU_K		0x1b0
#define LS_PU_GRP2_EXTRA	2


struct ls_grp2_pu_map {
	u8 bit_start;
	u8 bit_end;
	u32 reg;
	u8 reg_bit_start;
};

static const struct ls_grp2_pu_map ls_grp2_pu_table[] = {
	{  0,  8, LS_GRP2_PU_IL, 0 },	
	{  8, 16, LS_GRP2_PU_J,  0 },	
	{ 16, 24, LS_GRP2_PU_K,  0 },	
	{ 24, 32, LS_GRP2_PU_IL, 8 },	
};



struct ls_gpio_group {
	u8 base;	
	u8 ngpio;	
};

static const struct ls_gpio_group ls_groups[LS_GPIO_NR_GROUPS] = {
	{   0, 32 },	
	{  32, 28 },	
	{  60, 32 },	
	{  92, 32 },	
	{ 124, 32 },	
	{ 156, 32 },	
	{ 188, 28 },	
	{ 216, 25 },	
	{ 241, 13 },	
};


struct ls_grp67_remap {
	u8 from_grp;
	u8 from_start;
	u8 from_end;
	u8 to_grp;
	s8 delta;
};

static const struct ls_grp67_remap ls_grp67_remap[] = {
	
	{ 6, 16, 27, 7, -16 },
	
	{ 7,  0, 12, 7,  12 },
	
	{ 7, 13, 20, 6,   3 },
	
	{ 7, 21, 24, 6,   3 },
};


struct ls_exti_port {
	u8 base;
	u8 nbits;
	u8 block;
	u8 line0;
	u8 code;
};

static const struct ls_exti_port ls_exti_ports[] = {
	{   0, 8, 0,  0, 0 },	
	{   8, 8, 0,  8, 0 },	
	{  16, 8, 0,  0, 1 },	
	{  24, 8, 0,  8, 1 },	
	{  32, 8, 0,  0, 2 },	
	{  40, 8, 0,  8, 2 },	
	{  48, 8, 0,  0, 3 },	
	{  56, 4, 0,  8, 3 },	
	{  60, 8, 1,  0, 0 },	
	{  68, 8, 1,  8, 0 },	
	{  76, 8, 1,  0, 1 },	
	{  84, 8, 1,  8, 1 },	
	{  92, 8, 1,  0, 2 },	
	{ 100, 8, 1,  8, 2 },	
	{ 108, 8, 1,  0, 3 },	
	{ 116, 8, 1,  8, 3 },	
	{ 124, 8, 2,  0, 0 },	
	{ 132, 8, 2,  8, 0 },	
	{ 140, 8, 2,  0, 1 },	
	{ 148, 8, 2,  8, 1 },	
	{ 156, 8, 2,  0, 2 },	
	{ 164, 8, 2,  8, 2 },	
	{ 172, 8, 2,  0, 3 },	
	{ 180, 8, 2,  8, 3 },	
	{ 188, 8, 3,  0, 0 },	
	{ 196, 8, 3,  8, 0 },	
	{ 204, 8, 3,  0, 2 },	
	{ 212, 8, 3,  8, 2 },	
	{ 220, 8, 3,  0, 3 },	
	{ 228, 1, 3,  8, 3 },	
	{ 229, 8, 3,  0, 1 },	
	{ 237, 4, 3,  8, 1 },	
	{ 241, 5, 3,  9, 3 },	
	{ 246, 4, 0, 12, 3 },	
	{ 250, 4, 3, 12, 1 },	
};




enum ls_irq_path {
	LS_IRQ_PATH_INTR0,
	LS_IRQ_PATH_EXTI,
};

struct ls_gpio_priv {
	void __iomem *base;
	u32 exti_pclk_hz;
	enum ls_irq_path irq_path;
};



static void ls_pin_to_group(unsigned int offset, unsigned int *grp,
			    unsigned int *bit)
{
	int i;

	for (i = LS_GPIO_NR_GROUPS - 1; i >= 0; i--) {
		if (offset >= ls_groups[i].base) {
			unsigned int local = offset - ls_groups[i].base;
			unsigned int j;

			for (j = 0; j < ARRAY_SIZE(ls_grp67_remap); j++) {
				if (ls_grp67_remap[j].from_grp == i &&
				    local >= ls_grp67_remap[j].from_start &&
				    local <= ls_grp67_remap[j].from_end) {
					*grp = ls_grp67_remap[j].to_grp;
					*bit = local +
					       ls_grp67_remap[j].delta;
					return;
				}
			}
			*grp = i;
			*bit = local;
			return;
		}
	}
	*grp = 0;
	*bit = offset;
}



static inline u32 ls_read(struct ls_gpio_priv *priv, u32 off)
{
	return readl(priv->base + off);
}

static inline void ls_write(struct ls_gpio_priv *priv, u32 off, u32 val)
{
	writel(val, priv->base + off);
}

static inline u32 ls_rmw(struct ls_gpio_priv *priv, u32 off, u32 clr,
			 u32 set)
{
	u32 val = ls_read(priv, off);

	val &= ~clr;
	val |= set;
	ls_write(priv, off, val);
	return val;
}

static u32 ls_grp_reg(u32 base, unsigned int grp)
{
	return base + grp * LS_GRP_STRIDE;
}


static void ls_gpio_aio_digital_enable(struct ls_gpio_priv *priv,
				       unsigned int grp, unsigned int bit)
{
	unsigned int aio;

	if (grp != LS_GPIO_AIO_GRP)
		return;
	if (bit < LS_GPIO_AIO_BIT0 ||
	    bit >= LS_GPIO_AIO_BIT0 + LS_GPIO_AIO_NR)
		return;
	aio = bit - LS_GPIO_AIO_BIT0;
	ls_rmw(priv, LS_GPIO_AIO_AE, BIT(LS_GPIO_AIO_AE_BIT0 + aio), 0);
}




static u32 ls_pu_reg(unsigned int offset)
{
	unsigned int grp, bit;
	unsigned int i;

	ls_pin_to_group(offset, &grp, &bit);

	if (grp == 2) {
		for (i = 0; i < ARRAY_SIZE(ls_grp2_pu_table); i++) {
			if (bit >= ls_grp2_pu_table[i].bit_start &&
			    bit < ls_grp2_pu_table[i].bit_end)
				return ls_grp2_pu_table[i].reg;
		}
		return LS_GRP2_PU_IL;
	}

	if (grp <= 1)
		return LS_GPIO_PU_BASE + grp * LS_GRP_STRIDE;
	return LS_GPIO_PU_BASE + (grp + LS_PU_GRP2_EXTRA) * LS_GRP_STRIDE;
}

static u32 ls_pd_reg(unsigned int offset)
{
	unsigned int grp, bit;

	ls_pin_to_group(offset, &grp, &bit);
	return LS_GPIO_PD_BASE + grp * LS_GRP_STRIDE;
}


static unsigned int ls_pu_bit(unsigned int offset)
{
	unsigned int grp, bit;
	unsigned int i;

	ls_pin_to_group(offset, &grp, &bit);

	if (grp == 2) {
		for (i = 0; i < ARRAY_SIZE(ls_grp2_pu_table); i++) {
			if (bit >= ls_grp2_pu_table[i].bit_start &&
			    bit < ls_grp2_pu_table[i].bit_end)
				return (bit -
					ls_grp2_pu_table[i].bit_start) +
				       ls_grp2_pu_table[i].reg_bit_start;
		}
		return bit;
	}
	return bit;
}



static int ls_gpio_direction_input(struct udevice *dev, unsigned int offset)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int grp, bit;

	ls_pin_to_group(offset, &grp, &bit);
	ls_rmw(priv, ls_grp_reg(LS_GPIO_OE, grp), BIT(bit), 0);
	ls_rmw(priv, ls_grp_reg(LS_GPIO_IE, grp), 0, BIT(bit));

	return 0;
}

static int ls_gpio_direction_output(struct udevice *dev, unsigned int offset,
				    int value)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int grp, bit;

	ls_pin_to_group(offset, &grp, &bit);
	ls_rmw(priv, ls_grp_reg(LS_GPIO_ODE, grp), BIT(bit), 0);
	if (value)
		ls_rmw(priv, ls_grp_reg(LS_GPIO_O, grp), 0, BIT(bit));
	else
		ls_rmw(priv, ls_grp_reg(LS_GPIO_O, grp), BIT(bit), 0);
	ls_gpio_aio_digital_enable(priv, grp, bit);
	ls_rmw(priv, ls_grp_reg(LS_GPIO_OE, grp), 0, BIT(bit));
	ls_rmw(priv, ls_grp_reg(LS_GPIO_IE, grp), BIT(bit), 0);

	return 0;
}

static int ls_gpio_get_value(struct udevice *dev, unsigned int offset)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int grp, bit;

	ls_pin_to_group(offset, &grp, &bit);
	return !!(ls_read(priv, ls_grp_reg(LS_GPIO_I, grp)) & BIT(bit));
}

static int ls_gpio_set_value(struct udevice *dev, unsigned int offset,
			     int value)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int grp, bit;

	ls_pin_to_group(offset, &grp, &bit);
	if (value)
		ls_rmw(priv, ls_grp_reg(LS_GPIO_O, grp), 0, BIT(bit));
	else
		ls_rmw(priv, ls_grp_reg(LS_GPIO_O, grp), BIT(bit), 0);

	return 0;
}

static int ls_gpio_get_function(struct udevice *dev, unsigned int offset)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int grp, bit;

	ls_pin_to_group(offset, &grp, &bit);
	if (ls_read(priv, ls_grp_reg(LS_GPIO_OE, grp)) & BIT(bit))
		return GPIOF_OUTPUT;
	return GPIOF_INPUT;
}

static int ls_gpio_set_flags(struct udevice *dev, unsigned int offset,
			     ulong flags)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int grp, bit, pbit;
	u32 pu_reg, pd_reg;

	ls_pin_to_group(offset, &grp, &bit);
	pu_reg = ls_pu_reg(offset);
	pd_reg = ls_pd_reg(offset);
	pbit = ls_pu_bit(offset);

	
	if (flags & GPIOD_IS_OUT) {
		int value = !!(flags & GPIOD_IS_OUT_ACTIVE);

		if (flags & GPIOD_OPEN_DRAIN)
			ls_rmw(priv, ls_grp_reg(LS_GPIO_ODE, grp),
			       0, BIT(bit));
		else
			ls_rmw(priv, ls_grp_reg(LS_GPIO_ODE, grp),
			       BIT(bit), 0);
		if (value)
			ls_rmw(priv, ls_grp_reg(LS_GPIO_O, grp),
			       0, BIT(bit));
		else
			ls_rmw(priv, ls_grp_reg(LS_GPIO_O, grp),
			       BIT(bit), 0);
		ls_gpio_aio_digital_enable(priv, grp, bit);
		ls_rmw(priv, ls_grp_reg(LS_GPIO_OE, grp), 0, BIT(bit));
		ls_rmw(priv, ls_grp_reg(LS_GPIO_IE, grp), BIT(bit), 0);
	} else if (flags & GPIOD_IS_IN) {
		ls_rmw(priv, ls_grp_reg(LS_GPIO_OE, grp), BIT(bit), 0);
		ls_rmw(priv, ls_grp_reg(LS_GPIO_IE, grp), 0, BIT(bit));
	}

	
	if (flags & GPIOD_PULL_UP) {
		ls_rmw(priv, pd_reg, BIT(bit), 0);
		ls_rmw(priv, pu_reg, 0, BIT(pbit));
	}

	
	if (flags & GPIOD_PULL_DOWN) {
		ls_rmw(priv, pu_reg, BIT(pbit), 0);
		ls_rmw(priv, pd_reg, 0, BIT(bit));
	}

	
	if (!(flags & (GPIOD_PULL_UP | GPIOD_PULL_DOWN))) {
		ls_rmw(priv, pu_reg, BIT(pbit), 0);
		ls_rmw(priv, pd_reg, BIT(bit), 0);
	}

	
	if (flags & GPIOD_OPEN_DRAIN)
		ls_rmw(priv, ls_grp_reg(LS_GPIO_ODE, grp), 0, BIT(bit));

	return 0;
}






static int ls_gpio_to_exti(unsigned int offset, unsigned int *exti_idx,
			   unsigned int *exti_line, unsigned int *eicfg)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ls_exti_ports); i++) {
		const struct ls_exti_port *p = &ls_exti_ports[i];

		if (offset >= p->base && offset < p->base + p->nbits) {
			*exti_idx = p->block;
			*exti_line = p->line0 + offset - p->base;
			*eicfg = p->code;
			return 0;
		}
	}
	return -EINVAL;
}


static u32 ls_exti_base(unsigned int exti_idx)
{
	static const u32 exti_bases[LS_EXTI_NR_BLOCKS] = {
		LS_EXTI1_BASE,
		LS_EXTI2_BASE,
		LS_EXTI3_BASE,
		LS_EXTI4_BASE,
	};

	if (exti_idx >= LS_EXTI_NR_BLOCKS)
		exti_idx = LS_EXTI_NR_BLOCKS - 1;
	return exti_bases[exti_idx];
}


static void ls_exti_set_port(struct ls_gpio_priv *priv, unsigned int exti_idx,
			     unsigned int exti_line, unsigned int eicfg)
{
	u32 base = ls_exti_base(exti_idx);
	u32 reg, shift;

	if (exti_line < 8) {
		reg = base + LS_EXTI_EICFG0;
		shift = exti_line * 4;
	} else {
		reg = base + LS_EXTI_EICFG1;
		shift = (exti_line - 8) * 4;
	}

	ls_rmw(priv, reg, 0xf << shift, (eicfg & 0x3) << shift);
}




struct ls_intr0_map {
	u8 gpio_start;		
	u8 nbits_lo;		
	u8 nbits_hi;		
};

static const struct ls_intr0_map ls_intr0_table[LS_INTR0_NR_REGS] = {
	{   0, 8, 8 },	
	{  16, 8, 8 },	
	{  32, 8, 8 },	
	{  48, 8, 4 },	
	{  60, 8, 8 },	
	{  76, 8, 8 },	
	{  92, 8, 8 },	
	{ 108, 8, 8 },	
	{ 124, 8, 8 },	
	{ 140, 8, 8 },	
	{ 156, 8, 8 },	
	{ 172, 8, 8 },	
	{ 188, 8, 8 },	
	{ 229, 8, 4 },	
	{ 204, 8, 8 },	
	{ 220, 8, 1 },	
	{ 241, 5, 0 },	
	{ 246, 8, 0 },	
	{   0, 0, 0 },	
};


static int ls_gpio_to_intr0(unsigned int offset, unsigned int *reg_idx,
			    unsigned int *bit)
{
	unsigned int i;

	for (i = 0; i < LS_INTR0_NR_REGS; i++) {
		unsigned int total = ls_intr0_table[i].nbits_lo +
				     ls_intr0_table[i].nbits_hi;
		unsigned int start = ls_intr0_table[i].gpio_start;

		if (!total)
			continue;
		if (offset >= start && offset < start + total) {
			unsigned int local = offset - start;

			*reg_idx = i;
			if (local < ls_intr0_table[i].nbits_lo)
				*bit = local;
			else
				*bit = 8 + (local -
					    ls_intr0_table[i].nbits_lo);
			return 0;
		}
	}
	return -EINVAL;
}


static void ls_intr0_set_mask(struct ls_gpio_priv *priv, unsigned int reg_idx,
			      unsigned int bit, bool set)
{
	u32 reg = LS_INTR0_MSK_BASE + reg_idx * LS_GRP_STRIDE;
	u32 mask = BIT(bit);

	if (set)
		ls_rmw(priv, reg, 0, mask);
	else
		ls_rmw(priv, reg, mask, 0);
}


static void ls_intr0_clear(struct ls_gpio_priv *priv, unsigned int reg_idx,
			   u16 val)
{
	ls_write(priv, LS_INTR0_CLR_BASE + reg_idx * LS_GRP_STRIDE, val);
}


static u16 ls_intr0_read_status(struct ls_gpio_priv *priv,
				unsigned int reg_idx)
{
	return (u16)ls_read(priv, LS_INTR0_STT_BASE +
			    reg_idx * LS_GRP_STRIDE);
}




int ls_gpio_irq_enable(struct udevice *dev, unsigned int offset)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int reg_idx, bit;
	unsigned int exti_idx, exti_line, eicfg;

	if (priv->irq_path == LS_IRQ_PATH_INTR0) {
		if (ls_gpio_to_intr0(offset, &reg_idx, &bit))
			return -EINVAL;

		
		ls_intr0_set_mask(priv, reg_idx, bit, true);
		return 0;
	}

	if (ls_gpio_to_exti(offset, &exti_idx, &exti_line, &eicfg))
		return -EINVAL;

	ls_exti_set_port(priv, exti_idx, exti_line, eicfg);
	ls_write(priv, ls_exti_base(exti_idx) + LS_EXTI_EIER,
		 BIT(exti_line));

	return 0;
}


int ls_gpio_irq_disable(struct udevice *dev, unsigned int offset)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int reg_idx, bit;
	unsigned int exti_idx, exti_line, eicfg;

	if (priv->irq_path == LS_IRQ_PATH_INTR0) {
		if (ls_gpio_to_intr0(offset, &reg_idx, &bit))
			return -EINVAL;

		
		ls_intr0_set_mask(priv, reg_idx, bit, false);
		return 0;
	}

	if (ls_gpio_to_exti(offset, &exti_idx, &exti_line, &eicfg))
		return -EINVAL;

	ls_write(priv, ls_exti_base(exti_idx) + LS_EXTI_EIDR,
		 BIT(exti_line));

	return 0;
}


int ls_gpio_irq_set_type(struct udevice *dev, unsigned int offset,
			 unsigned int type)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int exti_idx, exti_line, eicfg;
	u32 base, bit;

	if (priv->irq_path != LS_IRQ_PATH_EXTI)
		return -EOPNOTSUPP;

	if (ls_gpio_to_exti(offset, &exti_idx, &exti_line, &eicfg))
		return -EINVAL;

	base = ls_exti_base(exti_idx);
	bit = BIT(exti_line);

	ls_exti_set_port(priv, exti_idx, exti_line, eicfg);

	
	ls_rmw(priv, base + LS_EXTI_ERTS, bit, 0);
	ls_rmw(priv, base + LS_EXTI_EFTS, bit, 0);

	switch (type) {
	case LS_IRQ_TYPE_EDGE_RISING:
		ls_rmw(priv, base + LS_EXTI_ERTS, 0, bit);
		break;
	case LS_IRQ_TYPE_EDGE_FALLING:
		ls_rmw(priv, base + LS_EXTI_EFTS, 0, bit);
		break;
	case LS_IRQ_TYPE_EDGE_BOTH:
		ls_rmw(priv, base + LS_EXTI_ERTS, 0, bit);
		ls_rmw(priv, base + LS_EXTI_EFTS, 0, bit);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}


int ls_gpio_irq_clear(struct udevice *dev, unsigned int offset)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int reg_idx, bit;
	unsigned int exti_idx, exti_line, eicfg;

	if (priv->irq_path == LS_IRQ_PATH_INTR0) {
		if (ls_gpio_to_intr0(offset, &reg_idx, &bit))
			return -EINVAL;

		
		ls_intr0_clear(priv, reg_idx, BIT(bit));
		return 0;
	}

	if (ls_gpio_to_exti(offset, &exti_idx, &exti_line, &eicfg))
		return -EINVAL;

	ls_write(priv, ls_exti_base(exti_idx) + LS_EXTI_EICR,
		 BIT(exti_line));

	return 0;
}


int ls_gpio_irq_pending(struct udevice *dev, unsigned int offset)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int reg_idx, bit;
	unsigned int exti_idx, exti_line, eicfg;
	u32 status;

	if (priv->irq_path == LS_IRQ_PATH_INTR0) {
		if (ls_gpio_to_intr0(offset, &reg_idx, &bit))
			return -EINVAL;

		status = ls_intr0_read_status(priv, reg_idx);
		return (status & BIT(bit)) ? 1 : 0;
	}

	if (ls_gpio_to_exti(offset, &exti_idx, &exti_line, &eicfg))
		return -EINVAL;

	status = ls_read(priv, ls_exti_base(exti_idx) + LS_EXTIEIFM);
	return (status & BIT(exti_line)) ? 1 : 0;
}


static u32 ls_exti_dbc_encode(struct udevice *dev, u32 pclk_hz,
			      unsigned int usec, u64 *filter_ns)
{
	const u64 max_cycles = (u64)(LS_EXTI_DBC_CNT_MAX + 1) *
			       (LS_EXTI_DBC_PRE_MAX + 1);
	u64 cycles = DIV_ROUND_UP_ULL((u64)usec * pclk_hz, LS_USEC_PER_SEC);
	u64 best = U64_MAX;
	u32 best_cnt = 0, best_pre = 0;
	u32 cnt;

	cycles = max_t(u64, cycles, 1);
	if (cycles > max_cycles) {
		u64 max_us = DIV_ROUND_UP_ULL(max_cycles * LS_USEC_PER_SEC,
					      pclk_hz);

		dev_warn(dev, "debounce %u us clamped to %llu us at %u Hz\n",
			 usec, max_us, pclk_hz);
		cycles = max_cycles;
	}

	for (cnt = 0; cnt <= LS_EXTI_DBC_CNT_MAX; cnt++) {
		u64 pre = DIV_ROUND_UP_ULL(cycles, cnt + 1);
		u64 window;

		
		if (pre > LS_EXTI_DBC_PRE_MAX + 1)
			continue;

		window = pre * (cnt + 1);
		if (window < best) {
			best = window;
			best_cnt = cnt;
			best_pre = pre - 1;
		}
	}

	*filter_ns = DIV_ROUND_UP_ULL(best * LS_NSEC_PER_SEC, pclk_hz);

	return FIELD_PREP(LS_EXTI_DBC_PRE_MASK, best_pre) |
	       FIELD_PREP(LS_EXTI_DBC_CNT_MASK, best_cnt);
}


int ls_gpio_debounce_set(struct udevice *dev, unsigned int offset,
			 bool enable, unsigned int period_us)
{
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	unsigned int exti_idx, exti_line, eicfg;
	u32 base, bit, en, db, restart, masked, dbc = 0;
	u64 filter_ns = 0;
	unsigned long wait_us;

	if (priv->irq_path != LS_IRQ_PATH_EXTI)
		return -EOPNOTSUPP;

	if (ls_gpio_to_exti(offset, &exti_idx, &exti_line, &eicfg))
		return -EINVAL;

	base = ls_exti_base(exti_idx);
	bit = BIT(exti_line);

	en = ls_read(priv, base + LS_EXTI_EIVS);
	db = ls_read(priv, base + LS_EXTI_EDB);

	
	if (!enable && !(db & bit))
		return 0;

	if (enable)
		dbc = ls_exti_dbc_encode(dev, priv->exti_pclk_hz, period_us,
					 &filter_ns);

	
	restart = bit;
	if (enable)
		restart |= db;
	masked = en & restart;
	if (masked)
		ls_write(priv, base + LS_EXTI_EIDR, masked);

	if (enable) {
		
		ls_write(priv, base + LS_EXTI_EDB, 0);
		ls_write(priv, base + LS_EXTI_EDBC, dbc);
	}

	db = enable ? db | bit : db & ~bit;
	ls_write(priv, base + LS_EXTI_EDB, db);

	if (!enable) {
		
		ls_write(priv, base + LS_EXTI_EICR, bit);
		if (masked)
			ls_write(priv, base + LS_EXTI_EIER, masked);
		return 0;
	}

	
	wait_us = DIV_ROUND_UP_ULL(filter_ns, 1000);
	wait_us += DIV_ROUND_UP_ULL(6ULL * LS_USEC_PER_SEC,
				    priv->exti_pclk_hz);
	wait_us += 1;
	udelay(wait_us);

	
	ls_write(priv, base + LS_EXTI_EICR, restart & db);
	if (en)
		ls_write(priv, base + LS_EXTI_EIER, en);

	return 0;
}

static const struct dm_gpio_ops ls_gpio_ops = {
	.direction_input	= ls_gpio_direction_input,
	.direction_output	= ls_gpio_direction_output,
	.get_value		= ls_gpio_get_value,
	.set_value		= ls_gpio_set_value,
	.get_function		= ls_gpio_get_function,
	.set_flags		= ls_gpio_set_flags,
};



static int ls_gpio_probe(struct udevice *dev)
{
	struct gpio_dev_priv *uc_priv = dev_get_uclass_priv(dev);
	struct ls_gpio_priv *priv = dev_get_priv(dev);
	const char *path;
	struct regmap *map;
	unsigned int i;
	u32 hz;
	int ret;

	uc_priv->bank_name = "gpio";
	ofnode_read_u32(dev_ofnode(dev), "ngpios", &uc_priv->gpio_count);
	if (!uc_priv->gpio_count)
		uc_priv->gpio_count = LS_GPIO_NPINS;

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;

	
	priv->irq_path = LS_IRQ_PATH_INTR0;
	path = dev_read_string(dev, "linkedsemi,irq-path");
	if (path) {
		if (!strcmp(path, "exti"))
			priv->irq_path = LS_IRQ_PATH_EXTI;
		else if (strcmp(path, "intr0"))
			dev_err(dev,
				"unknown linkedsemi,irq-path \"%s\", using intr0\n",
				path);
	}

	
	priv->exti_pclk_hz = LS_EXTI_PCLK_HZ;
	if (!ofnode_read_u32(dev_ofnode(dev), "linkedsemi,exti-pclk-hz", &hz)) {
		if (!hz) {
			dev_err(dev, "linkedsemi,exti-pclk-hz is 0\n");
			return -EINVAL;
		}
		priv->exti_pclk_hz = hz;
	}

	
	map = syscon_regmap_lookup_by_phandle(dev, "linkedsemi,pinmux-syscon");
	if (IS_ERR(map)) {
		ret = PTR_ERR(map);
		if (priv->irq_path != LS_IRQ_PATH_EXTI) {
			dev_warn(dev,
				 "no pinmux syscon (%d), gate not managed\n",
				 ret);
		} else {
			dev_err(dev,
				"EXTI needs linkedsemi,pinmux-syscon (%d)\n",
				ret);
			return ret;
		}
	} else {
		ret = regmap_update_bits(map, LS_PINMUX_APB_CFG_OFF,
					 LS_PINMUX_APB_CLK, LS_PINMUX_APB_CLK);
		if (ret) {
			dev_err(dev,
				"failed to enable pin_mux_apb_clk (%d)\n", ret);
			return ret;
		}
	}

	
	ls_rmw(priv, LS_INTR_SEL, BIT(0) | BIT(1), 0);
	
	for (i = 0; i < LS_INTR0_NR_REGS - 1; i++) {
		ls_write(priv, LS_INTR1_MSK_BASE + i * LS_GRP_STRIDE, 0);
		ls_write(priv, LS_INTR1_CLR_BASE + i * LS_GRP_STRIDE,
			 0xffffffff);
		ls_write(priv, LS_INTR0_MSK_BASE + i * LS_GRP_STRIDE, 0);
		ls_write(priv, LS_INTR0_CLR_BASE + i * LS_GRP_STRIDE,
			 0xffffffff);
	}
	for (i = 0; i < LS_EXTI_NR_BLOCKS; i++) {
		u32 base = ls_exti_base(i);

		ls_write(priv, base + LS_EXTI_EIDR, LS_EXTI_LINE_MASK);
		ls_write(priv, base + LS_EXTI_EICR, LS_EXTI_LINE_MASK);
		ls_write(priv, base + LS_EXTI_ERTS, 0);
		ls_write(priv, base + LS_EXTI_EFTS, 0);
		ls_write(priv, base + LS_EXTI_EDB, 0);
		ls_write(priv, base + LS_EXTI_EDBC, 0);
		ls_write(priv, base + LS_EXTI_EICFG0, 0);
		ls_write(priv, base + LS_EXTI_EICFG1, 0);
	}

	
	if (priv->irq_path == LS_IRQ_PATH_INTR0)
		ls_rmw(priv, LS_INTR_SEL, 0, BIT(0));

	return 0;
}

static const struct udevice_id ls_gpio_ids[] = {
	{ .compatible = "linkedsemi,ls2010-gpio" },
	{ }
};

U_BOOT_DRIVER(gpio_linkedsemi) = {
	.name		= "gpio-linkedsemi",
	.id		= UCLASS_GPIO,
	.of_match	= ls_gpio_ids,
	.ops		= &ls_gpio_ops,
	.probe		= ls_gpio_probe,
	.priv_auto	= sizeof(struct ls_gpio_priv),
};
