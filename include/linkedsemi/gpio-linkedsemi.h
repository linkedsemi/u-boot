// SPDX-License-Identifier: GPL-2.0+
#ifndef __GPIO_LINKEDSEMI_H
#define __GPIO_LINKEDSEMI_H

struct udevice;

#define LS_IRQ_TYPE_EDGE_RISING		0x01
#define LS_IRQ_TYPE_EDGE_FALLING	0x02
#define LS_IRQ_TYPE_EDGE_BOTH		(LS_IRQ_TYPE_EDGE_RISING | \
					 LS_IRQ_TYPE_EDGE_FALLING)

int ls_gpio_irq_enable(struct udevice *dev, unsigned int offset);

int ls_gpio_irq_disable(struct udevice *dev, unsigned int offset);

int ls_gpio_irq_set_type(struct udevice *dev, unsigned int offset,
			 unsigned int type);

int ls_gpio_irq_clear(struct udevice *dev, unsigned int offset);

int ls_gpio_irq_pending(struct udevice *dev, unsigned int offset);

int ls_gpio_debounce_set(struct udevice *dev, unsigned int offset,
			 bool enable, unsigned int period_us);

#endif
