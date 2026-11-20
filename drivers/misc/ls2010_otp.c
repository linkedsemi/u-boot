// SPDX-License-Identifier: GPL-2.0+
/*
 * Linkedsemi LS2010 Secure OTP driver
 *
 * The LS2010 integrates a PUFsecurity PSRT_028CW03D_B53B Secure OTP.
 * The system-side AHB aperture is:
 *
 *   0x0000 - 0x07ff   OTP2 data (SYS_OTP_SIZE = 16 Kbit = 2 KiB)
 *   0x1100 - 0x113f   PIF
 *   0x1280 - 0x12ff   CFG
 *   0x1380 - ...      PTM (factory test)
 *
 * Only the OTP2 data window is exposed through UCLASS_MISC, which is the
 * backing device used by the U-Boot NVMEM helper (drivers/misc/nvmem.c).
 * The hardware only accepts 32-bit aligned accesses, so every byte access
 * is converted to an aligned 32-bit read-modify-write internally.
 *
 * Programming is irreversible: a cell can only change 0 -> 1.  Writes are
 * opt-in through "linkedsemi,writable-range" and use value semantics by
 * default.  "linkedsemi,relaxed-write" switches to mask semantics.
 */

#include <dm.h>
#include <dm/device_compat.h>
#include <dm/read.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <ls2010_otp.h>
#include <misc.h>
#include <regmap.h>
#include <syscon.h>
#include <asm/io.h>

#define LS2010_OTP2_OFFSET		0x0000
#define LS2010_OTP2_SIZE		(16 * 128)	/* 16 Kbit = 2048 B */
#define LS2010_PIF_OFFSET		0x1100
#define LS2010_CFG_OFFSET		0x1280
#define LS2010_PTM_OFFSET		0x1380

/* PIF/CFG/PTM are in the second page; the last register is PTM+0x34. */
#define LS2010_OTP_MIN_WINDOW		(LS2010_PTM_OFFSET + 0x34 + 4)

#define LS2010_CFG_VERSION		0x00
#define LS2010_CFG_INTRPT_ST		0x10
#define LS2010_CFG_STATUS		0x20
#define LS2010_CFG_INTRPT_PERM		BIT(4)
#define LS2010_CFG_INTRPT_EN_MASK	GENMASK(23, 16)

#define LS2010_PIF_TEST_FLAGS		0x00
#define LS2010_PIF_LCKWD		0x10
#define LS2010_PIF_SECRP_EN		0x20
#define LS2010_PIF_SECRP		0x24
#define LS2010_PIF_LV2LCK		0x5c

#define LS2010_SEG_SHIFT		7	/* 128 bytes per segment */
#define LS2010_SEG_BYTES		128U
#define LS2010_SEG_COUNT		16

/* SoC soft registers, outside the OTP aperture */
#define LS2010_SYS_OTP_HNONSEC		0x2f0

#define LS2010_OTP_VERSION_EXPECT	0x30d80002

#define LS2010_OTP_POLL_US		10
#define LS2010_OTP_TIMEOUT_US		200000

struct ls2010_otp_plat {
	struct udevice *dev;
	void __iomem *base;
	struct regmap *syscfg;
	u32 size;
	u32 write_start;
	u32 write_end;
	bool nonsecure;
	bool read_only;
	bool strict_write;
};

static int ls2010_otp_wait_ready(struct ls2010_otp_plat *plat)
{
	u32 v;

	return readl_poll_sleep_timeout(plat->base + LS2010_CFG_OFFSET +
					LS2010_CFG_STATUS, v,
					(v & (BIT(0) | BIT(1))) == 0,
					LS2010_OTP_POLL_US,
					LS2010_OTP_TIMEOUT_US);
}

static void ls2010_otp_clear_perm_irq(struct ls2010_otp_plat *plat)
{
	void __iomem *reg = plat->base + LS2010_CFG_OFFSET +
			    LS2010_CFG_INTRPT_ST;
	u32 v;

	/*
	 * CFG+0x10 packs intrpt_st[7:0] (RW1C) and intrpt_en[23:16] (RW)
	 * in one register.  Writing BIT(4) alone would also write 0 to the
	 * enable bits, so preserve them and write 0 to the other status
	 * bits (0 has no effect on a RW1C bit).
	 */
	v = readl(reg);
	v &= LS2010_CFG_INTRPT_EN_MASK;
	v |= LS2010_CFG_INTRPT_PERM;
	writel(v, reg);
}

static bool ls2010_lckwd_is_rw(u32 val)
{
	return val == 0 || val == 1 || val == 2 || val == 4 || val == 8;
}

/*
 * cde_lv2lck freezes the cde_lckwd register itself.  AN p37: values
 * 0000/0001/0010/0100/1000 are RW; every other value is RO.  It does not
 * change the OTP2 cell access policy (AN p38), so it is not part of the
 * data write permission check.
 */
static bool ls2010_lv2lck_is_rw(u32 val)
{
	return val == 0 || val == 1 || val == 2 || val == 4 || val == 8;
}

static const char *ls2010_lckwd_name(u32 val)
{
	if (ls2010_lckwd_is_rw(val))
		return "RW";
	if (val == 3 || val == 7 || val == 11)
		return "RO";
	return "NA";
}

static const char *ls2010_lv2lck_name(u32 val)
{
	return ls2010_lv2lck_is_rw(val) ? "RW" : "RO";
}

static u32 ls2010_otp_lv2_entry(struct ls2010_otp_plat *plat, u32 seg)
{
	u32 v = readl(plat->base + LS2010_PIF_OFFSET + LS2010_PIF_LV2LCK);

	return (v >> ((seg / 8) * 4)) & 0xf;
}

static int ls2010_otp_check_write(struct ls2010_otp_plat *plat, u32 off)
{
	u32 seg = off >> LS2010_SEG_SHIFT;
	u32 lck, val;

	if (seg >= LS2010_SEG_COUNT)
		return -EINVAL;

	lck = readl(plat->base + LS2010_PIF_OFFSET + LS2010_PIF_LCKWD +
		    (seg / 8) * 4);
	val = (lck >> ((seg % 8) * 4)) & 0xf;
	if (!ls2010_lckwd_is_rw(val))
		return -EACCES;

	if (plat->nonsecure) {
		u32 secen, secrp, nib;

		secen = readl(plat->base + LS2010_PIF_OFFSET +
			      LS2010_PIF_SECRP_EN) >> 28;
		secrp = readl(plat->base + LS2010_PIF_OFFSET +
			      LS2010_PIF_SECRP);
		nib = (secrp >> ((seg / 4) * 4)) & 0xf;

		/*
		 * The secure range is active when at least two of the four
		 * protection bits are set.  A non-secure access to a secure
		 * segment is rejected.
		 */
		if (secen && (secen & (secen - 1)) &&
		    !(nib == 0 || nib == 1 || nib == 2 || nib == 4 ||
		      nib == 8))
			return -EACCES;
	}

	return 0;
}

static int ls2010_otp_read(struct udevice *dev, int offset, void *buf,
			   int size)
{
	struct ls2010_otp_plat *plat = dev_get_plat(dev);
	u8 *out = buf;
	u32 pos, end;
	int ret = 0;

	if (offset < 0 || size < 0)
		return -EINVAL;
	if ((u32)offset > plat->size ||
	    (u32)size > plat->size - (u32)offset)
		return -EINVAL;
	if (!size)
		return 0;

	end = (u32)offset + (u32)size;
	for (pos = (u32)offset; pos < end;) {
		u32 wa = pos & ~3U;
		u32 hi = min_t(u32, end, wa + 4);
		u8 tmp[4];
		u32 v;

		ret = ls2010_otp_wait_ready(plat);
		if (ret)
			break;

		v = readl(plat->base + LS2010_OTP2_OFFSET + wa);
		memcpy(tmp, &v, sizeof(v));
		memcpy(out + (pos - (u32)offset), tmp + (pos - wa), hi - pos);
		pos = hi;
	}

	return ret ? ret : size;
}

static int ls2010_otp_write_word(struct ls2010_otp_plat *plat,
				 const u8 *buf, u32 off, u32 pos, u32 hi)
{
	u32 wa = pos & ~3U;
	u32 want = 0;
	u32 old, prog, rb;
	u32 i;
	int ret;

	ret = ls2010_otp_wait_ready(plat);
	if (ret)
		return ret;

	ret = ls2010_otp_check_write(plat, wa);
	if (ret)
		return ret;

	old = readl(plat->base + LS2010_OTP2_OFFSET + wa);

	for (i = pos; i < hi; i++)
		want |= (u32)buf[i - off] << ((i - wa) * 8);

	if (plat->strict_write) {
		for (i = pos; i < hi; i++) {
			u8 have = (old >> ((i - wa) * 8)) & 0xff;
			u8 want_byte = buf[i - off];

			if (have & (u8)~want_byte) {
				dev_err(plat->dev,
					"cannot clear bits at 0x%x: have %02x want %02x\n",
					i, have, want_byte);
				return -EIO;
			}
		}
	}

	prog = want & ~old;
	if (prog) {
		/*
		 * The IP generates the programming pulse and keeps busy set
		 * until it completes.  Provisioning code must make sure a
		 * watchdog cannot reset the SoC during this window.
		 */
		ls2010_otp_clear_perm_irq(plat);
		writel(prog, plat->base + LS2010_OTP2_OFFSET + wa);
	}

	ret = ls2010_otp_wait_ready(plat);
	if (ret)
		return ret;

	rb = readl(plat->base + LS2010_OTP2_OFFSET + wa);
	if (plat->strict_write) {
		for (i = pos; i < hi; i++) {
			u8 have = (rb >> ((i - wa) * 8)) & 0xff;

			if (have != buf[i - off])
				return -EIO;
		}
	} else if ((rb & want) != want) {
		return -EIO;
	}

	if (prog && (readl(plat->base + LS2010_CFG_OFFSET +
			   LS2010_CFG_INTRPT_ST) & LS2010_CFG_INTRPT_PERM)) {
		ls2010_otp_clear_perm_irq(plat);
		return -EACCES;
	}

	return 0;
}

static int ls2010_otp_write(struct udevice *dev, int offset, const void *buf,
			    int size)
{
	struct ls2010_otp_plat *plat = dev_get_plat(dev);
	u32 pos, end;
	int ret = 0;

	if (plat->read_only)
		return -EROFS;
	if (offset < 0 || size < 0)
		return -EINVAL;
	if ((u32)offset < plat->write_start ||
	    (u32)offset > plat->size ||
	    (u32)size > plat->size - (u32)offset ||
	    (u32)offset + (u32)size > plat->write_end)
		return -EACCES;
	if (!size)
		return 0;

	end = (u32)offset + (u32)size;
	for (pos = (u32)offset; pos < end;) {
		u32 wa = pos & ~3U;
		u32 hi = min_t(u32, end, wa + 4);

		ret = ls2010_otp_write_word(plat, buf, (u32)offset, pos, hi);
		if (ret)
			break;
		pos = hi;
	}

	return ret ? ret : size;
}

static int ls2010_otp_get_policy(struct udevice *dev, u32 seg, u32 *policy)
{
	struct ls2010_otp_plat *plat = dev_get_plat(dev);
	u32 lck, val;

	if (seg >= LS2010_SEG_COUNT || !policy)
		return -EINVAL;

	lck = readl(plat->base + LS2010_PIF_OFFSET + LS2010_PIF_LCKWD +
		    (seg / 8) * 4);
	val = (lck >> ((seg % 8) * 4)) & 0xf;

	if (ls2010_lckwd_is_rw(val))
		*policy = LS2010_OTP_POLICY_RW;
	else if (val == 3 || val == 7 || val == 11)
		*policy = LS2010_OTP_POLICY_RO;
	else
		*policy = LS2010_OTP_POLICY_NA;

	return 0;
}

static int ls2010_otp_lock_seg(struct udevice *dev, u32 seg, u32 mode)
{
	struct ls2010_otp_plat *plat = dev_get_plat(dev);
	u32 reg, sh, w, cur, need, rb;
	int ret;

	if (seg >= LS2010_SEG_COUNT ||
	    (mode != LS2010_OTP_LOCK_RO && mode != LS2010_OTP_LOCK_NA))
		return -EINVAL;

	/* cde_lckwd is frozen once its cde_lv2lck entry is RO. */
	if (!ls2010_lv2lck_is_rw(ls2010_otp_lv2_entry(plat, seg)))
		return -EROFS;

	reg = LS2010_PIF_OFFSET + LS2010_PIF_LCKWD + (seg / 8) * 4;
	sh = (seg % 8) * 4;
	w = readl(plat->base + reg);
	cur = (w >> sh) & 0xf;

	/* Only RW -> RO -> NA is possible; clearing a lock bit is not. */
	if (cur & ~mode)
		return -EPERM;

	need = mode & ~cur;
	if (!need)
		return 0;

	writel(w | (need << sh), plat->base + reg);
	ret = ls2010_otp_wait_ready(plat);
	if (ret)
		return ret;

	rb = readl(plat->base + reg);
	if ((((rb >> sh) & 0xf) & mode) != mode)
		return -EIO;

	return 0;
}

static int ls2010_otp_lock_seg_lv2(struct udevice *dev, u32 seg)
{
	struct ls2010_otp_plat *plat = dev_get_plat(dev);
	u32 policy, sh, w, rb, cur;
	int ret;

	if (seg >= LS2010_SEG_COUNT)
		return -EINVAL;

	/* Lock the data (RO/NA) before freezing the lock word. */
	ret = ls2010_otp_get_policy(dev, seg, &policy);
	if (ret)
		return ret;
	if (policy == LS2010_OTP_POLICY_RW)
		return -EPERM;

	sh = (seg / 8) * 4;
	w = readl(plat->base + LS2010_PIF_OFFSET + LS2010_PIF_LV2LCK);
	cur = (w >> sh) & 0xf;
	if (!ls2010_lv2lck_is_rw(cur))
		return 0;

	writel(w | (0xf << sh), plat->base + LS2010_PIF_OFFSET +
	       LS2010_PIF_LV2LCK);
	ret = ls2010_otp_wait_ready(plat);
	if (ret)
		return ret;

	rb = readl(plat->base + LS2010_PIF_OFFSET + LS2010_PIF_LV2LCK);
	if (ls2010_lv2lck_is_rw((rb >> sh) & 0xf))
		return -EIO;

	return 0;
}

static int ls2010_otp_ioctl(struct udevice *dev, unsigned long request,
			    void *buf)
{
	switch (request) {
	case LS2010_OTP_IOCTL_GET_POLICY: {
		struct ls2010_otp_policy_arg *arg = buf;

		if (!arg)
			return -EINVAL;
		return ls2010_otp_get_policy(dev, arg->seg, &arg->policy);
	}
	case LS2010_OTP_IOCTL_LOCK_SEG: {
		struct ls2010_otp_lock_arg *arg = buf;

		if (!arg)
			return -EINVAL;
		return ls2010_otp_lock_seg(dev, arg->seg, arg->mode);
	}
	case LS2010_OTP_IOCTL_LOCK_SEG_LV2: {
		u32 *seg = buf;

		if (!seg)
			return -EINVAL;
		return ls2010_otp_lock_seg_lv2(dev, *seg);
	}
	default:
		return -ENOSYS;
	}
}

static void ls2010_otp_dump_state(struct udevice *dev,
				  struct ls2010_otp_plat *plat)
{
	u32 pif0, lck0, lck1, lv2, secen, secrp, intr, status;
	u32 frozen_rw = 0;
	int i;

	pif0 = readl(plat->base + LS2010_PIF_OFFSET + LS2010_PIF_TEST_FLAGS);
	lck0 = readl(plat->base + LS2010_PIF_OFFSET + LS2010_PIF_LCKWD);
	lck1 = readl(plat->base + LS2010_PIF_OFFSET + LS2010_PIF_LCKWD + 4);
	lv2 = readl(plat->base + LS2010_PIF_OFFSET + LS2010_PIF_LV2LCK);
	secen = readl(plat->base + LS2010_PIF_OFFSET + LS2010_PIF_SECRP_EN);
	secrp = readl(plat->base + LS2010_PIF_OFFSET + LS2010_PIF_SECRP);
	intr = readl(plat->base + LS2010_CFG_OFFSET + LS2010_CFG_INTRPT_ST);
	status = readl(plat->base + LS2010_CFG_OFFSET + LS2010_CFG_STATUS);

	dev_info(dev, "PIF+0x00=%08x lv2lck=%08x lckwd=%08x %08x secrp_en=%x secrp=%08x intrpt=%08x status=%08x\n",
		 pif0, lv2, lck0, lck1, secen >> 28, secrp, intr, status);

	if (!dev_read_bool(dev, "linkedsemi,dump-state"))
		return;

	for (i = 0; i < LS2010_SEG_COUNT; i++) {
		u32 val = (lck0 >> ((i % 8) * 4)) & 0xf;
		u32 lv2val;
		bool frozen;

		if (i >= 8)
			val = (lck1 >> ((i % 8) * 4)) & 0xf;

		lv2val = (lv2 >> ((i / 8) * 4)) & 0xf;
		frozen = !ls2010_lv2lck_is_rw(lv2val);
		if (frozen && ls2010_lckwd_is_rw(val))
			frozen_rw++;

		dev_info(dev, "seg%02d [0x%03x-0x%03x] lckwd=%u %s lv2=%u %s%s\n",
			 i, i * LS2010_SEG_BYTES,
			 i * LS2010_SEG_BYTES + LS2010_SEG_BYTES - 1,
			 val, ls2010_lckwd_name(val),
			 lv2val, ls2010_lv2lck_name(lv2val),
			 frozen && ls2010_lckwd_is_rw(val) ?
			 " (RW policy frozen)" : "");
	}

	if (frozen_rw)
		dev_warn(dev, "%u segment(s) have cde_lckwd=RW frozen by cde_lv2lck; data stays writable but the policy can no longer be changed\n",
			 frozen_rw);
}

static int ls2010_otp_of_to_plat(struct udevice *dev)
{
	struct ls2010_otp_plat *plat = dev_get_plat(dev);
	fdt_size_t size = 0;
	u32 v;
	int ret;

	plat->dev = dev;
	plat->base = dev_remap_addr_index(dev, 0);
	if (!plat->base)
		return -EINVAL;

	dev_read_addr_size_index(dev, 0, &size);
	if (size < LS2010_OTP_MIN_WINDOW) {
		dev_err(dev, "reg window 0x%llx too small, need at least 0x%x\n",
			(unsigned long long)size, LS2010_OTP_MIN_WINDOW);
		return -EINVAL;
	}

	plat->size = LS2010_OTP2_SIZE;
	plat->read_only = true;
	plat->strict_write = !dev_read_bool(dev, "linkedsemi,relaxed-write");

	plat->syscfg = syscon_regmap_lookup_by_phandle(dev,
						       "linkedsemi,syscfg");
	if (IS_ERR(plat->syscfg)) {
		plat->syscfg = NULL;
		plat->nonsecure = true;
		return 0;
	}

	ret = regmap_read(plat->syscfg, LS2010_SYS_OTP_HNONSEC, &v);
	if (ret) {
		dev_warn(dev, "cannot read otp_hnonsec (%d), assume non-secure\n",
			 ret);
		plat->nonsecure = true;
	} else {
		plat->nonsecure = !!(v & BIT(0));
	}

	return 0;
}

static int ls2010_otp_probe(struct udevice *dev)
{
	struct ls2010_otp_plat *plat = dev_get_plat(dev);
	u32 range[2], ver;
	int ret;

	ret = ls2010_otp_wait_ready(plat);
	if (ret) {
		dev_err(dev, "timeout waiting for OTP init, status=%08x\n",
			readl(plat->base + LS2010_CFG_OFFSET +
			      LS2010_CFG_STATUS));
		return ret;
	}

	ver = readl(plat->base + LS2010_CFG_OFFSET + LS2010_CFG_VERSION);
	if (ver != LS2010_OTP_VERSION_EXPECT)
		dev_warn(dev, "version %08x, expected %08x\n", ver,
			 LS2010_OTP_VERSION_EXPECT);

	if (!dev_read_u32_array(dev, "linkedsemi,writable-range", range, 2)) {
		if (range[1] && !(range[0] % LS2010_SEG_BYTES) &&
		    !(range[1] % LS2010_SEG_BYTES) &&
		    range[0] <= plat->size &&
		    range[1] <= plat->size - range[0]) {
			plat->write_start = range[0];
			plat->write_end = range[0] + range[1];
			plat->read_only = false;
		} else {
			dev_warn(dev, "invalid writable-range <%#x %#x>, forcing read-only\n",
				 range[0], range[1]);
		}
	}

	/*
	 * cde_lv2lck is not part of this precheck.  It freezes cde_lckwd,
	 * not the OTP2 cells, so a frozen RW segment remains writable.
	 */
	if (!plat->read_only) {
		u32 seg;

		for (seg = plat->write_start >> LS2010_SEG_SHIFT;
		     seg <= (plat->write_end - 1) >> LS2010_SEG_SHIFT; seg++) {
			if (ls2010_otp_check_write(plat,
						   seg << LS2010_SEG_SHIFT))
				dev_warn(dev, "writable-range covers locked/secure seg%02u\n",
					 seg);
		}
	}

	ls2010_otp_dump_state(dev, plat);

	dev_info(dev, "LS2010 OTP2: %u bytes, %s, version=%08x hnonsec=%u\n",
		 plat->size, plat->read_only ? "read-only" : "writable",
		 ver, plat->nonsecure);

	return 0;
}

static const struct misc_ops ls2010_otp_ops = {
	.read = ls2010_otp_read,
	.write = ls2010_otp_write,
	.ioctl = ls2010_otp_ioctl,
};

static const struct udevice_id ls2010_otp_ids[] = {
	{ .compatible = "linkedsemi,ls2010-otp" },
	{}
};

U_BOOT_DRIVER(ls2010_otp) = {
	.name = "ls2010_otp",
	.id = UCLASS_MISC,
	.of_match = ls2010_otp_ids,
	.of_to_plat = ls2010_otp_of_to_plat,
	.probe = ls2010_otp_probe,
	.plat_auto = sizeof(struct ls2010_otp_plat),
	.ops = &ls2010_otp_ops,
};
