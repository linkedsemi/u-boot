// SPDX-License-Identifier: GPL-2.0+
/*
 * Linkedsemi LS2010 OTP test command
 *
 * The generic "misc" command only exposes read/write.  Lock programming
 * is a misc ioctl, so provide a small command to exercise the full
 * LS2010 OTP driver interface during bring-up.
 */

#include <command.h>
#include <dm.h>
#include <limits.h>
#include <misc.h>
#include <ls2010_otp.h>
#include <linux/string.h>

extern U_BOOT_DRIVER(ls2010_otp);

static int otp_get_dev(struct udevice **devp)
{
	return uclass_get_device_by_driver(UCLASS_MISC,
					   DM_DRIVER_GET(ls2010_otp), devp);
}

static const char *otp_policy_name(u32 policy)
{
	switch (policy) {
	case LS2010_OTP_POLICY_RW:
		return "RW";
	case LS2010_OTP_POLICY_RO:
		return "RO";
	case LS2010_OTP_POLICY_NA:
		return "NA";
	default:
		return "unknown";
	}
}

static int do_otp_list(void)
{
	struct udevice *dev;
	int ret;

	printf("LS2010 OTP devices:\n");
	for (ret = uclass_first_device_check(UCLASS_MISC, &dev);
	     dev;
	     ret = uclass_next_device_check(&dev)) {
		if (!strcmp(dev->driver->name, "ls2010_otp"))
			printf("  %-20s driver=%s\n", dev->name,
			       dev->driver->name);
	}

	return CMD_RET_SUCCESS;
}

static int do_otp_read(struct udevice *dev, int argc, char *const argv[])
{
	ulong offset, addr, len;
	int ret;

	if (argc != 4)
		return CMD_RET_USAGE;

	offset = hextoul(argv[1], NULL);
	addr = hextoul(argv[2], NULL);
	len = hextoul(argv[3], NULL);
	if (len > INT_MAX)
		return CMD_RET_USAGE;

	ret = misc_read(dev, (int)offset, (void *)addr, (int)len);
	if (ret < 0) {
		printf("otp: read failed: %d\n", ret);
		return CMD_RET_FAILURE;
	}

	printf("otp: read %d byte(s) from offset 0x%lx to 0x%lx\n",
	       ret, offset, addr);

	return ret == (int)len ? CMD_RET_SUCCESS : CMD_RET_FAILURE;
}

static int do_otp_write(struct udevice *dev, int argc, char *const argv[])
{
	ulong offset, addr, len;
	int ret;

	if (argc != 4)
		return CMD_RET_USAGE;

	offset = hextoul(argv[1], NULL);
	addr = hextoul(argv[2], NULL);
	len = hextoul(argv[3], NULL);
	if (len > INT_MAX)
		return CMD_RET_USAGE;

	ret = misc_write(dev, (int)offset, (const void *)addr, (int)len);
	if (ret < 0) {
		printf("otp: write failed: %d\n", ret);
		return CMD_RET_FAILURE;
	}

	printf("otp: wrote %d byte(s) from 0x%lx to offset 0x%lx\n",
	       ret, addr, offset);

	return ret == (int)len ? CMD_RET_SUCCESS : CMD_RET_FAILURE;
}

static int do_otp_policy(struct udevice *dev, int argc, char *const argv[])
{
	struct ls2010_otp_policy_arg arg = {};
	int ret;

	if (argc != 2)
		return CMD_RET_USAGE;

	arg.seg = hextoul(argv[1], NULL);
	ret = misc_ioctl(dev, LS2010_OTP_IOCTL_GET_POLICY, &arg);
	if (ret) {
		printf("otp: get policy for seg%u failed: %d\n", arg.seg, ret);
		return CMD_RET_FAILURE;
	}

	printf("otp: seg%u policy=%s (%u)\n", arg.seg,
	       otp_policy_name(arg.policy), arg.policy);

	return CMD_RET_SUCCESS;
}

static int do_otp_lock(struct udevice *dev, int argc, char *const argv[])
{
	struct ls2010_otp_lock_arg arg = {};
	int ret;

	if (argc != 3)
		return CMD_RET_USAGE;

	arg.seg = hextoul(argv[1], NULL);
	if (!strcmp(argv[2], "ro"))
		arg.mode = LS2010_OTP_LOCK_RO;
	else if (!strcmp(argv[2], "na"))
		arg.mode = LS2010_OTP_LOCK_NA;
	else
		return CMD_RET_USAGE;

	ret = misc_ioctl(dev, LS2010_OTP_IOCTL_LOCK_SEG, &arg);
	if (ret) {
		printf("otp: lock seg%u %s failed: %d\n", arg.seg, argv[2],
		       ret);
		return CMD_RET_FAILURE;
	}

	printf("otp: seg%u locked %s\n", arg.seg, argv[2]);

	return CMD_RET_SUCCESS;
}

static int do_otp_lv2(struct udevice *dev, int argc, char *const argv[])
{
	u32 seg;
	int ret;

	if (argc != 2)
		return CMD_RET_USAGE;

	seg = hextoul(argv[1], NULL);
	ret = misc_ioctl(dev, LS2010_OTP_IOCTL_LOCK_SEG_LV2, &seg);
	if (ret) {
		printf("otp: lv2 lock seg%u failed: %d\n", seg, ret);
		return CMD_RET_FAILURE;
	}

	printf("otp: seg%u cde_lckwd frozen by cde_lv2lck\n", seg);

	return CMD_RET_SUCCESS;
}

static int do_otp(struct cmd_tbl *cmdtp, int flag, int argc,
		  char *const argv[])
{
	struct udevice *dev;
	int ret;

	if (argc < 2)
		return CMD_RET_USAGE;

	if (!strcmp(argv[1], "list"))
		return do_otp_list();

	ret = otp_get_dev(&dev);
	if (ret) {
		printf("otp: no LS2010 OTP device: %d\n", ret);
		return CMD_RET_FAILURE;
	}

	if (!strcmp(argv[1], "read"))
		return do_otp_read(dev, argc - 1, argv + 1);
	if (!strcmp(argv[1], "write"))
		return do_otp_write(dev, argc - 1, argv + 1);
	if (!strcmp(argv[1], "policy"))
		return do_otp_policy(dev, argc - 1, argv + 1);
	if (!strcmp(argv[1], "lock"))
		return do_otp_lock(dev, argc - 1, argv + 1);
	if (!strcmp(argv[1], "lv2"))
		return do_otp_lv2(dev, argc - 1, argv + 1);

	return CMD_RET_USAGE;
}

U_BOOT_CMD(
	otp, 5, 1, do_otp,
	"Linkedsemi LS2010 OTP access",
	"list                              - list LS2010 OTP devices\n"
	"otp read  <offset> <addr> <len>   - read OTP into memory\n"
	"otp write <offset> <addr> <len>   - write memory into OTP\n"
	"otp policy <seg>                  - show segment policy\n"
	"otp lock <seg> ro|na              - lock segment as RO or NA\n"
	"otp lv2 <seg>                     - freeze cde_lckwd for segment"
);
