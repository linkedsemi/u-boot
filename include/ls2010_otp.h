/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Linkedsemi LS2010 Secure OTP U-Boot interface
 *
 * The OTP data window is exposed through the generic misc/NVMEM
 * interface.  Lock programming is board/provisioning policy and is
 * therefore exposed as misc ioctl commands instead of being part of
 * the read/write path.
 */

#ifndef __LS2010_OTP_H
#define __LS2010_OTP_H

#include <linux/types.h>

enum ls2010_otp_policy {
	LS2010_OTP_POLICY_RW = 0,
	LS2010_OTP_POLICY_RO,
	LS2010_OTP_POLICY_NA,
};

enum ls2010_otp_lock_mode {
	LS2010_OTP_LOCK_RO = 0x3,
	LS2010_OTP_LOCK_NA = 0xf,
};

struct ls2010_otp_lock_arg {
	u32 seg;
	u32 mode;
};

struct ls2010_otp_policy_arg {
	u32 seg;
	u32 policy;
};

#define LS2010_OTP_IOCTL_GET_POLICY	0x4f540001
#define LS2010_OTP_IOCTL_LOCK_SEG	0x4f540002
#define LS2010_OTP_IOCTL_LOCK_SEG_LV2	0x4f540003

#endif /* __LS2010_OTP_H */
