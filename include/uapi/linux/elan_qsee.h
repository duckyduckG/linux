/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 */
#ifndef _UAPI_LINUX_ELAN_QSEE_H
#define _UAPI_LINUX_ELAN_QSEE_H

#include <linux/ioctl.h>
#include <linux/types.h>

/*
 * /dev/elan_qsee: direct command channel to the Elan QSEECOM trusted
 * application (elanfp64), plus sensor reset and interrupt wait.
 *
 * The TA expects a 16-byte header {cmd_id, data_len, param1, param2}
 * followed by data_len bytes of payload (typically 0x2400 = 9216 bytes).
 * The response overlaps the payload region starting at +0x10; the first
 * 32-bit signed integer of the response is returned in `status` as well
 * as data[0..3].
 *
 * /dev/elan_qsee_listener: QSEE host-service callbacks (0x0a POSIX FS,
 * 0x7000 GPFS/SFS). read() returns struct elan_qsee_listener_hdr followed
 * by the request buffer; write() returns struct elan_qsee_listener_reply
 * followed by the response buffer. QSEE TIME (0x0b) is answered in-kernel.
 */
#define ELAN_QSEE_MAX_DATA	0x2400
#define ELAN_QSEE_LISTENER_SIZE	20480

struct elan_qsee_cmd {
	__u32 cmd_id;
	__u32 data_len;
	__u32 param1;
	__u32 param2;
	__s32 status;
	__u32 reserved;
	__u8 data[ELAN_QSEE_MAX_DATA];
};

struct elan_qsee_irq {
	__u32 timeout_ms;
	__s32 pending;
};

struct elan_qsee_reset {
	__u32 pulse_low_ms;
	__u32 wait_high_ms;
};

struct elan_qsee_listener_hdr {
	__u32 id;
	__u32 size;
};

struct elan_qsee_listener_reply {
	__u32 id;
	__s32 status;
};

#define ELAN_QSEE_IOC_MAGIC	0xBC
#define ELAN_QSEE_IOC_CMD	_IOWR(ELAN_QSEE_IOC_MAGIC, 0x01, struct elan_qsee_cmd)
#define ELAN_QSEE_IOC_WAIT_IRQ	_IOWR(ELAN_QSEE_IOC_MAGIC, 0x02, struct elan_qsee_irq)
#define ELAN_QSEE_IOC_RESET	_IOW(ELAN_QSEE_IOC_MAGIC, 0x03, struct elan_qsee_reset)

#endif /* _UAPI_LINUX_ELAN_QSEE_H */
