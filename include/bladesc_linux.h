/* SPDX-License-Identifier: LGPL-2.1-or-later */
#ifndef BLADESC_LINUX_H
#define BLADESC_LINUX_H
#include "bladesc.h"

/* Accepts canonical /dev/i2c-N or ali1535 / ali1535:0 (unique discovery);
 * checks ALI1535 name, character
 * device identity, flock, SMBus functions, ordinary I2C_SLAVE at 0x20.
 * No scan, register transfer, force selection, or global adapter setting. */
struct bsc_linux_info {
	char device[64], adapter[128];
	unsigned long functions;
	int reader_fast_poll;
};
int bsc_linux_open(struct bsc_backend *backend, const char *device,
		   struct bsc_linux_info *info);
void bsc_linux_close(struct bsc_backend *backend);
#endif
