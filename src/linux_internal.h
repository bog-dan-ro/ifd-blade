/* SPDX-License-Identifier: LGPL-2.1-or-later */
#ifndef BSC_LINUX_INTERNAL_H
#define BSC_LINUX_INTERNAL_H
#include <stdint.h>
#include <stddef.h>
int bsc_linux_find_adapter(const char *sysfs, char *device, size_t capacity);
/* Separate low-level functions permit ioctl-contract tests with a wrapped fd. */
int bsc_smbus_read_fd(int fd, uint8_t reg, uint8_t *value);
int bsc_smbus_write_fd(int fd, uint8_t reg, uint8_t value);
#endif
