/* SPDX-License-Identifier: LGPL-2.1-or-later */
#define _POSIX_C_SOURCE 200809L
#include "bladesc_linux.h"
#include "linux_internal.h"
#include <errno.h>
#include <dirent.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <stdio.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <time.h>
#include <unistd.h>

struct linux_bus { int fd; pthread_mutex_t mutex; };

int bsc_linux_find_adapter(const char *sysfs, char *device, size_t capacity)
{
	DIR *dir=opendir(sysfs);
	if (!dir) return -errno;
	struct dirent *entry;
	int found=0, rc=-ENODEV;
	while ((entry=readdir(dir))) {
		unsigned int n; char extra, path[512], name[128], canonical[64];
		if (sscanf(entry->d_name,"i2c-%u%c",&n,&extra)!=1) continue;
		snprintf(canonical,sizeof(canonical),"i2c-%u",n);
		if (strcmp(canonical,entry->d_name)) continue;
		if (snprintf(path,sizeof(path),"%s/%s/name",sysfs,entry->d_name)>=(int)sizeof(path)) { rc=-ENAMETOOLONG; break; }
		FILE *file=fopen(path,"r");
		if (!file) continue;
		int match=fgets(name,sizeof(name),file) && !strncmp(name,"SMBus ALI1535 adapter",strlen("SMBus ALI1535 adapter"));
		fclose(file);
		if (!match) continue;
		if (++found>1) { rc=-EEXIST; break; }
		int size=snprintf(device,capacity,"/dev/i2c-%u",n);
		rc=size<0 || (size_t)size>=capacity ? -ENOSPC : 0;
		if (rc) break;
	}
	closedir(dir);
	return rc;
}

int bsc_smbus_read_fd(int fd, uint8_t reg, uint8_t *value)
{
	union i2c_smbus_data data = {0};
	struct i2c_smbus_ioctl_data operation = {
		.read_write = I2C_SMBUS_WRITE, .command = reg,
		.size = I2C_SMBUS_BYTE, .data = NULL,
	};
	if (!value) return -EINVAL;
	/* Solaris smbus_wr/smbus_rd: two STOP-separated transactions, not
	 * SMBus Read Byte Data or a repeated-start combined I2C transfer. */
	if (ioctl(fd, I2C_SMBUS, &operation) < 0) return -errno;
	operation.read_write = I2C_SMBUS_READ;
	operation.command = 0;
	operation.data = &data;
	if (ioctl(fd, I2C_SMBUS, &operation) < 0) return -errno;
	*value = data.byte;
	return 0;
}

int bsc_smbus_write_fd(int fd, uint8_t reg, uint8_t value)
{
	union i2c_smbus_data data = {.byte = value};
	struct i2c_smbus_ioctl_data operation = {
		.read_write = I2C_SMBUS_WRITE, .command = reg,
		.size = I2C_SMBUS_BYTE_DATA, .data = &data,
	};
	return ioctl(fd, I2C_SMBUS, &operation) < 0 ? -errno : 0;
}

static int linux_read(void *context, uint8_t reg, uint8_t *value)
{
	struct linux_bus *bus = context;
	int rc = pthread_mutex_lock(&bus->mutex);
	if (rc) return -rc;
	rc = bsc_smbus_read_fd(bus->fd, reg, value);
	pthread_mutex_unlock(&bus->mutex);
	return rc;
}
static int linux_write(void *context, uint8_t reg, uint8_t value)
{
	struct linux_bus *bus = context;
	int rc = pthread_mutex_lock(&bus->mutex);
	if (rc) return -rc;
	rc = bsc_smbus_write_fd(bus->fd, reg, value);
	pthread_mutex_unlock(&bus->mutex);
	return rc;
}
static int64_t linux_now(void *context)
{
	struct timespec time;
	(void)context;
	if (clock_gettime(CLOCK_MONOTONIC, &time)) return -errno;
	return (int64_t)time.tv_sec * 1000 + time.tv_nsec / 1000000;
}
static int linux_sleep(void *context, unsigned int ms)
{
	struct timespec time = {.tv_sec = ms / 1000, .tv_nsec = (long)(ms % 1000) * 1000000};
	(void)context;
	/* Core checks cancellation after every call. Return on interrupt so that
	 * the normal path enters cleanup promptly; cleanup still attempts zero. */
	return nanosleep(&time, NULL) < 0 ? -errno : 0;
}

int bsc_linux_open(struct bsc_backend *backend, const char *device,
		   struct bsc_linux_info *info)
{
	struct linux_bus *context;
	struct bsc_linux_info found = {0};
	struct stat status;
	char sysfs[128], canonical[64], extra;
	unsigned int number, dev_major, dev_minor;
	FILE *file;
	int fd, rc;
	const unsigned long needed = I2C_FUNC_SMBUS_BYTE | I2C_FUNC_SMBUS_WRITE_BYTE_DATA;

	if (!backend || !device) return -EINVAL;
	memset(backend, 0, sizeof(*backend));
	char discovered[64];
	if (!strcmp(device,"ali1535") || !strcmp(device,"ali1535:0")) {
		rc=bsc_linux_find_adapter("/sys/bus/i2c/devices",discovered,sizeof(discovered));
		if (rc) return rc;
		device=discovered;
	}
	if (sscanf(device, "/dev/i2c-%u%c", &number, &extra) != 1 || number > 1048575)
		return -EINVAL;
	snprintf(canonical, sizeof(canonical), "/dev/i2c-%u", number);
	if (strcmp(device, canonical)) return -EINVAL;
	snprintf(sysfs, sizeof(sysfs), "/sys/bus/i2c/devices/i2c-%u/name", number);
	file = fopen(sysfs, "r");
	if (!file) return -errno;
	if (!fgets(found.adapter, sizeof(found.adapter), file)) {
		rc = ferror(file) ? -EIO : -ENODEV;
		fclose(file); return rc;
	}
	fclose(file);
	found.adapter[strcspn(found.adapter, "\r\n")] = 0;
	if (strncmp(found.adapter, "SMBus ALI1535 adapter", strlen("SMBus ALI1535 adapter")))
		return -ENODEV;
	/* Match opened node's dev_t to sysfs, not just its pathname. */
	snprintf(sysfs, sizeof(sysfs), "/sys/class/i2c-dev/i2c-%u/dev", number);
	file = fopen(sysfs, "r");
	if (!file) return -errno;
	rc = fscanf(file, "%u:%u", &dev_major, &dev_minor) == 2 ? 0 : -ENODEV;
	fclose(file);
	if (rc) return rc;
	fd = open(device, O_RDWR | O_CLOEXEC | O_NOFOLLOW);
	if (fd < 0) return -errno;
	if (fstat(fd, &status)) { rc = -errno; goto fail; }
	if (!S_ISCHR(status.st_mode) || major(status.st_rdev) != dev_major ||
	    minor(status.st_rdev) != dev_minor) { rc = -ENODEV; goto fail; }
	/* Same fd lock used by the earlier probes. Kept for the whole session,
	 * including both halves of a register read and cleanup. Advisory only. */
	if (flock(fd, LOCK_EX | LOCK_NB)) { rc = -errno; goto fail; }
	if (ioctl(fd, I2C_FUNCS, &found.functions)) { rc = -errno; goto fail; }
	if ((found.functions & needed) != needed) { rc = -EOPNOTSUPP; goto fail; }
	if (ioctl(fd, I2C_SLAVE, BSC_ADDRESS)) { rc = -errno; goto fail; }
	context = malloc(sizeof(*context));
	if (!context) { rc = -ENOMEM; goto fail; }
	context->fd = fd;
	rc = pthread_mutex_init(&context->mutex, NULL);
	if (rc) { free(context); rc = -rc; goto fail; }
	*backend = (struct bsc_backend){context, linux_read, linux_write, linux_sleep, linux_now};
	strcpy(found.device, canonical);
	file=fopen("/sys/module/i2c_ali1535/parameters/reader_fast_poll","r");
	if (file) { int enabled=fgetc(file); found.reader_fast_poll=enabled=='Y' || enabled=='1'; fclose(file); }
	if (info) *info = found;
	return 0;
fail:
	close(fd);
	return rc;
}

void bsc_linux_close(struct bsc_backend *backend)
{
	struct linux_bus *context;
	if (!backend || !backend->context) return;
	context = backend->context;
	close(context->fd);
	pthread_mutex_destroy(&context->mutex);
	free(context);
	memset(backend, 0, sizeof(*backend));
}
