/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Verify the real Linux transport's ioctl shapes, order and errno handling.
 * Linker wraps ioctl; fd99 is fictional and no device is opened. */
#define _POSIX_C_SOURCE 200809L
#include "linux_internal.h"
#include <assert.h>
#include <errno.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static int calls, fail_at, writing;
int __wrap_ioctl(int fd, unsigned long request, ...)
{
	va_list args;
	struct i2c_smbus_ioctl_data *operation;
	assert(fd == 99 && request == I2C_SMBUS);
	va_start(args, request); operation = va_arg(args, struct i2c_smbus_ioctl_data *); va_end(args);
	++calls;
	if (writing) {
		assert(calls == 1 && operation->read_write == I2C_SMBUS_WRITE);
		assert(operation->size == I2C_SMBUS_BYTE_DATA && operation->command == 0x19);
		assert(operation->data && operation->data->byte == 0xc1);
	} else if (calls == 1) {
		assert(operation->read_write == I2C_SMBUS_WRITE);
		assert(operation->size == I2C_SMBUS_BYTE && operation->command == 0x12);
		assert(!operation->data);
	} else {
		assert(calls == 2 && operation->read_write == I2C_SMBUS_READ);
		assert(operation->size == I2C_SMBUS_BYTE && !operation->command && operation->data);
		operation->data->byte = 0x82;
	}
	if (calls == fail_at) { errno = EREMOTEIO; return -1; }
	return 0;
}
static void adapter(const char *root, const char *entry, const char *name)
{
 char path[512]; snprintf(path,sizeof(path),"%s/%s",root,entry);
 assert(!mkdir(path,0700)); strcat(path,"/name");
 FILE *f=fopen(path,"w"); assert(f); assert(fputs(name,f)>=0); assert(!fclose(f));
}
static void discovery(void)
{
 char root[]="/tmp/ifd-blade-discovery-XXXXXX", path[512], device[64];
 assert(mkdtemp(root));
 assert(bsc_linux_find_adapter(root,device,sizeof(device))==-ENODEV);
 adapter(root,"i2c-1","display DDC"); adapter(root,"i2c-02","SMBus ALI1535 adapter at 0600");
 assert(bsc_linux_find_adapter(root,device,sizeof(device))==-ENODEV);
 adapter(root,"i2c-7","SMBus ALI1535 adapter at 0600\n");
 assert(!bsc_linux_find_adapter(root,device,sizeof(device)) && !strcmp(device,"/dev/i2c-7"));
 assert(bsc_linux_find_adapter(root,device,4)==-ENOSPC);
 adapter(root,"i2c-8","SMBus ALI1535 adapter at 0700\n");
 assert(bsc_linux_find_adapter(root,device,sizeof(device))==-EEXIST);
 const char *entries[]={"i2c-1","i2c-02","i2c-7","i2c-8"};
 for (unsigned i=0;i<4;++i) {
  snprintf(path,sizeof(path),"%s/%s/name",root,entries[i]); assert(!unlink(path));
  snprintf(path,sizeof(path),"%s/%s",root,entries[i]); assert(!rmdir(path));
 }
 assert(!rmdir(root)); puts("PASS: discovery rejects missing/ambiguous ALI adapters and noncanonical names");
}
int main(void)
{
 discovery();
	uint8_t value = 0;
	assert(bsc_smbus_read_fd(99, 0x12, &value) == 0 && value == 0x82 && calls == 2);
	for (int i = 1; i <= 2; ++i) {
		calls = 0; fail_at = i; value = 0xff;
		assert(bsc_smbus_read_fd(99, 0x12, &value) == -EREMOTEIO);
		assert(calls == i && value == 0xff); /* Failure does not publish a byte. */
	}
	calls = 0; writing = 1; fail_at = 0;
	assert(bsc_smbus_write_fd(99, 0x19, 0xc1) == 0 && calls == 1);
	calls = 0; fail_at = 1;
	assert(bsc_smbus_write_fd(99, 0x19, 0xc1) == -EREMOTEIO && calls == 1);
	puts("PASS: actual Linux SEND_BYTE/RECEIVE_BYTE/WRITE_BYTE_DATA ioctl contract, failure propagation, no retries");
	return 0;
}
