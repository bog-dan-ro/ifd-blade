/* SPDX-License-Identifier: LGPL-2.1-or-later */
#define _POSIX_C_SOURCE 200809L
#include "bladesc_linux.h"
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <errno.h>
static long long ns(void)
{
	struct timespec t;
	if (clock_gettime(CLOCK_MONOTONIC_RAW,&t)) return -1;
	return (long long)t.tv_sec*1000000000LL+t.tv_nsec;
}
int main(int argc, char **argv)
{
	struct bsc_backend bus={0};
	struct bsc_linux_info info;
	long long durations[32];
	uint8_t v=0;
	if (argc!=2) return 2;
	int rc=bsc_linux_open(&bus,argv[1],&info);
	if (rc) { fprintf(stderr,"open:%s\n",strerror(-rc)); return 1; }
	/* Clock/identity/control reads only; no card activation or latch/FIFO reads. */
	const uint8_t regs[]={0x3c,0x3f,0x19};
	const uint8_t expected[]={3,0x40,0};
	for (size_t i=0;i<3;++i) {
		rc=bus.read(bus.context,regs[i],&v);
		if (rc || v!=expected[i]) { fprintf(stderr,"preflight reg%02x=%02x rc%d\n",regs[i],v,rc); goto out; }
	}
	for (size_t i=0;i<32;++i) {
		long long start=ns(); rc=bus.read(bus.context,0x3c,&v);
		durations[i]=ns()-start;
		if (rc || v!=3) goto out;
	}
	for (size_t i=0;i<32;++i) printf("clock_read_ns=%lld\n",durations[i]);
	long long start=ns();
	for (size_t i=0;i<1000;++i) (void)ns();
	printf("clock_call_average_ns=%lld\n",(ns()-start)/1000);
	/* Ten idempotent clock03 writes, only after validating card-off/id40.
	 *Keep mode/voltage/control/FIFO/timers untouched. */
	for (size_t i=0;i<10;++i) {
		start=ns(); rc=bus.write(bus.context,0x3c,3);
		durations[i]=ns()-start;
		if (rc) goto out;
	}
	for (size_t i=0;i<10;++i) printf("clock_same_write_ns=%lld\n",durations[i]);
out:
	bsc_linux_close(&bus); return rc || v!=3 ? 1 : 0;
}
