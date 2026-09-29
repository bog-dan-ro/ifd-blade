/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Read only: timer packet, UART and control. Intended before/after a gate. */
#include "bladesc_linux.h"
#include <stdio.h>
#include <string.h>
int main(int argc, char **argv)
{
	struct bsc_backend bus={0};
	if (argc!=2) return 2;
	int rc=bsc_linux_open(&bus,argv[1],NULL);
	if (rc) return 1;
	for (unsigned int i=0;i<19;++i) {
		uint8_t reg=i<14 ? (uint8_t)(i+1) : (uint8_t[]){0x10,0x19,0x3c,0x3f,0x14}[i-14];
		uint8_t v;
		rc=bus.read(bus.context,reg,&v);
		if (rc) break;
		/* UART configuration bits; command/reset/TS bits may self-clear. */
		printf("physical[%02x]=%02x\n",reg,reg==0x10 ? v & 0x57 : v);
		if (reg==0x19 && v) { rc=-1; break; }
	}
	bsc_linux_close(&bus);
	return rc ? 1 : 0;
}
