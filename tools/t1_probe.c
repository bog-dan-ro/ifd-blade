/* SPDX-License-Identifier: LGPL-2.1-or-later */
#define _POSIX_C_SOURCE 200809L
#include "bladesc_linux.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* Finite hardware gate: only SELECT of the artificial AID BLADESC.
 * Buffer traces so printing cannot add a delay between card characters. */
struct event {
	char phase[32], op;
	long long ns;
	uint8_t reg, value;
	int error;
};
struct capture { struct event events[32768]; size_t n; int overflow; };
static void trace(void *context, const char *phase, int64_t ms, char op,
		  uint8_t reg, uint8_t value, int error)
{
	struct capture *c = context;
	struct timespec t;
	(void)ms;
	if (c->n == sizeof(c->events)/sizeof(c->events[0])) {
		c->overflow = 1; return;
	}
	struct event *e = &c->events[c->n++];
	snprintf(e->phase, sizeof(e->phase), "%s", phase);
	clock_gettime(CLOCK_MONOTONIC_RAW, &t);
	e->ns = (long long)t.tv_sec*1000000000LL + t.tv_nsec;
	e->op=op; e->reg=reg; e->value=value; e->error=error;
}
static int snapshot(struct bsc_backend *bus, uint8_t *p)
{
	for (unsigned int i=0; i<16; ++i) {
		uint8_t reg=i<14 ? (uint8_t)(i+1) : i==14 ? 0x10 : 0x19;
		int rc=bus->read(bus->context,reg,&p[i]);
		if (rc) return rc;
	}
	return 0;
}
int main(int argc, char **argv)
{
	struct bsc_backend bus={0};
	struct bsc_reader *reader=NULL;
	struct capture *c=calloc(1,sizeof(*c));
	struct bsc_response *responses=calloc(2,sizeof(*responses));
	struct bsc_result result={0};
	struct bsc_options options={.protocol=1,.receive_timeout_ms=5000,
		.trace=trace,.trace_context=c};
	static const uint8_t select[]={0,0xa4,4,0,7,0x42,0x4c,0x41,0x44,0x45,0x53,0x43};
	static const uint8_t case4[]={0,0xa4,4,0,7,0x42,0x4c,0x41,0x44,0x45,0x53,0x43,0};
	static const uint8_t extended[]={0,0xa4,4,0,0,0,7,0x42,0x4c,0x41,0x44,0x45,0x53,0x43,1,0};
	/* Deliberately overlong artificial AID: reject at the application layer,
	 *but exercise host chaining across the card's254-byte IFSC. */
	uint8_t long_select[261]={0,0xa4,4,0,255,0x42,0x4c,0x41,0x44,0x45,0x53,0x43};
	struct bsc_command commands[2]={{select,sizeof(select),0},{select,sizeof(select),0}};
	uint8_t before[16]={0},after[16]={0};
	int rc=0,ended=0,post=0;
	if (!c || !responses) { free(c); free(responses); return 1; }
	if (argc!=3 || (strcmp(argv[2],"single") && strcmp(argv[2],"pair") &&
	    strcmp(argv[2],"ifs") && strcmp(argv[2],"chain") && strcmp(argv[2],"reset") &&
	    strcmp(argv[2],"formats") && strcmp(argv[2],"pps") && strcmp(argv[2],"outgoing"))) {
		fprintf(stderr,"Usage: %s /dev/i2c-N single|pair|ifs|chain|reset|formats|pps|outgoing\n",argv[0]);
		free(c); free(responses); return 2;
	}
	if (!strcmp(argv[2],"formats")) {
		commands[0]=(struct bsc_command){case4,sizeof(case4),0};
		commands[1]=(struct bsc_command){extended,sizeof(extended),0};
	} else if (!strcmp(argv[2],"pps")) {
		commands[0]=commands[1]=(struct bsc_command){case4,sizeof(case4),0};
	} else if (!strcmp(argv[2],"outgoing")) {
		commands[0]=(struct bsc_command){long_select,sizeof(long_select),0};
		commands[1]=(struct bsc_command){case4,sizeof(case4),0};
	}
	rc=bsc_linux_open(&bus,argv[1],NULL);
	if (rc) goto finish;
	rc=snapshot(&bus,before);
	if (rc || before[15]) { if (!rc) rc=-EBUSY; goto finish; }
	rc=bsc_reader_create(&reader,&bus);
	if (rc) goto finish;
	if (!strcmp(argv[2],"single")) {
		rc=bsc_exchange(reader,&options,commands,1,responses,&result);
	} else {
		rc=bsc_session_begin(reader,&options,&result);
		/* Request explicit F372/D1; no speed increase on this CWI5 card. */
		if (!rc && !strcmp(argv[2],"pps")) rc=bsc_session_pps(reader,&options,0x11,&result);
		if (!rc && (!strcmp(argv[2],"ifs") || !strcmp(argv[2],"chain")))
			rc=bsc_session_ifsd(reader,&options,!strcmp(argv[2],"chain") ? 1 : 254,&result);
		if (!rc) rc=bsc_session_transmit(reader,&options,&commands[0],&responses[0],&result);
		if (!rc && !strcmp(argv[2],"reset")) rc=bsc_session_reset(reader,&options,&result);
		if (!rc && strcmp(argv[2],"chain"))
			rc=bsc_session_transmit(reader,&options,&commands[1],&responses[1],&result);
		ended=bsc_session_end(reader,&options,&result);
	}
	post=snapshot(&bus,after);
	printf("mode=%s primary=%d end=%d post_snapshot=%d off=%d timers_restored=%d uart_restored=%d blocks=%u retries=%u resyncs=%u wtx=%u\n",
		argv[2],rc,ended,post,result.cleanup_verified,result.timers_restored,
		result.uart_restored,result.t1_blocks,result.t1_retries,result.t1_resyncs,result.t1_wtx);
	printf("ATR="); for (size_t i=0;i<result.atr_length;++i) printf(" %02x",result.atr[i]); puts("");
	printf("T1 ta1=%02x etu=%u cgt=%u cwt=%u bwt=%u ifsc=%u\n",result.t1.ta1,
		result.t1.etu,result.t1.cgt,result.t1.cwt,result.t1.bwt,result.t1.ifsc);
	for (size_t j=0;j<2;++j) {
		printf("response%zu error=%d valid=%d length=%zu SW=%02x%02x\n",j,
			responses[j].error,responses[j].status_valid,responses[j].length,responses[j].sw1,responses[j].sw2);
	}
	for (unsigned int i=0;i<16;++i) printf("snapshot physical[%02x] before=%02x after=%02x\n",
		i<14 ? i+1 : i==14 ? 0x10 : 0x19,before[i],after[i]);
	int equal=!post && !memcmp(before,after,14) && !((before[14]^after[14])&0x57) && !after[15];
	printf("cleanup_readback_equal=%d trace_overflow=%d\n",equal,c->overflow);
	for (size_t i=0;i<c->n;++i) printf("t_us=%lld %-16s %c physical[%02x]=%02x rc=%d\n",
		(c->events[i].ns-c->events[0].ns)/1000,c->events[i].phase,c->events[i].op,
		c->events[i].reg,c->events[i].value,c->events[i].error);
	if (!rc && (ended || !equal || c->overflow)) rc=-EIO;
finish:
	if (rc) fprintf(stderr,"gate error=%d (%s)\n",rc,strerror(-rc));
	bsc_reader_destroy(reader);
	bsc_linux_close(&bus);
	free(responses); free(c);
	return rc ? 1 : 0;
}
