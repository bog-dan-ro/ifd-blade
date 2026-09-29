/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "card_model.h"
#include <stdlib.h>

static int recovery(int fault_at)
{
	struct model m;
	struct bsc_reader *r=create(&m);
	struct bsc_result result;
	m.active=1; m.regs[0x19]=0xf1; m.regs[0x10]=0x44;
	m.regs[2]=94; m.regs[4]=14; m.fail_at=fault_at;
	int rc=bsc_reader_recover(r,NULL,&result), count=m.operations;
	if (!fault_at) assert(!rc && result.cleanup_verified && result.timers_restored && result.uart_restored);
	else assert(rc);
	/* An applied-but-failed write can require a later exclusive-owner retry. */
	assert(!bsc_reader_recover(r,NULL,&result));
	assert(!m.active && !m.releases && !m.regs[0x19] && m.regs[0x10]==7);
	assert(!memcmp(m.regs+1,(uint8_t[]){1,0x74,0,12,0,0,0x25,0x80,0,22,3,0xbf,0x10,0},14));
	bsc_reader_destroy(r);
	return count;
}

static void pps_fixture(struct model *m, uint8_t offered, uint8_t requested,
			const uint8_t *reply, size_t length)
{
	memcpy(m->atr,(uint8_t[]){0x3b,0x10,offered},3); m->atr_length=3;
	memcpy(m->pps_request,(uint8_t[]){0xff,0x10,requested,(uint8_t)(0xef^requested)},4);
	memcpy(m->pps_reply,reply,length); m->pps_length=length; m->pps_enabled=1;
}
static int reset_fault(int failure, int cancellation)
{
	struct model m;
	struct bsc_reader *r=create(&m);
	struct bsc_result result;
	m.specific=1;
	assert(bsc_session_begin(r,NULL,&result)==0);
	int before=m.operations;
	m.fail_at=failure ? before+failure : 0;
	m.cancel_at=cancellation ? before+cancellation : 0;
	struct bsc_options o={.cancelled=cancelled,.cancel_context=&m};
	int rc=bsc_session_reset(r,&o,&result), count=m.operations-before;
	if (!failure && !cancellation) {
		assert(!rc && m.active && m.releases==2 && m.warm_asserts==1 && m.regs[2]==94);
	} else assert(rc && !m.active);
	assert(bsc_session_end(r,NULL,&result)==0);
	assert(!m.active && m.regs[2]==0x74 && m.regs[4]==12);
	bsc_reader_destroy(r);
	return count;
}
static int pps_fault(int failure, int cancellation)
{
	struct model m;
	struct bsc_reader *r=create(&m);
	struct bsc_result result;
	pps_fixture(&m,0x13,0x13,(uint8_t[]){0xff,0x10,0x13,0xfc},4);
	assert(bsc_session_begin(r,NULL,&result)==0);
	int before=m.operations;
	m.fail_at=failure ? before+failure : 0;
	m.cancel_at=cancellation ? before+cancellation : 0;
	struct bsc_options o={.cancelled=cancelled,.cancel_context=&m};
	int rc=bsc_session_pps(r,&o,0x13,&result), count=m.operations-before;
	if (!failure && !cancellation) assert(!rc && m.active && result.t0.etu==94 && m.regs[2]==94);
	else assert(rc && !m.active);
	assert(bsc_session_end(r,NULL,&result)==0);
	assert(!m.active && m.regs[2]==0x74);
	bsc_reader_destroy(r);
	return count;
}
int main(void)
{
	int recovery_count=recovery(0);
	for (int i=1;i<=recovery_count;++i) recovery(i);
	printf("PASS: stale-powered-reader recovery, known timer/UART baseline, no activation, %d bus faults and explicit retry\n",recovery_count);
	struct model m;
	struct bsc_reader *r;
	struct bsc_result result;
	struct bsc_response response;
	struct bsc_t0_parameters p;
	uint8_t atr[]={0x3f,0xd0,0x21,4,0x50,0,255};
	/* Inverse, Fi558, guard4, unsigned WI255, explicit specific T=0. */
	assert(bsc_t0_parameters(atr,sizeof(atr),&p)==0);
	assert(p.etu==558 && p.cgt==18 && p.cwt==960U*255*558);
	atr[6]=0; assert(bsc_t0_parameters(atr,sizeof(atr),&p)==-EPROTONOSUPPORT);
	atr[6]=1; atr[2]=0xd7; atr[3]=255;
	assert(bsc_t0_parameters(atr,sizeof(atr),&p)==0 && p.etu==32 && p.cgt==16);
	for (unsigned int f=0; f<16; ++f) for (unsigned int d=0; d<16; ++d) {
		atr[2]=(uint8_t)(f*16+d); atr[3]=254;
		int rc=bsc_t0_parameters(atr,sizeof(atr),&p);
		if (!rc) assert(p.etu>=32 && p.etu<=2048 && !(p.etu&1) && p.cgt>=14 && p.wi==1);
		else assert(rc==-EPROTONOSUPPORT);
	}
	uint8_t global[]={0x3b,0xd0,0x13,10,0x8f,0,0};
	for (size_t i=1;i<6;++i) global[6]^=global[i];
	assert(bsc_t0_parameters(global,sizeof(global),&p)==0 && p.global_t15 && p.etu==372 && p.cgt==17);
	puts("PASS: Fi/Di table, minimum STC ETU, TC1 including255/T15 scaling, unsigned WI255 and reserved WI0");
	/* The TS-learning UART returns raw03 once, then logical bytes. */
	r=create(&m); memcpy(m.atr,(uint8_t[]){3,0x40,5},3); m.atr_length=3;
	add(&m,(uint8_t[]){0,0x84,0,0,0},0,0,0x6d,0);
	struct bsc_command cmd={(uint8_t[]){0,0x84,0,0},4,0};
	assert(exchange(r,&m,&cmd,1,&response,&result)==0 && result.atr[0]==0x3f && result.atr_info.inverse);
	assert(result.t0.cgt==19 && result.uart_restored && m.regs[0x10]==0); off(&m,&result); bsc_reader_destroy(r);
	/* An empty ACK is legal; it must be followed by another procedure. */
	r=create(&m);
	add(&m,(uint8_t[]){0,0x84,0,0,0},0,0,0x6d,0);
	assert(bsc_session_begin(r,NULL,&result)==0);
	m.wire[0].empty_ack=1;
	assert(bsc_session_transmit(r,NULL,&cmd,&response,&result)==0);
	assert(bsc_session_end(r,NULL,&result)==0); bsc_reader_destroy(r);
	r=create(&m); add(&m,(uint8_t[]){0,0x84,0,0,0},0,0,0x6d,0)->empty_ack=512;
	assert(exchange(r,&m,&cmd,1,&response,&result)==-EOVERFLOW && response.procedure_bytes==512);
	off(&m,&result); bsc_reader_destroy(r);
	int nr=reset_fault(0,0), np=pps_fault(0,0);
	for (int i=1;i<=nr;++i) { reset_fault(i,0); reset_fault(0,i); }
	for (int i=1;i<=np;++i) { pps_fault(i,0); pps_fault(0,i); }
	printf("PASS: power-preserving warm reset (%d faults/cancels) and PPS speed exchange (%d faults/cancels), timer restoration\n",nr,np);
	const uint8_t replies[][5]={{0xff,0,0xff},{0xff,0x10,0x13,0xfd},{0xff,0x10,0x12,0xfd},{0xff,0x20,0xdf},{0xff,0x10,0x13,0xfc,0}};
	const size_t lengths[]={3,4,4,3,5};
	for (size_t i=0;i<5;++i) {
		r=create(&m); pps_fixture(&m,0x13,0x13,replies[i],lengths[i]);
		assert(bsc_session_begin(r,NULL,&result)==0);
		int before=m.operations;
		assert(bsc_session_pps(r,NULL,0x14,&result)==-EPROTONOSUPPORT && m.operations==before && m.active);
		int rc=bsc_session_pps(r,NULL,0x13,&result);
		if (!i) {
			assert(!rc && result.t0.etu==372 && m.active);
			assert(bsc_session_pps(r,NULL,0x13,&result)==-EOPNOTSUPP);
		} else assert(rc==-EPROTO && !m.active);
		assert(bsc_session_end(r,NULL,&result)==0); bsc_reader_destroy(r);
	}
	r=create(&m); pps_fixture(&m,0x13,0x13,(uint8_t[]){0},0);
	assert(bsc_session_begin(r,NULL,&result)==0);
	assert(bsc_session_pps(r,NULL,0x13,&result)==-ETIMEDOUT && !m.active && result.cleanup_verified);
	bsc_reader_destroy(r);
	/* Preferred T=1 with offered T=0: protocol-select PPS before any APDU. */
	r=create(&m); pps_fixture(&m,0x11,0x11,(uint8_t[]){0xff,0x10,0x11,0xfe},4);
	memcpy(m.atr,(uint8_t[]){0x3b,0x80,0x81,0,1},5); m.atr_length=5;
	assert(bsc_session_begin(r,NULL,&result)==0 && !m.pps_bytes);
	assert(bsc_session_pps(r,NULL,0x11,&result)==0 && m.pps_bytes==4 && result.t0.etu==372);
	assert(bsc_session_end(r,NULL,&result)==0); bsc_reader_destroy(r);
	r=create(&m); pps_fixture(&m,0x11,0x11,(uint8_t[]){0xff,0x10,0x11,0xfe},4);
	memcpy(m.atr,(uint8_t[]){0x3b,0x80,0x81,0,1},5); m.atr_length=5;
	add(&m,(uint8_t[]){0,0x84,0,0,0},0,0,0x6d,0);
	assert(bsc_session_begin(r,NULL,&result)==0 && !m.pps_bytes);
	assert(bsc_session_transmit(r,NULL,&cmd,&response,&result)==0 && m.pps_bytes==4 && response.sw1==0x6d);
	assert(bsc_session_end(r,NULL,&result)==0); bsc_reader_destroy(r);
	puts("PASS: PPS validation/refusal, trailing bytes, invalid request no I/O, one exchange, explicit T=0 selection from mixed ATR");
	/* Extended Le300 is split into256+44; the original Le remains the bound. */
	r=create(&m); add(&m,(uint8_t[]){0,0xb0,0,0,0},0,256,0x61,100);
	add(&m,(uint8_t[]){0,0xc0,0,0,44},0,44,0x90,0);
	cmd=(struct bsc_command){(uint8_t[]){0,0xb0,0,0,0,1,44},7,0};
	struct bsc_options o={.receive_timeout_ms=600000};
	assert(bsc_exchange(r,&o,&cmd,1,&response,&result)==0 && response.length==300 && response.followups==1);
	off(&m,&result); bsc_reader_destroy(r);
	/* Correct a6c on a GET RESPONSE after already collecting a preceding TPDU.
	 *Consume the card's corrected length, but discard bytes beyond original Le. */
	r=create(&m); add(&m,(uint8_t[]){0,0xb0,0,0,0},0,256,0x61,44);
	add(&m,(uint8_t[]){0,0xc0,0,0,44},0,0,0x6c,50);
	add(&m,(uint8_t[]){0,0xc0,0,0,50},0,50,0x90,0);
	assert(bsc_exchange(r,&o,&cmd,1,&response,&result)==0 && response.length==300 && response.followups==2);
	off(&m,&result); bsc_reader_destroy(r);
	/* Maximum65536 response and256 chained TPDUs. */
	r=create(&m);
	add(&m,(uint8_t[]){0,0xb0,0,0,0},0,256,0x61,0);
	for (size_t i=1;i<256;++i) add(&m,(uint8_t[]){0,0xc0,0,0,0},0,256,i==255 ? 0x90 : 0x61,0);
	cmd=(struct bsc_command){(uint8_t[]){0,0xb0,0,0,0,0,0},7,0};
	assert(bsc_exchange(r,&o,&cmd,1,&response,&result)==0 && response.length==65536 && response.followups==255);
	for (size_t i=0;i<response.length;++i) assert(response.bytes[i]==(uint8_t)i);
	off(&m,&result); bsc_reader_destroy(r);
	/* ENVELOPE carries the complete APDU, not just its data field. */
	uint8_t *large=calloc(BSC_APDU_MAX,1); assert(large);
	large[1]=0xda; large[5]=255; large[6]=255;
	for (size_t i=0;i<65535;++i) large[7+i]=(uint8_t)i;
	cmd=(struct bsc_command){large,65542,0}; r=create(&m);
	for (size_t offset=0; offset<cmd.length;) {
		size_t n=cmd.length-offset; if (n>255) n=255;
		struct wire *w=add(&m,(uint8_t[]){0,0xc2,0,0,(uint8_t)n},n,0,0x90,0);
		memcpy(w->body,large+offset,n); offset+=n;
	}
	add(&m,(uint8_t[]){0,0xc2,0,0,0},0,0,0x90,0);
	assert(bsc_exchange(r,&o,&cmd,1,&response,&result)==0 && response.sw1==0x90 && m.wire_index==259);
	off(&m,&result); bsc_reader_destroy(r);
	/* Largest case4E:65544-byte APDU,258 data envelopes +terminator,
	 *followed by256 response TPDUs. Exercises the combined bounds. */
	cmd.length=65544; r=create(&m);
	for (size_t offset=0; offset<cmd.length;) {
		size_t n=cmd.length-offset; if (n>255) n=255;
		struct wire *w=add(&m,(uint8_t[]){0,0xc2,0,0,(uint8_t)n},n,0,0x90,0);
		memcpy(w->body,large+offset,n); offset+=n;
	}
	add(&m,(uint8_t[]){0,0xc2,0,0,0},0,0,0x90,0);
	for (size_t i=0;i<256;++i) add(&m,(uint8_t[]){0,0xc0,0,0,0},0,256,i==255 ? 0x90 : 0x61,0);
	assert(bsc_exchange(r,&o,&cmd,1,&response,&result)==0 && response.length==65536 && response.followups==514 && m.wire_index==515);
	off(&m,&result); bsc_reader_destroy(r);
	/* Case4E with small Lc trims its two-byte Le off the first TPDU. */
	r=create(&m); uint8_t small[]={0,0xda,0,0,0,0,1,0,0,3};
	cmd=(struct bsc_command){small,sizeof(small),0};
	add(&m,(uint8_t[]){0,0xda,0,0,1},1,0,0x90,0);
	add(&m,(uint8_t[]){0,0xc0,0,0,3},0,3,0x90,0);
	assert(bsc_exchange(r,&o,&cmd,1,&response,&result)==0 && response.length==3);
	off(&m,&result); bsc_reader_destroy(r);
	/* Refusal on first ENVELOPE stops the transfer without retry or follow-up. */
	r=create(&m); cmd=(struct bsc_command){large,65542,0};
	add(&m,(uint8_t[]){0,0xc2,0,0,255},255,0,0x6d,0);
	m.wire[0].body_length=0; /* Early status before accepting data. */
	assert(bsc_exchange(r,&o,&cmd,1,&response,&result)==0 && response.sw1==0x6d && m.wire_index==1 && response.tx_bytes==5);
	off(&m,&result); bsc_reader_destroy(r); free(large);
	puts("PASS: extended cases2/3/4, max65535 command/max65536 response, ENVELOPE termination/refusal, GET RESPONSE and6c correction with Le clamp");
	return 0;
}
