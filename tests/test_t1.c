/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "t1_model.h"
#include <stdlib.h>

static const uint8_t apdu[]={0,0xa4,0,0};
static const uint8_t sw[]={0x90,0};
static struct bsc_command command={apdu,sizeof(apdu),0};
static struct bsc_response response;
static struct t1_model model;
static struct bsc_t1_state state;
static struct bsc_t1_link link={&model,t1_peer_send,t1_peer_receive,t1_peer_quiet,NULL};
static void init(int crc, int ifsc)
{
	t1_model_init(&model); model.crc=crc;
	struct bsc_t1_parameters p={.ifsc=(uint8_t)ifsc,.crc=(uint8_t)crc};
	bsc_t1_init(&state,&p); memset(&response,0,sizeof(response));
}
static void done(int expected)
{
	assert(bsc_t1_exchange(&state,&link,&command,&response)==expected);
	assert(model.index == model.count);
}
static void checksum(void)
{
	uint8_t frame[260];
	assert(bsc_t1_encode(frame,1,0xc0,NULL,0)==5);
	assert(!memcmp(frame,(uint8_t[]){0,0xc0,0,0xf3,0x99},5));
	assert(bsc_t1_encode(frame,1,0,apdu,4)==9);
	assert(frame[7]==0x32 && frame[8]==0x29);
	assert(bsc_t1_encode(frame,1,0,sw,2)==7);
	assert(frame[5]==0x9c && frame[6]==0x6d);
	for (int crc=0; crc<=1; ++crc) {
		size_t n=bsc_t1_encode(frame,crc,0,sw,2);
		assert(!bsc_t1_check(frame,n,crc));
		for (size_t i=0; i<n; ++i) for (unsigned int b=0; b<8; ++b) {
			frame[i]^=(uint8_t)(1U << b);
			assert(bsc_t1_check(frame,n,crc));
			frame[i]^=(uint8_t)(1U << b);
		}
		assert(bsc_t1_check(frame,n-1,crc)==-EPROTO);
		for (unsigned int pcb=0; pcb<256; ++pcb) {
			size_t inf=(pcb & 0xc0)==0xc0 && (pcb & 1) ? 1 : 0;
			n=bsc_t1_encode(frame,crc,(uint8_t)pcb,sw,inf);
			int valid=pcb==0 || pcb==0x20 || pcb==0x40 || pcb==0x60 ||
				pcb==0x80 || pcb==0x81 || pcb==0x82 || pcb==0x90 || pcb==0x91 || pcb==0x92 ||
				(pcb>=0xc0 && pcb<=0xc3) || (pcb>=0xe0 && pcb<=0xe3);
			assert((bsc_t1_check(frame,n,crc)==0)==valid);
		}
	}
	puts("PASS: independent upstream CRC vectors, both EDCs, all single-bit corruptions, all256 PCB encodings");
}
static void parameters(void)
{
	struct bsc_t1_parameters p;
	uint8_t atr[]={0x3b,0xd0,0x13,0xff,0x81,0x71,0x40,0x45,1,0};
	for (size_t i=1; i<sizeof(atr)-1; ++i) atr[sizeof(atr)-1]^=atr[i];
	assert(!bsc_t1_parameters(atr,sizeof(atr),&p));
	assert(p.ifsc==64 && p.crc && p.cwi==5 && p.bwi==4 && p.etu==372 && p.cgt==11);
	assert(p.cwt==43U*372 && p.bwt==11U*372+16U*960*372);
	uint8_t specific[]={0x3b,0x90,0x13,0x91,1,0x71,32,0x45,0,0};
	for (size_t i=1; i<sizeof(specific)-1; ++i) specific[sizeof(specific)-1]^=specific[i];
	assert(!bsc_t1_parameters(specific,sizeof(specific),&p));
	assert(p.specific_mode && p.etu==94 && p.bwt==11U*94+16U*960*372);
	/* Exhaust CWI/BWI including signed high nibbles and reserved BWI10..15. */
	for (unsigned int b=0; b<256; ++b) {
		atr[7]=(uint8_t)b; atr[9]=0;
		for (size_t i=1; i<9; ++i) atr[9]^=atr[i];
		assert((bsc_t1_parameters(atr,sizeof(atr),&p)==0)==(b>>4 <= 9));
	}
	atr[3]=254; atr[7]=0x40; atr[9]=0;
	for (size_t i=1; i<9; ++i) atr[9]^=atr[i];
	assert(bsc_t1_parameters(atr,sizeof(atr),&p)==-EPROTONOSUPPORT); /* CWT12 < CGT266. */
	assert(bsc_t1_parameters((uint8_t[]){0x3b,0},2,&p)==-EPROTONOSUPPORT);
	assert(!bsc_t1_parameters((uint8_t[]){0x3b,0x80,1,0x81},4,&p));
	assert(p.ifsc==32 && p.cwi==13 && p.bwi==4 && !p.crc);
	size_t bound;
	struct bsc_command c={(uint8_t[]){0,0x90,0,0,1,0,2},7,0};
	assert(!bsc_response_bound_t1(&c,&bound) && bound==2);
	assert(bsc_response_bound(&c,&bound)==-EPROTONOSUPPORT);
	c.flags=BSC_GET_RESPONSE; assert(bsc_response_bound_t1(&c,&bound)==-EOPNOTSUPP);
	puts("PASS: T1 ATR groups/defaults/specific mode, all256 BWI/CWI, fixed372 BWT, TC1=255, whole case4 APDU");
}
static void blocks(void)
{
	for (int crc=0; crc<=1; ++crc) {
		init(crc,2);
		t1_add(&model,0x20,apdu,2,0x90,NULL,0);
		t1_add(&model,0x40,apdu+2,2,0x20,(uint8_t[]){1,2,3},3);
		t1_add(&model,0x90,NULL,0,0x20,(uint8_t[]){1,2,3},3); /* duplicate */
		t1_add(&model,0x90,NULL,0,0x40,sw,2);
		done(0); assert(response.length==3 && response.bytes[2]==3 && response.sw1==0x90);
		/* Sequence state survives APDUs; host toggled twice, card twice. */
		model.index=model.count=0; state.ifsc=32; memset(&response,0,sizeof(response));
		t1_add(&model,0,apdu,4,0,sw,2); done(0); assert(state.ns==1 && state.nr==1);
		init(crc,32);
		t1_add(&model,0,apdu,4,0x81,NULL,0);
		t1_add(&model,0,apdu,4,0,sw,2); done(0); assert(state.retries==1);
		init(crc,32);
		struct t1_step *step=t1_add(&model,0,apdu,4,0,sw,2);
		step->rx[step->rn-1]^=1;
		t1_add(&model,0x81,NULL,0,0,sw,2); done(0);
		init(crc,32);
		step=t1_add(&model,0,apdu,4,0,sw,2); step->error=-ETIME;
		t1_add(&model,0x80,NULL,0,0,sw,2); done(0); /* Rule7.6 R(0), no replay. */
		init(crc,32);
		t1_add(&model,0,apdu,4,0xc1,(uint8_t[]){8},1);
		t1_add(&model,0xe1,(uint8_t[]){8},1,0xc3,(uint8_t[]){255},1);
		step=t1_add(&model,0xe3,(uint8_t[]){255},1,0,sw,2); step->multiplier=255;
		done(0); assert(state.ifsc==8 && state.wtx==1);
		init(crc,32);
		t1_add(&model,0,apdu,4,0xc2,NULL,0);
		t1_add(&model,0xe2,NULL,0,0,NULL,0); done(-ECANCELED);
		init(crc,32);
		t1_add(&model,0xc1,(uint8_t[]){254},1,0xe1,(uint8_t[]){254},1);
		assert(!bsc_t1_ifsd(&state,&link,254) && state.ifsd==254);
		assert(bsc_t1_ifsd(&state,&link,255)==-EINVAL);
		init(crc,32); state.started=1;
		step=t1_add(&model,0,apdu,4,0,sw,2); step->error=-EBADMSG;
		step=t1_add(&model,0x81,NULL,0,0,sw,2); step->error=-ETIME;
		step=t1_add(&model,0x81,NULL,0,0,sw,2); step->error=-EILSEQ;
		t1_add(&model,0xc0,NULL,0,0xe0,NULL,0);
		done(-EPIPE); assert(model.quiets==1 && state.resyncs==1 && !response.status_valid);
		init(crc,32);
		step=t1_add(&model,0,apdu,4,0,sw,2); step->error=-EREMOTEIO;
		done(-EREMOTEIO); assert(!state.retries && model.index==1);
	}
	puts("PASS: both EDCs, bidirectional chains, duplicates, persistent sequence, R retransmission, timeout without replay, IFS/WTX255/ABORT/RESYNCH and fatal bus error");
}
struct large_peer { const uint8_t *command; size_t length, sent, got; int crc; uint8_t ns, nr, pcb; unsigned int ifsd; };
static int large_send(void *context, const uint8_t *f, size_t n)
{
	struct large_peer *p=context;
	assert(!bsc_t1_check(f,n,p->crc));
	p->pcb=f[1];
	if (!(f[1] & 0x80)) {
		assert(((f[1] >> 6) & 1)==p->ns && f[2]==1);
		assert(f[3]==p->command[p->sent++]); p->ns^=1;
	} else assert(f[1]==(0x80 | (p->nr << 4)) && !f[2]);
	return 0;
}
static int large_receive(void *context, uint8_t *f, size_t *n, unsigned int mult)
{
	struct large_peer *p=context; assert(mult==1);
	if (p->pcb & 0x20) *n=bsc_t1_encode(f,p->crc,(uint8_t)(0x80 | (p->ns << 4)),NULL,0);
	else {
		uint8_t data[254]; size_t left=BSC_RESPONSE_MAX+2U-p->got;
		size_t count=left < p->ifsd ? left : p->ifsd;
		for (size_t i=0; i<count; ++i) {
			size_t off=p->got+i;
			data[i]=off < BSC_RESPONSE_MAX ? (uint8_t)off : off == BSC_RESPONSE_MAX ? 0x90 : 0;
		}
		p->got+=count;
		*n=bsc_t1_encode(f,p->crc,(uint8_t)((p->nr << 6) | (p->got < BSC_RESPONSE_MAX+2U ? 0x20 : 0)),data,count);
		p->nr^=1;
	}
	return 0;
}
static void maximum(void)
{
	uint8_t *data=malloc(BSC_APDU_MAX); assert(data);
	for (size_t i=0; i<BSC_APDU_MAX; ++i) data[i]=(uint8_t)i;
	struct bsc_command c={data,BSC_APDU_MAX,0};
	for (int crc=0; crc<=1; ++crc) for (unsigned int ifsd=1; ifsd<=254; ifsd+=253) {
		init(crc,1); state.ifsd=(uint8_t)ifsd;
		struct large_peer peer={.command=data,.length=BSC_APDU_MAX,.crc=crc,.ifsd=ifsd};
		struct bsc_t1_link l={&peer,large_send,large_receive,t1_peer_quiet,NULL};
		assert(!bsc_t1_exchange(&state,&l,&c,&response));
		assert(peer.sent==BSC_APDU_MAX && response.length==BSC_RESPONSE_MAX && response.sw1==0x90 && !response.sw2);
		for (size_t i=0; i<response.length; ++i) assert(response.bytes[i]==(uint8_t)i);
	}
	free(data);
	puts("PASS: maximum65544-byte command and65536-byte data response, IFSC1, IFSD1/254, both EDCs, SW split across blocks");
}
static void registers(void)
{
	struct bsc_options options={.protocol=1,.receive_timeout_ms=5000,.cancelled=t1_cancel,.cancel_context=&model};
	struct bsc_result result;
	int total;
	init(0,32); t1_add(&model,0,apdu,4,0,sw,2);
	struct bsc_reader *reader=t1_reader(&model);
	assert(!bsc_session_begin(reader,&options,&result));
	assert(result.protocol==1 && model.regs[0x10]==0x4c && result.uart_changed);
	assert(model.regs[9]==0 && model.regs[10]==22);
	assert(!bsc_session_transmit(reader,&options,&command,&response,&result));
	total=model.operations;
	assert(!bsc_session_end(reader,&options,&result));
	assert(!model.active && result.cleanup_verified && result.timers_restored && result.uart_restored);
	assert(model.regs[0x10]==0x47 && model.regs[2]==0x74 && model.regs[4]==12);
	bsc_reader_destroy(reader);
	/* Insertion-cleared UEN must survive the complete T=1 session cleanup. */
	init(0,32); model.regs[0x10]=0x07;
	t1_add(&model,0,apdu,4,0,sw,2); reader=t1_reader(&model);
	assert(!bsc_session_begin(reader,&options,&result));
	assert(!bsc_session_transmit(reader,&options,&command,&response,&result));
	assert(!bsc_session_end(reader,&options,&result));
	assert(result.uart_restored && model.regs[0x10]==0x07);
	bsc_reader_destroy(reader);
	for (int cancel=0; cancel<=1; ++cancel) for (int i=1; i<=total; ++i) {
		init(0,32); t1_add(&model,0,apdu,4,0,sw,2); reader=t1_reader(&model);
		model.regs[0x10]=0x07;
		if (cancel) model.cancel_at=i; else model.fail_at=i;
		int rc=bsc_session_begin(reader,&options,&result);
		if (!rc) rc=bsc_session_transmit(reader,&options,&command,&response,&result);
		assert(rc==(cancel ? -ECANCELED : -EREMOTEIO));
		assert(!bsc_session_end(reader,&options,&result));
		assert(!model.active && !model.regs[0x19] && model.releases<=1);
		if (result.uart_changed) assert(model.regs[0x10]==0x07 && result.uart_restored);
		if (result.timers_changed) assert(model.regs[2]==0x74 && model.regs[4]==12 && result.timers_restored);
		bsc_reader_destroy(reader);
	}
	/* Specific T=1 needs no PPS. Negotiable mixed default0 needs FF01FE. */
	init(0,32);
	memcpy(model.atr,(uint8_t[]){0x3b,0x80,0x80,1,1},5); model.atr_n=5;
	struct t1_step *step=&model.steps[model.count++];
	memcpy(step->tx,(uint8_t[]){0xff,1,0xfe},3); step->tn=3;
	memcpy(step->rx,step->tx,3); step->rn=3;
	t1_add(&model,0,apdu,4,0,sw,2); reader=t1_reader(&model);
	assert(!bsc_session_begin(reader,&options,&result) && model.regs[0x10]==0x4f);
	assert(!bsc_session_transmit(reader,&options,&command,&response,&result));
	assert(model.index==2 && model.regs[0x10]==0x4c);
	assert(!bsc_session_end(reader,&options,&result)); bsc_reader_destroy(reader);
	/* UART TS-learning command bit may self-clear; configuration bits stay
	 *verified without imposing a whole-byte command-register equality. */
	init(0,32); model.ts_clears=1;
	t1_add(&model,0,apdu,4,0,sw,2); reader=t1_reader(&model);
	assert(!bsc_session_begin(reader,&options,&result) && model.regs[0x10]==0x44);
	assert(!bsc_session_transmit(reader,&options,&command,&response,&result));
	assert(!bsc_session_end(reader,&options,&result) && result.uart_restored && model.regs[0x10]==0x47);
	bsc_reader_destroy(reader);
	printf("PASS: STC T1 timers/UART/PPS, off/restoration, %d applied bus failures and cancellations at every activation/transmit boundary\n",total);
}
static void sessions(void)
{
	struct bsc_options options={.protocol=1,.receive_timeout_ms=5000};
	struct bsc_result result;
	/* CRC fixture, IFSD254, WTX and two commands. Reset restores sequence0. */
	init(1,32);
	uint8_t atr[]={0x3b,0x80,0x81,0x41,1,0x41};
	memcpy(model.atr,atr,sizeof(atr)); model.atr_n=sizeof(atr);
	t1_add(&model,0xc1,(uint8_t[]){254},1,0xe1,(uint8_t[]){254},1);
	t1_add(&model,0,apdu,4,0xc3,(uint8_t[]){2},1);
	t1_add(&model,0xe3,(uint8_t[]){2},1,0,sw,2);
	t1_add(&model,0x40,apdu,4,0x40,sw,2);
	t1_add(&model,0,apdu,4,0,sw,2);
	struct bsc_reader *reader=t1_reader(&model);
	assert(!bsc_session_begin(reader,&options,&result) && result.t1.crc);
	int before=model.operations;
	assert(bsc_session_set_protocol(reader,&options,0,0,&result)==-EPROTONOSUPPORT && before==model.operations);
	assert(bsc_session_ifsd(reader,&options,0,&result)==-EINVAL && before==model.operations);
	assert(!bsc_session_ifsd(reader,&options,254,&result));
	assert(!bsc_session_transmit(reader,&options,&command,&response,&result) && result.t1_wtx==1);
	assert(!bsc_session_transmit(reader,&options,&command,&response,&result) && result.commands_completed==2);
	assert(!bsc_session_reset(reader,&options,&result) && result.commands_completed==0 && model.releases==2);
	assert(!bsc_session_transmit(reader,&options,&command,&response,&result));
	assert(!bsc_session_end(reader,&options,&result) && result.uart_restored && result.timers_restored);
	bsc_reader_destroy(reader);
	/* Real adapter waiting: absent/partial responses, then whole-command expiry.
	 *No automatic I block replay and no renewed reset on timeout. */
	for (int partial=0; partial<=1; ++partial) {
		init(0,32);
		struct t1_step *step=t1_add(&model,0,apdu,4,0,sw,2);
		step->rn=partial ? 2 : 0;
		reader=t1_reader(&model);
		assert(!bsc_session_begin(reader,&options,&result));
		options.receive_timeout_ms=30;
		assert(bsc_session_transmit(reader,&options,&command,&response,&result)==-ETIMEDOUT);
		assert(!model.active && model.releases==1 && result.cleanup_verified && model.index==1);
		assert(!bsc_session_end(reader,&options,&result)); bsc_reader_destroy(reader);
		options.receive_timeout_ms=5000;
	}
	/* PPS1 response omits Fi/Di: keep372/1, still select T=1. */
	init(0,32);
	memcpy(model.atr,(uint8_t[]){0x3b,0x90,0x13,1,0x82},5); model.atr_n=5;
	struct t1_step *step=&model.steps[model.count++];
	memcpy(step->tx,(uint8_t[]){0xff,0x11,0x13,0xfd},4); step->tn=4;
	memcpy(step->rx,(uint8_t[]){0xff,1,0xfe},3); step->rn=3;
	t1_add(&model,0,apdu,4,0,sw,2); reader=t1_reader(&model);
	assert(!bsc_session_begin(reader,&options,&result));
	assert(!bsc_session_pps(reader,&options,0x13,&result) && result.t1.etu==372);
	assert(!bsc_session_transmit(reader,&options,&command,&response,&result));
	assert(!bsc_session_end(reader,&options,&result)); bsc_reader_destroy(reader);
	puts("PASS: CRC register session, IFSD254, WTX, reset/sequence, PPS1 refusal, invalid request no I/O, partial/absent response deadline and off");
}
static void cleanup_faults(void)
{
	struct bsc_options options={.protocol=1};
	struct bsc_result result;
	int cleanup_count=0;
	for (int failed=0; failed<=cleanup_count; ++failed) {
		init(0,32); t1_add(&model,0,apdu,4,0,sw,2);
		struct bsc_reader *reader=t1_reader(&model);
		assert(!bsc_session_begin(reader,&options,&result));
		assert(!bsc_session_transmit(reader,&options,&command,&response,&result));
		int before=model.operations;
		if (failed) model.fail_at=before+failed;
		int rc=bsc_session_end(reader,&options,&result);
		if (!failed) { assert(!rc); cleanup_count=model.operations-before; }
		else { assert(rc==-EREMOTEIO); assert(!bsc_session_end(reader,&options,&result)); }
		assert(!model.active && result.uart_restored && result.timers_restored);
		assert(!memcmp(model.regs+1,(uint8_t[]){1,0x74,0,12,0,0,0x25,0x80,0,22,3,0xbf,0x10,0},14));
		assert(model.regs[0x10]==0x47); bsc_reader_destroy(reader);
	}
	printf("PASS: all%d cleanup-boundary failures, explicit end retry, all14 timer bytes and UART configuration restoration\n",cleanup_count);
}
static void wtx_deadlines(void)
{
	struct bsc_options options={.protocol=1,.receive_timeout_ms=5000};
	struct bsc_result result;
	uint8_t one=1;
	init(0,32);
	for (unsigned int i=0; i<4; ++i) {
		struct t1_step *step=t1_add(&model,i ? 0xe3 : 0,
			i ? &one : apdu,i ? 1 : sizeof(apdu),0xc3,&one,1);
		step->response_delay_ms=1200;
	}
	struct t1_step *step=t1_add(&model,0xe3,&one,1,0,sw,2);
	step->response_delay_ms=1200;
	struct bsc_reader *reader=t1_reader(&model);
	assert(!bsc_session_begin(reader,&options,&result));
	int64_t start=model.ms;
	assert(!bsc_session_transmit(reader,&options,&command,&response,&result));
	assert(model.ms-start > 5000 && model.index==model.count);
	assert(result.t1_wtx==4 && result.status_valid && response.sw1==0x90);
	assert(!bsc_session_end(reader,&options,&result));
	bsc_reader_destroy(reader);

	/* One WTX grants one BWT, not the entire 60-second allowance. */
	options.receive_timeout_ms=1000;
	init(0,32);
	step=t1_add(&model,0,apdu,sizeof(apdu),0xc3,&one,1);
	step->response_delay_ms=100;
	step=t1_add(&model,0xe3,&one,1,0,sw,2);
	step->rn=0;
	step=t1_add(&model,0x80,NULL,0,0,sw,2);
	step->rn=0;
	reader=t1_reader(&model);
	assert(!bsc_session_begin(reader,&options,&result));
	start=model.ms;
	assert(bsc_session_transmit(reader,&options,&command,&response,&result)==-ETIMEDOUT);
	assert(model.ms-start >= 2500 && model.ms-start < 2700);
	assert(result.t1_wtx==1 && model.index==model.count);
	assert(result.cleanup_verified && !model.active && model.releases==1);
	assert(!bsc_session_end(reader,&options,&result));
	bsc_reader_destroy(reader);
	options.receive_timeout_ms=5000;

	/* A continuous stream of valid WTX requests cannot keep a command alive
	 * past the 60-second cap or cause the application I block to be replayed. */
	init(0,32);
	for (unsigned int i=0; i<60; ++i) {
		step=t1_add(&model,i ? 0xe3 : 0,i ? &one : apdu,
			i ? 1 : sizeof(apdu),0xc3,&one,1);
		step->response_delay_ms=1200;
	}
	reader=t1_reader(&model);
	assert(!bsc_session_begin(reader,&options,&result));
	start=model.ms;
	assert(bsc_session_transmit(reader,&options,&command,&response,&result)==-ETIMEDOUT);
	assert(model.ms-start >= 60000 && model.ms-start < 60100);
	assert(result.t1_wtx > 30 && model.index < model.count);
	assert(result.cleanup_verified && !model.active && model.releases==1);
	assert(!bsc_session_end(reader,&options,&result));
	bsc_reader_destroy(reader);
	puts("PASS: valid WTX extends a slow command by one BWT, repeated WTX capped at60s, no APDU replay and verified shutdown");
}
static void transmit_wait(void)
{
	struct bsc_options options={.protocol=1};
	struct bsc_result result;
	init(0,32); model.tx_busy_samples=1;
	t1_add(&model,0,apdu,4,0,sw,2);
	struct bsc_reader *reader=t1_reader(&model);
	assert(!bsc_session_begin(reader,&options,&result));
	assert(!bsc_session_transmit(reader,&options,&command,&response,&result));
	assert(model.tx_max_gap==3 && !model.tx_sleeps);
	assert(!bsc_session_end(reader,&options,&result));
	bsc_reader_destroy(reader);
	puts("PASS: delayed TX-ready samples preserve checked polls without intra-block sleeps");
}
/* A host stall inside a block (2026-11-27: 13-17ms across one SMBus
 * transfer, CWT 4.5ms) breaks it on the line: the card answers it as an
 * invalid block while the transmitter never frees. Stop at once and let the
 * T=1 error recovery resend, instead of polling to the 5s command deadline. */
static void line_breaks(void)
{
	struct bsc_options options={.protocol=1,.receive_timeout_ms=5000};
	struct bsc_result result;
	for (int wtovf=1; wtovf>=0; --wtovf) {
		/* The command I-block breaks after two bytes; the card asks for it
		 *again with R(0, other error) and the resent block is answered. */
		init(0,32); model.break_frame=1; model.break_after=2; model.break_wtovf=wtovf;
		t1_add_broken(&model,0x82,NULL,0);
		t1_add(&model,0,apdu,4,0,sw,2);
		struct bsc_reader *reader=t1_reader(&model);
		assert(!bsc_session_begin(reader,&options,&result));
		int64_t start=model.ms;
		assert(!bsc_session_transmit(reader,&options,&command,&response,&result));
		assert(response.status_valid && response.sw1==0x90 && result.t1_retries==1);
		assert(model.index==model.count && !model.collisions);
		/* WTOVF stops at the next poll, a silent stall at the TRE bound. */
		assert(model.ms-start < 200); /* model ms: 85 WTOVF, 100 stall; deadline 5000 */
		assert(!bsc_session_end(reader,&options,&result) && result.cleanup_verified);
		bsc_reader_destroy(reader);
		/* The R block acknowledging a chained answer breaks after its NAD:
		 *the card's error R block makes the host repeat that R block. */
		init(0,32); model.break_frame=2; model.break_after=1; model.break_wtovf=wtovf;
		t1_add(&model,0,apdu,4,0x20,(uint8_t[]){1,2,3},3);
		t1_add_broken(&model,0x92,NULL,0);
		t1_add(&model,0x90,NULL,0,0x40,sw,2);
		reader=t1_reader(&model);
		assert(!bsc_session_begin(reader,&options,&result));
		assert(!bsc_session_transmit(reader,&options,&command,&response,&result));
		assert(response.length==3 && response.bytes[2]==3 && response.sw1==0x90);
		assert(result.t1_retries==1 && model.index==model.count && !model.collisions);
		assert(!bsc_session_end(reader,&options,&result) && result.cleanup_verified);
		bsc_reader_destroy(reader);
	}
	/* WTOVF latched before a block's first byte is block guard, not a break. */
	init(0,32); model.wtovf=1;
	t1_add(&model,0,apdu,4,0,sw,2);
	struct bsc_reader *reader=t1_reader(&model);
	assert(!bsc_session_begin(reader,&options,&result));
	model.wtovf=1;
	assert(!bsc_session_transmit(reader,&options,&command,&response,&result));
	assert(!result.t1_retries && model.index==model.count);
	assert(!bsc_session_end(reader,&options,&result));
	bsc_reader_destroy(reader);
	puts("PASS: a T=1 block broken on the line (WTOVF or a stalled transmitter) is answered and resent, not polled to the deadline; pre-block WTOVF ignored");
}
int main(void)
{
	checksum(); parameters(); blocks(); maximum(); registers(); sessions(); wtx_deadlines(); cleanup_faults(); transmit_wait(); line_breaks();
	return 0;
}
