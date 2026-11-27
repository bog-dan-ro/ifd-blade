/* SPDX-License-Identifier: LGPL-2.1-or-later */
#define _POSIX_C_SOURCE 200809L
#include "t1_model.h"
#include "bladesc_linux.h"
#include <ifdhandler.h>
#include <reader.h>
#include <sched.h>
#include <stdlib.h>

static int policy=SCHED_RR, priority=5, fast=1;
int __wrap_sched_getscheduler(pid_t pid) { (void)pid; return policy; }
int __wrap_sched_getparam(pid_t pid, struct sched_param *p) { (void)pid; p->sched_priority=priority; return 0; }

static struct t1_model model;
int __wrap_bsc_linux_open(struct bsc_backend *bus, const char *device, struct bsc_linux_info *info)
{
	if (info) *info=(struct bsc_linux_info){.reader_fast_poll=fast};
	if (strcmp(device,"fake-ali1535")) return -ENODEV;
	t1_model_init(&model);
	memcpy(model.atr,(uint8_t[]){0x3b,0xf0,0x13,0,0,0x81,0x31,0xfe,0x45,0xe8},10); model.atr_n=10;
	*bus=(struct bsc_backend){&model,t1_read,t1_write,t1_sleep,t1_now};
	return 0;
}
void __wrap_bsc_linux_close(struct bsc_backend *bus) { memset(bus,0,sizeof(*bus)); }
int main(void)
{
	const DWORD lun=0x10000;
	uint8_t atr[33], rx[258]; DWORD length;
	SCARD_IO_HEADER pci={.Protocol=1}, received;
	assert(IFDHCreateChannelByName(lun,"fake-ali1535")==IFD_SUCCESS);
	model.regs[0x10]=0x07;
	length=sizeof(rx);
	assert(IFDHGetCapabilities(lun,SCARD_ATTR_ASYNC_PROTOCOL_TYPES,&length,rx)==IFD_SUCCESS);
	DWORD protocols; memcpy(&protocols,rx,sizeof(protocols)); assert(protocols==3);
	length=sizeof(atr); assert(IFDHPowerICC(lun,IFD_POWER_UP,atr,&length)==IFD_SUCCESS && length==10);
	/* pcscd asks for no speed; the IFD negotiates the card's offered Di4. */
	struct t1_step *pps=&model.steps[model.count++];
	memcpy(pps->tx,(uint8_t[]){0xff,0x11,0x13,0xfd},4); pps->tn=4;
	memcpy(pps->rx,pps->tx,4); pps->rn=4;
	assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T1,0,0,0,0)==IFD_SUCCESS && model.index==1);
 int untouched=model.operations;
 /* PPS happens once; unqualified or repeated explicit requests do no I/O. */
 assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T1,IFD_NEGOTIATE_PTS1,0x13,0,0)==IFD_ERROR_PTS_FAILURE && model.operations==untouched);
 assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T1,IFD_NEGOTIATE_PTS1,0x14,0,0)==IFD_ERROR_PTS_FAILURE && model.operations==untouched);
 model.tx_midframe_status=0; /* PPS itself went out at the default speed */
	assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T0,0,0,0,0)==IFD_PROTOCOL_NOT_SUPPORTED);
	/* Case4 includes Le on the wire, raw61 status, no automatic follow-up. */
	uint8_t apdu[]={0,0xa4,4,0,1,0,4};
	t1_add(&model,0,apdu,sizeof(apdu),0,(uint8_t[]){1,2,0x61,4},4);
	int before=model.operations;
	length=5;
	assert(IFDHTransmitToICC(lun,pci,apdu,sizeof(apdu),rx,&length,&received)==IFD_ERROR_INSUFFICIENT_BUFFER && !length && before==model.operations);
	length=sizeof(rx); pci.Protocol=0;
	assert(IFDHTransmitToICC(lun,pci,apdu,sizeof(apdu),rx,&length,&received)==IFD_PROTOCOL_NOT_SUPPORTED && before==model.operations);
	length=sizeof(rx); pci.Protocol=1;
	assert(IFDHTransmitToICC(lun,pci,apdu,sizeof(apdu),rx,&length,&received)==IFD_SUCCESS);
	assert(length==4 && received.Protocol==1 && !memcmp(rx,(uint8_t[]){1,2,0x61,4},4) && model.index==2);
	/* At ETU94 a block is written back to back: no ready poll inside it. */
	assert(!model.tx_midframe_status);
	/* Unexpected card data exceeding Le never overruns the caller buffer. */
	uint8_t get[]={0,0xc0,0,0,1};
	t1_add(&model,0x40,get,sizeof(get),0x40,(uint8_t[]){1,2,3,0x90,0},5);
	length=3; memset(rx,0xcc,sizeof(rx));
	assert(IFDHTransmitToICC(lun,pci,get,sizeof(get),rx,&length,&received)==IFD_ERROR_INSUFFICIENT_BUFFER);
	assert(!length && rx[0]==0xcc && rx[3]==0xcc);
	length=sizeof(atr); assert(IFDHPowerICC(lun,IFD_RESET,atr,&length)==IFD_SUCCESS && model.releases==2);
	model.tx_midframe_status=0;
	t1_add(&model,0,apdu,sizeof(apdu),0,(uint8_t[]){0x90,0},2);
	length=sizeof(rx);
	assert(IFDHTransmitToICC(lun,pci,apdu,sizeof(apdu),rx,&length,&received)==IFD_SUCCESS && length==2);
	/* After the reset, without a new PPS: ETU372 again, ready polls are back. */
	assert(model.tx_midframe_status > 0);
	assert(IFDHCloseChannel(lun)==IFD_SUCCESS && !model.active && model.regs[0x10]==0x07 && model.regs[4]==12);
	/* Mixed-protocol card defaults to T=0; client selects T=1 with PPS. */
	assert(IFDHCreateChannelByName(lun,"fake-ali1535")==IFD_SUCCESS);
	memcpy(model.atr,(uint8_t[]){0x3b,0x80,0x80,1,1},5); model.atr_n=5;
	struct t1_step *s=&model.steps[model.count++];
	memcpy(s->tx,(uint8_t[]){0xff,1,0xfe},3); s->tn=3;
	memcpy(s->rx,s->tx,3); s->rn=3;
	length=sizeof(atr); assert(IFDHPowerICC(lun,IFD_POWER_UP,atr,&length)==IFD_SUCCESS);
	assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T1,0,0,0,0)==IFD_SUCCESS && model.index==1);
	t1_add(&model,0,apdu,sizeof(apdu),0,(uint8_t[]){0x90,0},2);
	length=sizeof(rx); assert(IFDHTransmitToICC(lun,pci,apdu,sizeof(apdu),rx,&length,&received)==IFD_SUCCESS);
	assert(IFDHCloseChannel(lun)==IFD_SUCCESS && !model.active);
	/* A card that does not answer our PPS: back to the default speed in the
	 *same call, and the next session for this card skips the PPS. */
	assert(IFDHCreateChannelByName(lun,"fake-ali1535")==IFD_SUCCESS);
	pps=&model.steps[model.count++];
	memcpy(pps->tx,(uint8_t[]){0xff,0x11,0x13,0xfd},4); pps->tn=4; pps->rn=0;
	length=sizeof(atr); assert(IFDHPowerICC(lun,IFD_POWER_UP,atr,&length)==IFD_SUCCESS);
	assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T1,0,0,0,0)==IFD_SUCCESS && model.index==1);
	model.tx_midframe_status=0;
	t1_add(&model,0,apdu,sizeof(apdu),0,(uint8_t[]){0x90,0},2);
	length=sizeof(rx); assert(IFDHTransmitToICC(lun,pci,apdu,sizeof(apdu),rx,&length,&received)==IFD_SUCCESS && length==2);
	assert(model.tx_midframe_status > 0); /* default speed: polls kept */
	length=sizeof(atr); assert(IFDHPowerICC(lun,IFD_RESET,atr,&length)==IFD_SUCCESS);
	untouched=model.operations;
	assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T1,0,0,0,0)==IFD_SUCCESS && model.index==2 && model.operations==untouched);
	assert(IFDHCloseChannel(lun)==IFD_SUCCESS && !model.active);
	/* BLADESC_T1_DEFAULT_SPEED=1 keeps every card at the default speed. */
	setenv("BLADESC_T1_DEFAULT_SPEED","1",1);
	assert(IFDHCreateChannelByName(lun,"fake-ali1535")==IFD_SUCCESS);
	memcpy(model.atr,(uint8_t[]){0x3b,0xf0,0x14,0,0,0x81,0x31,0xfe,0x45,0xef},10);
	length=sizeof(atr); assert(IFDHPowerICC(lun,IFD_POWER_UP,atr,&length)==IFD_SUCCESS);
	untouched=model.operations;
	assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T1,0,0,0,0)==IFD_SUCCESS && !model.index && model.operations==untouched);
	assert(IFDHCloseChannel(lun)==IFD_SUCCESS);
	unsetenv("BLADESC_T1_DEFAULT_SPEED");
	/* A failed exchange powers a still-inserted card off. Later transmits
	 *report a communication error: IFD_ICC_NOT_PRESENT would make pcscd mark
	 *the reader absent until it restarts, since presence never changes. */
	setenv("BLADESC_T1_DEFAULT_SPEED","1",1);
	assert(IFDHCreateChannelByName(lun,"fake-ali1535")==IFD_SUCCESS);
	length=sizeof(atr); assert(IFDHPowerICC(lun,IFD_POWER_UP,atr,&length)==IFD_SUCCESS);
	assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T1,0,0,0,0)==IFD_SUCCESS);
	t1_add(&model,0,apdu,sizeof(apdu),0,(uint8_t[]){0x90,0},2);
	model.fail_at=model.operations+5; length=sizeof(rx);
	assert(IFDHTransmitToICC(lun,pci,apdu,sizeof(apdu),rx,&length,&received)==IFD_COMMUNICATION_ERROR && !model.active);
	length=sizeof(rx);
	assert(IFDHTransmitToICC(lun,pci,apdu,sizeof(apdu),rx,&length,&received)==IFD_COMMUNICATION_ERROR && !length);
	assert(IFDHICCPresence(lun)==IFD_ICC_PRESENT);
	length=sizeof(atr); assert(IFDHPowerICC(lun,IFD_POWER_UP,atr,&length)==IFD_SUCCESS && model.active);
	length=sizeof(rx);
	assert(IFDHTransmitToICC(lun,pci,apdu,sizeof(apdu),rx,&length,&received)==IFD_SUCCESS && length==2);
	assert(IFDHCloseChannel(lun)==IFD_SUCCESS && !model.active);
	unsetenv("BLADESC_T1_DEFAULT_SPEED");
	/* Reject unqualified deployment/profile settings and always power off. */
 for (int mode=0;mode<5;++mode) {
  fast=mode!=0; policy=mode==1 ? SCHED_OTHER : SCHED_RR; priority=mode==2 ? 4 : 5;
  assert(IFDHCreateChannelByName(lun,"fake-ali1535")==IFD_SUCCESS);
  if (mode==3) model.atr[8]=0x44; /* BWI4/CWI4: shorter unqualified CWT. */
  if (mode==4) { /* TD3 advertises TC3 with CRC; recompute TCK. */
   memcpy(model.atr,(uint8_t[]){0x3b,0xf0,0x13,0,0,0x81,0x71,0xfe,0x45,1,0},11);
   model.atr_n=11;
  }
  model.atr[model.atr_n-1]=0;
  for (size_t i=1;i<model.atr_n-1;++i) model.atr[model.atr_n-1]^=model.atr[i];
  length=sizeof(atr);
  assert(IFDHPowerICC(lun,IFD_POWER_UP,atr,&length)==IFD_PROTOCOL_NOT_SUPPORTED && !length && !model.active);
  assert(IFDHCloseChannel(lun)==IFD_SUCCESS);
 }
 fast=1; policy=SCHED_RR; priority=5;
 assert(IFDHCreateChannelByName(lun,"fake-ali1535")==IFD_SUCCESS);
 length=sizeof(atr); assert(IFDHPowerICC(lun,IFD_POWER_UP,atr,&length)==IFD_SUCCESS);
 policy=SCHED_OTHER; length=sizeof(rx);
 assert(IFDHTransmitToICC(lun,pci,apdu,sizeof(apdu),rx,&length,&received)==IFD_PROTOCOL_NOT_SUPPORTED && !model.active && model.index==0);
 assert(IFDHCloseChannel(lun)==IFD_SUCCESS);
 puts("PASS: IFD T1 capability/mask/index, Di4 speed PPS with back-to-back blocks, refused-PPS fallback and per-card memory, opt-out, protocol PPS, whole case4, raw61xx, capacity preflight and over-response safety, persistent sequence, warm reset/off, dropped card reported present");
	return 0;
}
