/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "t1_model.h"
#include "bladesc_linux.h"
#include <ifdhandler.h>
#include <reader.h>
#include <sched.h>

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
	assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T1,0,0,0,0)==IFD_SUCCESS);
 int untouched=model.operations;
 assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T1,IFD_NEGOTIATE_PTS1,0x13,0,0)==IFD_ERROR_PTS_FAILURE && model.operations==untouched);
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
	assert(length==4 && received.Protocol==1 && !memcmp(rx,(uint8_t[]){1,2,0x61,4},4) && model.index==1);
	/* Unexpected card data exceeding Le never overruns the caller buffer. */
	uint8_t get[]={0,0xc0,0,0,1};
	t1_add(&model,0x40,get,sizeof(get),0x40,(uint8_t[]){1,2,3,0x90,0},5);
	length=3; memset(rx,0xcc,sizeof(rx));
	assert(IFDHTransmitToICC(lun,pci,get,sizeof(get),rx,&length,&received)==IFD_ERROR_INSUFFICIENT_BUFFER);
	assert(!length && rx[0]==0xcc && rx[3]==0xcc);
	length=sizeof(atr); assert(IFDHPowerICC(lun,IFD_RESET,atr,&length)==IFD_SUCCESS && model.releases==2);
	t1_add(&model,0,apdu,sizeof(apdu),0,(uint8_t[]){0x90,0},2);
	length=sizeof(rx);
	assert(IFDHTransmitToICC(lun,pci,apdu,sizeof(apdu),rx,&length,&received)==IFD_SUCCESS && length==2);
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
 puts("PASS: IFD T1 capability/mask/index, protocol PPS, whole case4, raw61xx, capacity preflight and over-response safety, persistent sequence, warm reset/off");
	return 0;
}
