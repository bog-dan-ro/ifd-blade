/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "card_model.h"
#include "bladesc_linux.h"
#include <ifdhandler.h>
#include <reader.h>

static struct model fake;
static int opens, closes;
int __wrap_bsc_linux_open(struct bsc_backend *backend, const char *device,
			  struct bsc_linux_info *info)
{
	if (info) *info=(struct bsc_linux_info){.reader_fast_poll=1};
	if (strcmp(device,"fake-ali1535")) return -ENODEV;
	struct bsc_reader *initial = create(&fake);
	bsc_reader_destroy(initial);
	fake.specific = 1;
	fake.regs[0x10] = 0x47;
	*backend = (struct bsc_backend){&fake,read_reg,write_reg,sleep_ms,now_ms};
	++opens; return 0;
}
void __wrap_bsc_linux_close(struct bsc_backend *backend)
{
	++closes; memset(backend,0,sizeof(*backend));
}
int main(void)
{
	uint8_t atr[33], data[258];
	DWORD length;
	SCARD_IO_HEADER send = {.Protocol=0}, receive;
	const DWORD lun = 0x10000;
	assert(IFDHCreateChannel(lun,2) == IFD_NOT_SUPPORTED);
	assert(IFDHCreateChannelByName(lun,"wrong") == IFD_NO_SUCH_DEVICE);
	assert(IFDHCreateChannelByName(lun,"fake-ali1535") == IFD_SUCCESS);
	assert(IFDHICCPresence(lun) == IFD_ICC_PRESENT && !fake.active);
	length=sizeof(data);
	assert(IFDHGetCapabilities(lun,TAG_IFD_SLOTS_NUMBER,&length,data) == IFD_SUCCESS && length==1 && data[0]==1);
	assert(IFDHGetCapabilities(lun+1,TAG_IFD_ATR,&length,data) == IFD_NO_SUCH_DEVICE);
	length=1;
	assert(IFDHPowerICC(lun,IFD_POWER_UP,atr,&length) == IFD_ERROR_INSUFFICIENT_BUFFER && !fake.releases);
	length=sizeof(atr);
	assert(IFDHPowerICC(lun,IFD_POWER_UP,atr,&length) == IFD_SUCCESS && length==22 && fake.active);
	assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T0,0,0,0,0) == IFD_SUCCESS);
	assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T1,0,0,0,0) == IFD_PROTOCOL_NOT_SUPPORTED);
	assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T0,IFD_NEGOTIATE_PTS1,0x13,0,0) == IFD_SUCCESS);
	length=sizeof(atr);
	assert(IFDHPowerICC(lun,IFD_RESET,atr,&length) == IFD_SUCCESS && length == 22 && fake.active);
	length=sizeof(atr);
	assert(IFDHPowerICC(lun,IFD_POWER_UP,atr,&length) == IFD_SUCCESS && fake.releases==2);
	/* Return raw613d; the client selects its next TPDU from that status. */
	uint8_t select[] = {0,0xa4,4,0,1,0,0};
	add(&fake,select,1,0,0x61,4);
	add(&fake,(uint8_t[]){0,0xc0,0,0,4},0,4,0x90,0);
	int before = fake.operations;
	length=2;
	assert(IFDHTransmitToICC(lun,send,select,sizeof(select),data,&length,&receive) == IFD_ERROR_INSUFFICIENT_BUFFER && !length && fake.operations==before);
	send.Protocol=SCARD_PROTOCOL_T0; length=sizeof(data);
	assert(IFDHTransmitToICC(lun,send,select,sizeof(select),data,&length,&receive) == IFD_PROTOCOL_NOT_SUPPORTED && !length);
	send.Protocol=0; length=sizeof(data);
	assert(IFDHTransmitToICC(lun,send,select,sizeof(select),data,&length,&receive) == IFD_SUCCESS);
	assert(length==2 && data[0]==0x61 && data[1]==4 && fake.active && fake.wire_index==1);
	uint8_t get[] = {0,0xc0,0,0,data[1]}; length=sizeof(data);
	assert(IFDHTransmitToICC(lun,send,get,sizeof(get),data,&length,&receive) == IFD_SUCCESS);
	assert(length==6 && data[4]==0x90 && !data[5] && receive.Protocol==0 && fake.releases==2);
	length=sizeof(data);
	assert(IFDHGetCapabilities(lun,SCARD_ATTR_ATR_STRING,&length,data) == IFD_SUCCESS && length==22);
	length=sizeof(atr);
	assert(IFDHPowerICC(lun,IFD_POWER_DOWN,atr,&length) == IFD_SUCCESS && !length && !fake.active);
	struct bsc_result result={0}; assert(!fake.active && fake.regs[0x19] == 0 && fake.warm_asserts == 2);
	assert(fake.regs[2]==0x74 && fake.regs[4]==12);
	assert(fake.regs[0x10]==0x07);
	length=sizeof(data);
	assert(IFDHGetCapabilities(lun,TAG_IFD_ATR,&length,data) == IFD_SUCCESS && !length);
	assert(IFDHCloseChannel(lun)==IFD_SUCCESS);
	assert(opens==closes-1); /* The failed open also called close on a zero backend. */
	/* Negotiable PPS1 through IFD, then extended case2 with a6c correction. */
	assert(IFDHCreateChannelByName(lun,"fake-ali1535")==IFD_SUCCESS);
	memcpy(fake.atr,(uint8_t[]){0x3b,0x10,0x13},3); fake.atr_length=3;
	fake.pps_enabled=1; fake.pps_length=4;
	memcpy(fake.pps_request,(uint8_t[]){0xff,0x10,0x13,0xfc},4);
	memcpy(fake.pps_reply,fake.pps_request,4);
	length=sizeof(atr); assert(IFDHPowerICC(lun,IFD_POWER_UP,atr,&length)==IFD_SUCCESS);
	assert(IFDHSetProtocolParameters(lun,SCARD_PROTOCOL_T0,IFD_NEGOTIATE_PTS1,0x13,0,0)==IFD_SUCCESS && fake.regs[2]==94);
	uint8_t ext[]={0,0xb0,0,0,0,0,4};
	add(&fake,(uint8_t[]){0,0xb0,0,0,4},0,0,0x6c,8);
	add(&fake,(uint8_t[]){0,0xb0,0,0,8},0,8,0x90,0);
	before=fake.operations; length=5;
	assert(IFDHTransmitToICC(lun,send,ext,sizeof(ext),data,&length,&receive)==IFD_ERROR_INSUFFICIENT_BUFFER && before==fake.operations);
	length=6;
	assert(IFDHTransmitToICC(lun,send,ext,sizeof(ext),data,&length,&receive)==IFD_SUCCESS && length==6);
	assert(data[0]==0 && data[3]==3 && data[4]==0x90 && data[5]==0);
	assert(IFDHCloseChannel(lun)==IFD_SUCCESS && fake.regs[2]==0x74);
	/* Keep shared model helpers compiled through an independent batch check. */
	struct model m;
	struct bsc_reader *reader=create(&m);
	add(&m,(uint8_t[]){0,0x84,0,0,0},0,0,0x6d,0);
	struct bsc_command command={(uint8_t[]){0,0x84,0,0},4,0};
	struct bsc_response response;
	assert(exchange(reader,&m,&command,1,&response,&result)==0);
	off(&m,&result); bsc_reader_destroy(reader);
	puts("PASS: IFD3 named channel, capabilities, cached ATR, protocol-mask/index distinction, raw61xx/manual GET RESPONSE, buffer preflight, shutdown and timer restoration");
	return 0;
}
