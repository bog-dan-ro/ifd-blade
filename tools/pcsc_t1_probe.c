/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Finite T=1 PC/SC gate: two artificial-AID SELECTs, warm reset, one SELECT.
 * No application status is treated as card identification or write access. */
#include <winscard.h>
#include <reader.h>
#include <stdio.h>
#include <string.h>

static int select_dummy(SCARDHANDLE card, int format)
{
	static const unsigned char apdu[]={0,0xa4,4,0,7,0x42,0x4c,0x41,0x44,0x45,0x53,0x43};
	static const unsigned char case4[]={0,0xa4,4,0,7,0x42,0x4c,0x41,0x44,0x45,0x53,0x43,0};
	static const unsigned char extended[]={0,0xa4,4,0,0,0,7,0x42,0x4c,0x41,0x44,0x45,0x53,0x43,1,0};
	unsigned char long_select[261]={0,0xa4,4,0,255,0x42,0x4c,0x41,0x44,0x45,0x53,0x43};
	const unsigned char *command=format==3 ? long_select : format==2 ? extended : format==1 ? case4 : apdu;
	DWORD size=format==3 ? sizeof(long_select) : format==2 ? sizeof(extended) : format==1 ? sizeof(case4) : sizeof(apdu);
	unsigned char response[258];
	DWORD length=sizeof(response);
	LONG rc=SCardTransmit(card,SCARD_PCI_T1,command,size,NULL,response,&length);
	printf("T1 SELECT format=%d: %s length=%lu",format,pcsc_stringify_error(rc),(unsigned long)length);
	if (rc==SCARD_S_SUCCESS) for (DWORD i=0;i<length;++i) printf(" %02x",response[i]);
	putchar('\n');
	return rc!=SCARD_S_SUCCESS || length<2;
}
int main(int argc, char **argv)
{
	int formats=argc==2 && !strcmp(argv[1],"--formats");
	int outgoing=argc==2 && !strcmp(argv[1],"--outgoing");
	if (argc!=1 && !formats && !outgoing) { fputs("pcsc_t1_probe [--formats|--outgoing]\n",stderr); return 2; }
	SCARDCONTEXT context;
	SCARDHANDLE card;
	DWORD protocol=0, length=512;
	char readers[512];
	int failed=1;
	LONG rc=SCardEstablishContext(SCARD_SCOPE_SYSTEM,NULL,NULL,&context);
	if (rc!=SCARD_S_SUCCESS) return 1;
	rc=SCardListReaders(context,NULL,readers,&length);
	if (rc!=SCARD_S_SUCCESS || strncmp(readers,"Blade STC Plus",14)) goto context_out;
	printf("reader=%s\n",readers);
	rc=SCardConnect(context,readers,SCARD_SHARE_EXCLUSIVE,SCARD_PROTOCOL_T1,&card,&protocol);
	printf("connect=%s protocol_mask=%lu\n",pcsc_stringify_error(rc),(unsigned long)protocol);
	if (rc!=SCARD_S_SUCCESS) goto context_out;
	if (protocol!=SCARD_PROTOCOL_T1 || select_dummy(card,outgoing ? 3 : formats ? 1 : 0) ||
	    select_dummy(card,outgoing ? 1 : formats ? 2 : 0)) goto card_out;
	rc=SCardReconnect(card,SCARD_SHARE_EXCLUSIVE,SCARD_PROTOCOL_T1,SCARD_RESET_CARD,&protocol);
	printf("reconnect/reset=%s protocol_mask=%lu\n",pcsc_stringify_error(rc),(unsigned long)protocol);
	if (rc!=SCARD_S_SUCCESS || protocol!=SCARD_PROTOCOL_T1) goto card_out;
	unsigned char atr[33]; length=sizeof(atr);
	rc=SCardGetAttrib(card,SCARD_ATTR_ATR_STRING,atr,&length);
	if (rc!=SCARD_S_SUCCESS) goto card_out;
	printf("post-reset ATR:"); for (DWORD i=0;i<length;++i) printf(" %02x",atr[i]); putchar('\n');
	if (select_dummy(card,formats || outgoing ? 1 : 0)) goto card_out;
	failed=0;
card_out:
	rc=SCardDisconnect(card,SCARD_UNPOWER_CARD);
	printf("disconnect/unpower=%s\n",pcsc_stringify_error(rc));
	if (rc!=SCARD_S_SUCCESS) failed=1;
context_out:
	rc=SCardReleaseContext(context);
	return failed || rc!=SCARD_S_SUCCESS;
}
