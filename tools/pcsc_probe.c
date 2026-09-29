/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Finite PC/SC test: metadata SELECT, response-dependent GET RESPONSE,
 * artificial-AID SELECT, then explicit disconnect with unpower. */
#include <winscard.h>
#include <reader.h>
#include <stdio.h>
#include <string.h>

static int transmit(SCARDHANDLE card, const char *name, const unsigned char *command,
		    DWORD size, unsigned char response[258], DWORD *length)
{
	*length = 258;
	LONG rc = SCardTransmit(card,SCARD_PCI_T0,command,size,NULL,response,length);
	if (rc != SCARD_S_SUCCESS) {
		fprintf(stderr,"%s: %s (%lx)\n",name,pcsc_stringify_error(rc),(unsigned long)rc);
		return 1;
	}
	printf("%s response(%lu):",name,(unsigned long)*length);
	for (DWORD i=0;i<*length;++i) printf(" %02x",response[i]);
	putchar('\n');
	return *length < 2;
}
int main(int argc, char **argv)
{
	int reset=0, extended=0;
	for (int i=1;i<argc;++i) {
		if (!strcmp(argv[i],"--reset")) reset=1;
		else if (!strcmp(argv[i],"--extended")) extended=1;
		else { fputs("pcsc_probe [--reset] [--extended]\n",stderr); return 2; }
	}
	SCARDCONTEXT context;
	SCARDHANDLE card;
	DWORD protocol, length = 512;
	char readers[512];
	unsigned char response[258];
	int failed = 1;
	LONG rc = SCardEstablishContext(SCARD_SCOPE_SYSTEM,NULL,NULL,&context);
	if (rc != SCARD_S_SUCCESS) { fprintf(stderr,"context: %s\n",pcsc_stringify_error(rc)); return 1; }
	rc = SCardListReaders(context,NULL,readers,&length);
	if (rc != SCARD_S_SUCCESS) { fprintf(stderr,"list: %s\n",pcsc_stringify_error(rc)); goto context_out; }
	printf("reader: %s\n",readers);
	if (strncmp(readers,"Blade STC Plus",14)) goto context_out;
	rc = SCardConnect(context,readers,SCARD_SHARE_EXCLUSIVE,SCARD_PROTOCOL_T0,&card,&protocol);
	if (rc != SCARD_S_SUCCESS) { fprintf(stderr,"connect: %s\n",pcsc_stringify_error(rc)); goto context_out; }
	printf("protocol mask: %lu\n",(unsigned long)protocol);
	if (reset) {
		rc=SCardReconnect(card,SCARD_SHARE_EXCLUSIVE,SCARD_PROTOCOL_T0,SCARD_RESET_CARD,&protocol);
		printf("reconnect/warm reset: %s\n",pcsc_stringify_error(rc));
		if (rc!=SCARD_S_SUCCESS) goto card_out;
		unsigned char atr[33]; DWORD atr_length=sizeof(atr);
		rc=SCardGetAttrib(card,SCARD_ATTR_ATR_STRING,atr,&atr_length);
		if (rc!=SCARD_S_SUCCESS) goto card_out;
		printf("post-reset ATR(%lu):",(unsigned long)atr_length);
		for (DWORD i=0;i<atr_length;++i) printf(" %02x",atr[i]);
		putchar('\n');
	}
	const unsigned char select[] = {0,0xa4,4,0,7,0xa0,0,0,0,3,0x10,0x10};
	if (transmit(card,"Visa SELECT",select,sizeof(select),response,&length)) goto card_out;
	if (length != 2 || response[0] != 0x61) goto card_out;
	unsigned char get[] = {0,0xc0,0,0,response[1]};
	unsigned char extget[]={0,0xc0,0,0,0,1,0};
	if (transmit(card,extended ? "Extended GET RESPONSE" : "GET RESPONSE",
		extended ? extget : get,extended ? sizeof(extget) : sizeof(get),response,&length)) goto card_out;
	if (length < 3 || response[length-2] != 0x90 || response[length-1] != 0) goto card_out;
	const unsigned char dummy[] = {0,0xa4,4,0,7,0x42,0x4c,0x41,0x44,0x45,0x53,0x43};
	if (transmit(card,"Artificial AID SELECT",dummy,sizeof(dummy),response,&length)) goto card_out;
	if (length != 2 || response[0] != 0x6a || response[1] != 0x82) goto card_out;
	failed = 0;
card_out:
	rc = SCardDisconnect(card,SCARD_UNPOWER_CARD);
	printf("disconnect/unpower: %s\n",pcsc_stringify_error(rc));
	if (rc != SCARD_S_SUCCESS) failed = 1;
context_out:
	SCardReleaseContext(context);
	return failed;
}
