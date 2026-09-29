/* SPDX-License-Identifier: LGPL-2.1-or-later */
#define _POSIX_C_SOURCE 200809L
/* Finite crash/removal qualification. Only SELECT the artificial BLADESC AID. */
#include <winscard.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
int main(int argc, char **argv)
{
 if (argc!=2 || (strcmp(argv[1],"--hold") && strcmp(argv[1],"--remove"))) return 2;
 int removal=!strcmp(argv[1],"--remove"), failed=1;
 SCARDCONTEXT context; SCARDHANDLE card; DWORD protocol=0, length=512;
 char readers[512];
 LONG rc=SCardEstablishContext(SCARD_SCOPE_SYSTEM,NULL,NULL,&context);
 if (rc!=SCARD_S_SUCCESS) return 1;
 rc=SCardListReaders(context,NULL,readers,&length);
 if (rc!=SCARD_S_SUCCESS || strncmp(readers,"Blade STC Plus",14)) goto out;
 rc=SCardConnect(context,readers,SCARD_SHARE_EXCLUSIVE,SCARD_PROTOCOL_ANY,&card,&protocol);
 printf("connect=%s protocol=%lu\n",pcsc_stringify_error(rc),(unsigned long)protocol);
 if (rc!=SCARD_S_SUCCESS) goto out;
 const unsigned char select[]={0,0xa4,4,0,7,0x42,0x4c,0x41,0x44,0x45,0x53,0x43};
 const SCARD_IO_REQUEST *pci=protocol==SCARD_PROTOCOL_T1 ? SCARD_PCI_T1 : SCARD_PCI_T0;
 unsigned char response[258]; length=sizeof(response);
 rc=SCardTransmit(card,pci,select,sizeof(select),NULL,response,&length);
 printf("SELECT=%s length=%lu\n",pcsc_stringify_error(rc),(unsigned long)length);
 if (rc!=SCARD_S_SUCCESS || length<2) goto disconnect;
 puts(removal ? "REMOVAL_READY" : "HELD_POWERED"); fflush(stdout);
 if (!removal) { sleep(30); failed=0; }
 else {
  struct timespec start, now, pause={0,10000000}; clock_gettime(CLOCK_MONOTONIC,&start);
  unsigned count=0;
  do {
   length=sizeof(response); rc=SCardTransmit(card,pci,select,sizeof(select),NULL,response,&length); ++count;
   if (rc!=SCARD_S_SUCCESS) {
    printf("removal transmit=%s count=%u\n",pcsc_stringify_error(rc),count);
    failed=rc!=SCARD_W_REMOVED_CARD && rc!=SCARD_E_NO_SMARTCARD && rc!=SCARD_E_NOT_TRANSACTED;
    break;
   }
   nanosleep(&pause,NULL); clock_gettime(CLOCK_MONOTONIC,&now);
  } while (now.tv_sec-start.tv_sec<180);
 }
disconnect:
 rc=SCardDisconnect(card,SCARD_UNPOWER_CARD);
 printf("disconnect=%s\n",pcsc_stringify_error(rc));
 if (!removal && rc!=SCARD_S_SUCCESS) failed=1;
out:
 SCardReleaseContext(context); return failed;
}
