/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Reproduce JCAlgTest 1.8.4 RSA length checks on an installed applet. */
#define _POSIX_C_SOURCE 200809L
#include <winscard.h>
#include <reader.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static double now_seconds(void)
{
	struct timespec ts;
	if (clock_gettime(CLOCK_MONOTONIC, &ts)) return -1;
	return (double)ts.tv_sec + (double)ts.tv_nsec / 1000000000.0;
}

static int transmit(SCARDHANDLE card, const char *name, const uint8_t *apdu,
		    DWORD size)
{
	uint8_t reply[258];
	DWORD length = sizeof(reply);
	double start = now_seconds();
	LONG rc = SCardTransmit(card, SCARD_PCI_T1, apdu, size, NULL,
				reply, &length);
	printf("%s: %s, %.3fs", name, pcsc_stringify_error(rc),
		now_seconds() - start);
	if (rc == SCARD_S_SUCCESS) {
		printf(", %lu bytes:", (unsigned long)length);
		for (DWORD i = 0; i < length; ++i) printf(" %02x", reply[i]);
	}
	putchar('\n');
	return rc != SCARD_S_SUCCESS || length < 2 ||
		(reply[length - 2] != 0x90 || reply[length - 1] != 0);
}

int main(int argc, char **argv)
{
	if (argc != 2 || (strcmp(argv[1], "1984") && strcmp(argv[1], "2048"))) {
		fputs("usage: pcsc_jcalgtest_rsa_probe 1984|2048\n", stderr);
		return 2;
	}
	static const uint8_t select_applet[] = {
		0, 0xa4, 4, 0, 10, 'J', 'C', 'A', 'l', 'g', 'T', 'e', 's', 't', '1', 0
	};
	static const uint8_t clear[] = {0xb0, 0xe2, 0, 0, 0};
	uint8_t rsa[] = {0xb0, 0x75, 0x19, 0, 3, 1, 0x07, 0xc0, 0};
	if (!strcmp(argv[1], "2048")) { rsa[6] = 8; rsa[7] = 0; }
	SCARDCONTEXT context;
	LONG rc = SCardEstablishContext(SCARD_SCOPE_SYSTEM, NULL, NULL, &context);
	if (rc != SCARD_S_SUCCESS) {
		fprintf(stderr, "SCardEstablishContext: %s\n", pcsc_stringify_error(rc));
		return 1;
	}
	DWORD names_length = 512;
	char names[512];
	rc = SCardListReaders(context, NULL, names, &names_length);
	if (rc != SCARD_S_SUCCESS || strncmp(names, "Blade STC Plus", 14)) {
		fprintf(stderr, "Blade reader: %s\n", pcsc_stringify_error(rc));
		SCardReleaseContext(context);
		return 1;
	}
	SCARDHANDLE card;
	DWORD protocol;
	rc = SCardConnect(context, names, SCARD_SHARE_EXCLUSIVE,
			  SCARD_PROTOCOL_T1, &card, &protocol);
	if (rc != SCARD_S_SUCCESS || protocol != SCARD_PROTOCOL_T1) {
		fprintf(stderr, "SCardConnect: %s, protocol %lu\n",
			pcsc_stringify_error(rc), (unsigned long)protocol);
		SCardReleaseContext(context);
		return 1;
	}
	printf("reader=%s, RSA=%s\n", names, argv[1]);
	int failed = transmit(card, "SELECT", select_applet, sizeof(select_applet)) ||
		transmit(card, "CLEAR", clear, sizeof(clear)) ||
		transmit(card, "RSA", rsa, sizeof(rsa));
	rc = SCardDisconnect(card, SCARD_UNPOWER_CARD);
	if (rc != SCARD_S_SUCCESS) {
		fprintf(stderr, "SCardDisconnect: %s\n", pcsc_stringify_error(rc));
		failed = 1;
	}
	SCardReleaseContext(context);
	return failed;
}
