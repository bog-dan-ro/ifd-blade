/* SPDX-License-Identifier: LGPL-2.1-or-later */
#ifndef BSC_T1_INTERNAL_H
#define BSC_T1_INTERNAL_H
#include "bladesc.h"

/* 255 is invalid LEN but must fit so a corrupt frame can be consumed. */
#define BSC_T1_FRAME_MAX 260
struct bsc_t1_state {
	uint8_t ns, nr, ifsc, ifsd, initial_ifsc, crc;
	int started, received;
	unsigned int blocks, retries, resyncs, wtx;
};
struct bsc_t1_link {
	void *context;
	int (*send)(void *, const uint8_t *, size_t);
	/* -ETIME is a block timeout, -EBADMSG parity, -EILSEQ partial frame.
	 * Other errors (including whole-command ETIMEDOUT) are fatal. */
	int (*receive)(void *, uint8_t *, size_t *, unsigned int multiplier);
	int (*quiet)(void *); /* Consume until >max(CWT,BGT) silence. */
	/* Optional finite whole-command credit for a validated card S(WTX). */
	int (*wtx)(void *, unsigned int multiplier);
};
size_t bsc_t1_encode(uint8_t *frame, int crc, uint8_t pcb,
		     const uint8_t *data, size_t length);
int bsc_t1_check(const uint8_t *frame, size_t length, int crc);
void bsc_t1_init(struct bsc_t1_state *, const struct bsc_t1_parameters *);
int bsc_t1_ifsd(struct bsc_t1_state *, const struct bsc_t1_link *, uint8_t);
int bsc_t1_exchange(struct bsc_t1_state *, const struct bsc_t1_link *,
		    const struct bsc_command *, struct bsc_response *);
#endif
