/* SPDX-License-Identifier: LGPL-2.1-or-later */
#ifndef BLADESC_FRONTEND_TRACE_H
#define BLADESC_FRONTEND_TRACE_H
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
/* Frontend diagnostics: no stdio or allocation inside a protocol operation. */
struct bsc_trace_event { int64_t ms; char phase[24], operation; uint8_t reg,value; int error; };
struct bsc_trace_buffer { struct bsc_trace_event events[4096]; size_t count, dropped; };
void bsc_trace_record(void *,const char *,int64_t,char,uint8_t,uint8_t,int);
void bsc_trace_flush(struct bsc_trace_buffer *,FILE *);
#endif
