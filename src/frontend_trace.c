/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "frontend_trace.h"
#include <string.h>
void bsc_trace_record(void *context,const char *phase,int64_t ms,char operation,
                      uint8_t reg,uint8_t value,int error)
{
 struct bsc_trace_buffer *buffer=context;
 if (buffer->count==sizeof(buffer->events)/sizeof(buffer->events[0])) { ++buffer->dropped; return; }
 struct bsc_trace_event *event=&buffer->events[buffer->count++];
 size_t length=strlen(phase);
 if (length>=sizeof(event->phase)) length=sizeof(event->phase)-1;
 memcpy(event->phase,phase,length); event->phase[length]=0;
 event->ms=ms; event->operation=operation; event->reg=reg; event->value=value; event->error=error;
}
void bsc_trace_flush(struct bsc_trace_buffer *buffer,FILE *file)
{
 for (size_t i=0;i<buffer->count;++i) {
  const struct bsc_trace_event *e=&buffer->events[i];
  fprintf(file,"bladesc t=%lldms %s %c physical[%02x]=%02x rc=%d\n",
          (long long)e->ms,e->phase,e->operation,e->reg,e->value,e->error);
 }
 if (buffer->dropped) fprintf(file,"bladesc trace truncated: %zu events dropped\n",buffer->dropped);
 buffer->count=buffer->dropped=0;
}
