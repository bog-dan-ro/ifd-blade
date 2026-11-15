/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "card_model.h"

static int exercise(int fault_at, int cancel_at)
{
	struct model m;
	struct bsc_reader *reader = create(&m);
	struct bsc_options options = {.receive_timeout_ms = 2000, .trace = trace,
		.trace_context = &m, .cancelled = cancelled, .cancel_context = &m};
	struct bsc_result result;
	struct bsc_response response;
	const uint8_t select[] = {0,0xa4,4,0,1,0};
	struct bsc_command command = {select,sizeof(select),0};
	int rc;
	m.specific = 1; m.fail_at = fault_at; m.cancel_at = cancel_at;
	/* Card insertion can leave UEN clear. End/failed activation must restore
	 *the configuration captured before the UART reset writes. */
	m.regs[0x10] = 0x07;
	add(&m,select,1,0,0x61,4);
	add(&m,(uint8_t[]){0,0xc0,0,0,4},0,4,0x90,0);
	rc = bsc_session_begin(reader,&options,&result);
	if (!rc) {
		assert(m.active && result.atr_length == 22 && m.regs[2] == 94);
		rc = bsc_session_transmit(reader,&options,&command,&response,&result);
	}
	if (!rc) {
		assert(m.active && response.status_valid && response.sw1 == 0x61);
		/* Choose next command from the first call's response. */
		uint8_t next[] = {0,0xc0,0,0,response.sw2};
		command = (struct bsc_command){next,sizeof(next),0};
		rc = bsc_session_transmit(reader,&options,&command,&response,&result);
		if (!rc) assert(response.length == 4 && response.sw1 == 0x90 && result.commands_completed == 2);
	}
	int before_end = m.operations;
	int ended = bsc_session_end(reader,&options,&result);
	if (!fault_at && !cancel_at) assert(!rc && !ended && result.cleanup_verified);
	if (fault_at || cancel_at) assert(rc || ended);
	/* One transient fault may be in cleanup; explicit end retries retained state. */
	assert(bsc_session_end(reader,NULL,&result) == 0);
	assert(m.regs[1] == 1 && m.regs[2] == 0x74 && m.regs[4] == 12);
	assert(m.regs[0x10] == 0x07);
	if (result.uart_changed) assert(result.uart_restored);
	off(&m,&result);
	int total = m.operations;
	bsc_reader_destroy(reader);
	return fault_at == -1 ? before_end : total;
}

int main(void)
{
	int total = exercise(0,0);
	for (int i=1; i<=total; ++i) exercise(i,0);
	/* Cancellation is ignored in cleanup, so cover only begin/transmits. */
	struct model m;
	struct bsc_reader *reader = create(&m);
	struct bsc_result result;
	struct bsc_response response;
	struct bsc_presence presence;
	const uint8_t bytes[] = {0,0x84,0,0};
	struct bsc_command command = {bytes,4,0};
	/* Powered-on reader: card inserted, IOConfig never written, sense reads 0.
	 *Only prepare's reader setup makes the card visible to presence polling. */
	assert(bsc_presence_sample(reader,&presence) == 0 && !presence.present);
	assert(bsc_reader_prepare(reader,NULL,&result) == 0 && !m.releases);
	assert(m.regs[0x17] == 3 && m.regs[0x1c] == 0xff && m.regs[0] == 5);
	assert(bsc_presence_sample(reader,&presence) == 0 && presence.present && !m.active);
	assert(bsc_session_transmit(reader,NULL,&command,&response,&result) == -ENOTCONN);
	assert(bsc_session_begin(reader,NULL,&result) == 0);
	int ops = m.operations;
	assert(bsc_session_begin(reader,NULL,&result) == -EBUSY);
	assert(bsc_collect_atr(reader,NULL,&result) == -EBUSY);
	assert(bsc_power_off(reader,NULL,&result) == -EBUSY);
	assert(bsc_reader_prepare(reader,NULL,&result) == -EBUSY);
	assert(exchange(reader,&m,&command,1,&response,&result) == -EBUSY);
	command.length = 3;
	assert(bsc_session_transmit(reader,NULL,&command,&response,&result) == -EINVAL);
	assert(m.operations == ops && m.active);
	assert(bsc_presence_sample(reader,&presence) == 0 && presence.present && m.active);
	m.removed = 1;
	assert(bsc_presence_sample(reader,&presence) == 0 && !presence.present && !m.active);
	assert(bsc_session_transmit(reader,NULL,&command,&response,&result) == -ENOTCONN);
	assert(bsc_session_end(reader,NULL,&result) == 0);
	off(&m,&result); bsc_reader_destroy(reader);
	/* Never configure IOConfig under a powered card; the IFD recovers first. */
	reader = create(&m); m.regs[0x19] = 0xd1;
	assert(bsc_reader_prepare(reader,NULL,&result) == -EBUSY && !m.regs[0x17] && !m.regs[0x1c]);
	m.regs[0x19] = 0; bsc_reader_destroy(reader);
	reader = create(&m); m.specific = 1;
	assert(bsc_session_begin(reader,NULL,&result) == 0 && m.active);
	bsc_reader_destroy(reader);
	assert(!m.active && m.regs[2] == 0x74 && m.regs[4] == 12);
	printf("PASS: response-dependent persistent session, Card B timers, %d bus faults, conflict/invalid-input guards, removal, destroy cleanup\n",total);
	/* Determine normal-operation call count before end independently. */
	reader = create(&m); m.specific=1;
	struct bsc_options options = {.cancelled=cancelled,.cancel_context=&m};
	assert(bsc_session_begin(reader,&options,&result) == 0);
	int begin_ops = m.operations;
	bsc_reader_destroy(reader);
	for (int i=1;i<=begin_ops;++i) {
		reader=create(&m);m.specific=1;m.cancel_at=i;
		assert(bsc_session_begin(reader,&options,&result) == -ECANCELED);
		off(&m,&result);bsc_reader_destroy(reader);
	}
	reader=create(&m);m.specific=1;
	assert(bsc_session_begin(reader,NULL,&result) == 0);
	add(&m,(uint8_t[]){0,0x84,0,0,0},0,0,0x6d,0);
	command=(struct bsc_command){bytes,4,0};m.cancelled=1;
	assert(bsc_session_transmit(reader,&options,&command,&response,&result) == -ECANCELED);
	assert(!m.active && result.cleanup_verified);
	bsc_reader_destroy(reader);
	puts("PASS: begin/command cancellation fails closed, no retained callback lifetime");
	return 0;
}
