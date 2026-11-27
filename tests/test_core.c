/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Deterministic register model: proves software bounds/order/cleanup, not
 * STC electrical behavior. No Linux backend or device open is linked. */
#include "bladesc.h"
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

struct model {
	uint8_t regs[64], bytes[40], written[1024][2];
	size_t length, cursor, writes;
	int operations, fail_at, cancel_at, cancelled;
	int activated, releases, movement, absent, rx_fault, endless, never_rx;
	uint8_t control_read_mask;
	int recorded_readback, echo_pending;
	int bad_control_readback, fail_off, clock_stuck, wrong_id, delayed_ms;
	int64_t ms, released_ms;
};
static int fault(struct model *model)
{
	++model->operations;
	if (model->cancel_at == model->operations) model->cancelled = 1;
	return model->fail_at == model->operations ? -EREMOTEIO : 0;
}
static int read_reg(void *context, uint8_t reg, uint8_t *value)
{
	struct model *model = context;
	int rc = fault(model);
	if (rc) return rc;
	assert(reg < 64);
	if (reg == 0x3f) *value = model->regs[0x3c] == 3 && !model->wrong_id ? 0x40 : 0;
	else if (reg == 0x17) *value = (model->regs[reg] & (uint8_t)~1) | !model->absent;
	else if (reg == 0x12) {
		*value = model->activated && model->movement ? 1 : 0;
		if (!model->activated && model->endless) *value |= 0x10;
		if (model->activated && !model->never_rx && model->cursor < model->length &&
		    model->ms >= model->released_ms + model->delayed_ms)
			*value |= 0x10 | model->rx_fault;
	} else if (reg == 0x16) {
		if (!model->activated) { assert(model->endless); *value = 0xff; }
		else { assert(model->cursor < model->length); *value = model->bytes[model->cursor++]; }
	} else if (reg == 0x19 && model->recorded_readback && model->echo_pending) {
		/* Replay measured immediate observations; not a hardware bit mask. */
		uint8_t intended = model->regs[reg];
		*value = intended == 0x80 ? 0 : intended == 0xc1 ? 0x41 :
			 intended == 0xf1 ? 0x71 : intended;
		model->echo_pending = 0;
	} else if (reg == 0x19 && model->bad_control_readback && model->activated)
		*value = model->regs[reg] ^ 0x10;
	else if (reg == 0x19) *value = model->regs[reg] & model->control_read_mask;
	else *value = model->regs[reg];
	return 0;
}
static int write_reg(void *context, uint8_t reg, uint8_t value)
{
	struct model *model = context;
	int rc;
	assert(reg != 0x16); /* No APDU/data register write in this version. */
	assert(model->writes < 1024);
	model->written[model->writes][0] = reg;
	model->written[model->writes++][1] = value;
	rc = fault(model);
	/* A failed ioctl may have applied its write; cleanup must handle this. */
	if (reg == 0x19 && !value && model->activated && model->fail_off) return -EIO;
	if (reg == 0x3c && model->clock_stuck) return rc;
	model->regs[reg] = value;
	if (reg == 0x19) model->echo_pending = 1;
	if (reg == 0x10 && value == 0x20) model->regs[reg] = 0; /* command self-clear */
	if (reg == 0x19 && (value & 0x20)) {
		if (!model->activated) { ++model->releases; model->released_ms = model->ms; }
		model->activated = 1;
	}
	return rc;
}
static int sleep_ms(void *context, unsigned int ms)
{
	((struct model *)context)->ms += ms;
	return 0;
}
static int64_t now_ms(void *context) { return ((struct model *)context)->ms; }
static int is_cancelled(void *context) { return ((struct model *)context)->cancelled; }

static struct bsc_reader *initialize(struct model *model)
{
	struct bsc_reader *reader;
	struct bsc_backend backend = {model, read_reg, write_reg, sleep_ms, now_ms};
	memset(model, 0, sizeof(*model));
	model->control_read_mask = 0xff;
	model->bytes[0] = 0x3b;
	model->length = 2;
	assert(bsc_reader_create(&reader, &backend) == 0);
	assert(!model->operations && !model->writes);
	return reader;
}
static int collect(struct bsc_reader *reader, struct model *model, struct bsc_result *result)
{
	struct bsc_options options = {.receive_timeout_ms = 40,
		.cancelled = is_cancelled, .cancel_context = model};
	return bsc_collect_atr(reader, &options, result);
}
static void parser_tests(void)
{
	struct bsc_atr_info info;
	const uint8_t live[] = {0x3b,0xff,0x13,0,0,0x10,0,0x31,1,0xf1,0x56,0x40,
		0x11,0,0x19,0,0,0,0,0,0,0};
	for (size_t i = 0; i < sizeof(live); ++i)
		assert(bsc_atr_parse(live, i, &info) == 0);
	assert(bsc_atr_parse(live, sizeof(live), &info) == 1);
	assert(info.protocols == 1 && !info.has_tck && info.historical_offset == 7 &&
	       info.historical_length == 15);
	const uint8_t card_a[] = {0x3b,0x6b,0,0,0,0x31,0xc1,0x64,8,0x60,0x32,6,15,0x90,0};
	for (size_t i = 0; i < sizeof(card_a); ++i)
		assert(bsc_atr_parse(card_a, i, &info) == 0);
	assert(bsc_atr_parse(card_a, sizeof(card_a), &info) == 1);
	assert(info.protocols == 1 && !info.has_tck && info.historical_offset == 4 &&
	       info.historical_length == 11);
	const uint8_t direct[] = {0x3b, 0};
	const uint8_t inverse[] = {0x3f, 0};
	const uint8_t mixed[] = {0x3b, 0x80, 0x81, 0, 1};
	const uint8_t bad_tck[] = {0x3b, 0x80, 1, 0};
	const uint8_t interfaces[] = {0x3b, 0xf2, 0x11, 0x22, 0x33, 0, 0xaa, 0xbb};
	uint8_t endless[BSC_ATR_MAX], extra[] = {0x3b, 0, 1};
	assert(bsc_atr_parse(NULL, 0, &info) == 0);
	assert(bsc_atr_parse(NULL, 1, &info) == -EINVAL);
	assert(bsc_atr_parse(direct, 1, &info) == 0);
	assert(bsc_atr_parse(direct, 2, &info) == 1 && info.protocols == 1 && !info.has_tck);
	assert(bsc_atr_parse(inverse, 2, &info) == 1 && info.inverse);
	for (size_t i = 0; i < sizeof(mixed); ++i)
		assert(bsc_atr_parse(mixed, i, &info) == 0);
	assert(bsc_atr_parse(mixed, sizeof(mixed), &info) == 1 && info.has_tck && info.protocols == 3);
	assert(bsc_atr_parse(bad_tck, sizeof(bad_tck), &info) == -EILSEQ);
	assert(bsc_atr_parse(interfaces, sizeof(interfaces), &info) == 1);
	assert(info.historical_length == 2 && info.historical_offset == 6);
	assert(bsc_atr_parse(extra, sizeof(extra), &info) == -EILSEQ);
	memset(endless, 0x80, sizeof(endless)); endless[0] = 0x3b;
	assert(bsc_atr_parse(endless, sizeof(endless), &info) == -EMSGSIZE);
	assert(bsc_atr_parse(endless, BSC_ATR_MAX + 1, &info) == -EMSGSIZE);
	/* Deterministic fuzz prefixes: exercise every byte parser bound under ASan. */
	unsigned int random = 0x719;
	for (int i = 0; i < 20000; ++i) {
		for (size_t j = 0; j < sizeof(endless); ++j) {
			random = random * 1664525U + 1013904223U;
			endless[j] = (uint8_t)(random >> 24);
		}
		(void)bsc_atr_parse(endless, (size_t)i % (BSC_ATR_MAX + 1), &info);
	}
	puts("PASS: ATR framing, interface groups, mixed protocols/TCK, max33, fuzz prefixes");
}
static void require_off(const struct model *model, const struct bsc_result *result)
{
	assert(model->releases <= 1);
	if (result->card_owned) assert(model->regs[0x19] == 0);
}

static uint8_t fast_for(const uint8_t *atr, size_t n)
{
	struct bsc_t1_parameters p;
	assert(!bsc_t1_parameters(atr, n, &p));
	return bsc_t1_fast_ta1(&p);
}
static void test_t1_fast_policy(void)
{
	/* The JTaxCoreV1 card: offers Fi372/Di12 (ETU31), CWI5 -> Di4 (ETU94). */
	const uint8_t jtax[]={0x3b,0xfa,0x18,0,0,0x81,0x31,0xfe,0x45,0x4a,0x54,0x61,0x78,0x43,
		0x6f,0x72,0x65,0x56,0x31,0xb2};
	assert(fast_for(jtax,sizeof(jtax))==0x13);
	/* Healthcare-style TA1=13 keeps Di4; default-only cards stay at 0x11. */
	const uint8_t di4[]={0x3b,0xf0,0x13,0,0,0x81,0x31,0xfe,0x45,0xe8};
	assert(fast_for(di4,sizeof(di4))==0x13);
	const uint8_t def[]={0x3b,0xf0,0x11,0,0,0x81,0x31,0xfe,0x45,0xea};
	assert(fast_for(def,sizeof(def))==0x11);
	/* CWI4 (27 ETU): ETU94 gives CWT<1ms, so only Di2 (ETU186) qualifies. */
	const uint8_t cwi4[]={0x3b,0xf0,0x18,0,0,0x81,0x31,0xfe,0x44,0xe2};
	assert(fast_for(cwi4,sizeof(cwi4))==0x12);
	/* Fi512/Di32 offer: the fastest qualifying pair is still ETU94. */
	const uint8_t f512[]={0x3b,0xf0,0x96,0,0,0x81,0x31,0xfe,0x45,0x6d};
	assert(fast_for(f512,sizeof(f512))==0x13);
	assert(bsc_t1_fast_ta1(NULL)==0x11);
	puts("PASS: T1 speed policy: fastest offered Fi/Di with ETU>=94 and CWT>=1ms, default otherwise");
}

int main(void)
{
	test_t1_fast_policy();
	struct model model;
	struct bsc_reader *reader;
	struct bsc_result result;
	int rc, normal_operations;
	parser_tests();
	reader = initialize(&model);
	assert(collect(reader, &model, &result) == 0);
	assert(result.atr_length == 2 && result.cleanup_verified);
	assert(model.regs[0x19] == 0 && model.regs[0x3c] == 3);
	assert(model.releases == 1);
	/* Assert the corrected RMW stages, not cf/cf/df/ff from raw Ghidra. */
	uint8_t control[16]; size_t count = 0;
	for (size_t i = 0; i < model.writes; ++i)
		if (model.written[i][0] == 0x19) control[count++] = model.written[i][1];
	const uint8_t expected[] = {0, 0x80, 0xc1, 0xd1, 0xf1, 0xd1, 0};
	assert(count == sizeof(expected) && !memcmp(control, expected, count));
	normal_operations = model.operations;
	bsc_reader_destroy(reader);
	for (int i = 1; i <= normal_operations; ++i) {
		reader = initialize(&model); model.fail_at = i;
		rc = collect(reader, &model, &result);
		assert(rc != 0 && model.operations >= i);
		require_off(&model, &result);
		bsc_reader_destroy(reader);
		reader = initialize(&model); model.cancel_at = i;
		rc = collect(reader, &model, &result);
		assert(model.cancelled);
		assert(rc == -ECANCELED || (rc == 0 && result.cleanup_verified));
		require_off(&model, &result);
		bsc_reader_destroy(reader);
	}
	printf("PASS: %d operation-boundary failures and cancellations, single reset, cleanup after applied failed writes\n", normal_operations * 2);

	reader = initialize(&model); model.never_rx = 1;
	assert(collect(reader, &model, &result) == -ETIMEDOUT);
	assert(model.ms < 200 && result.cleanup_verified && result.polls <= 20);
	require_off(&model, &result); bsc_reader_destroy(reader);
	reader = initialize(&model); model.delayed_ms = 38;
	assert(collect(reader, &model, &result) == 0 && result.cleanup_verified);
	bsc_reader_destroy(reader);
	reader = initialize(&model); model.absent = 1;
	assert(collect(reader, &model, &result) == -ENOMEDIUM && !model.releases);
	require_off(&model, &result); bsc_reader_destroy(reader);
	reader = initialize(&model); model.movement = 1;
	assert(collect(reader, &model, &result) == -ENOMEDIUM);
	require_off(&model, &result); bsc_reader_destroy(reader);
	reader = initialize(&model); model.rx_fault = 0x20;
	assert(collect(reader, &model, &result) == -EIO && !model.cursor);
	require_off(&model, &result); bsc_reader_destroy(reader);
	reader = initialize(&model); model.endless = 1;
	assert(collect(reader, &model, &result) == -EOVERFLOW);
	assert(result.discarded == 256 && !model.releases);
	require_off(&model, &result); bsc_reader_destroy(reader);
	reader = initialize(&model); model.bytes[0] = 3;
	assert(collect(reader, &model, &result) == 0 && result.atr[0] == 0x3f && result.atr_info.inverse);
	require_off(&model, &result); bsc_reader_destroy(reader);
	reader = initialize(&model); model.bytes[0] = 0x3f;
	assert(collect(reader, &model, &result) == 0 && result.atr_info.inverse);
	require_off(&model, &result); bsc_reader_destroy(reader);
	reader = initialize(&model); model.bytes[2] = 1; model.length = 3;
	assert(collect(reader, &model, &result) == -EILSEQ);
	require_off(&model, &result); bsc_reader_destroy(reader);
	reader = initialize(&model); model.length = 4;
	memcpy(model.bytes, (uint8_t[]){0x3b, 0x80, 1, 0}, 4);
	assert(collect(reader, &model, &result) == -EILSEQ);
	require_off(&model, &result); bsc_reader_destroy(reader);
	reader = initialize(&model); model.regs[0x3c] = 3; model.regs[0x19] = 0xf1;
	assert(collect(reader, &model, &result) == -EBUSY && !model.writes);
	assert(!result.card_owned); bsc_reader_destroy(reader);
	reader = initialize(&model); model.wrong_id = 1;
	assert(collect(reader, &model, &result) == -ENODEV && !result.card_owned);
	for (size_t i = 0; i < model.writes; ++i) assert(model.written[i][0] == 0x3c);
	bsc_reader_destroy(reader);
	reader = initialize(&model); model.bad_control_readback = 1;
	assert(collect(reader, &model, &result) == -EIO && !result.cleanup_verified);
	assert(model.regs[0x19] == 0); bsc_reader_destroy(reader);
	reader = initialize(&model); model.fail_off = 1;
	assert(collect(reader, &model, &result) == -EIO && result.primary_error == 0);
	assert(result.cleanup_error && !result.cleanup_verified && model.regs[0x19] != 0);
	bsc_reader_destroy(reader);
	reader = initialize(&model); model.clock_stuck = 1;
	assert(collect(reader, &model, &result) == -EIO && !result.card_owned);
	bsc_reader_destroy(reader);
	puts("PASS: deadline, delayed bytes, removal, RX faults, endless FIFO, invalid/inverse/extra ATR, busy reader, identity, readback and failed cleanup");

	reader = initialize(&model);
	struct bsc_presence presence;
	assert(bsc_presence_sample(reader, &presence) == -EAGAIN && !model.writes);
	model.regs[0x3c] = 3;
	assert(bsc_presence_sample(reader, &presence) == 0 && presence.present && !model.writes);
	bsc_reader_destroy(reader);
	puts("PASS: presence refuses inactive clock; reader create/destroy and samples never write registers");
	reader = initialize(&model); model.control_read_mask = 0x7f;
	assert(collect(reader, &model, &result) == 0 && result.cleanup_verified);
	assert(result.control_readback_mismatches == 4 && model.releases == 1);
	require_off(&model, &result); bsc_reader_destroy(reader);
	puts("PASS: observed write80/read00 regression model logs differences without inventing readback masks");
	reader = initialize(&model); model.recorded_readback = 1;
	const uint8_t live_atr[] = {0x3b,0xff,0x13,0,0,0x10,0,0x31,1,0xf1,0x56,0x40,
		0x11,0,0x19,0,0,0,0,0,0,0};
	memcpy(model.bytes, live_atr, sizeof(live_atr)); model.length = sizeof(live_atr);
	assert(collect(reader, &model, &result) == 0 && result.cleanup_verified);
	assert(result.control_readback_mismatches == 3 && result.atr_length == 22);
	require_off(&model, &result); bsc_reader_destroy(reader);
	puts("PASS: recorded80/00,c1/41,d1/d1,f1/71 observations and complete22-byte live ATR fixture");
	reader = initialize(&model); model.regs[0x19] = 0xf1;
	assert(bsc_power_off(reader, NULL, &result) == 0 && result.cleanup_verified);
	assert(!model.releases && model.regs[0x19] == 0 && model.regs[0x3c] == 3);
	for (size_t i = 0; i < model.writes; ++i)
		assert(model.written[i][0] == 0x3c ||
		       (model.written[i][0] == 0x19 && !(model.written[i][1] & 0x20)));
	bsc_reader_destroy(reader);
	puts("PASS: explicit off deactivates existing card; no UART/FIFO/timer/activation writes");
	return 0;
}
