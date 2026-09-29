/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "card_model.h"

int main(void)
{
	struct model m;
	struct bsc_result result;
	struct bsc_response responses[BSC_COMMAND_MAX];
	struct bsc_reader *reader;
	/* Case1 -> case2: one reset, application error does not abort explicit batch. */
	const uint8_t case1[] = {0,0x84,0,0};
	const uint8_t case2[] = {0,0xb0,0,0,4};
	struct bsc_command batch[] = {{case1,4,0},{case2,5,0}};
	reader = create(&m);
	add(&m, (uint8_t[]){0,0x84,0,0,0},0,0,0x6d,0);
	add(&m, case2,0,4,0x90,0)->nulls = 2;
	assert(exchange(reader,&m,batch,2,responses,&result) == 0);
	assert(result.commands_completed == 2 && m.releases == 1 && m.wire_index == 2);
	assert(responses[0].sw1 == 0x6d && responses[0].status_valid && !responses[0].length);
	assert(responses[1].sw1 == 0x90 && responses[1].length == 4);
	assert(!memcmp(responses[1].bytes, (uint8_t[]){0,1,2,3},4));
	int operations = m.operations, normal_end = m.normal_end;
	off(&m,&result); bsc_reader_destroy(reader);
	for (int i = 1; i <= operations; ++i) {
		reader = create(&m); m.fail_at = i;
		add(&m,(uint8_t[]){0,0x84,0,0,0},0,0,0x6d,0);
		add(&m,case2,0,4,0x90,0)->nulls = 2;
		assert(exchange(reader,&m,batch,2,responses,&result) != 0);
		off(&m,&result); bsc_reader_destroy(reader);
	}
	for (int i = 1; i <= normal_end; ++i) {
		reader = create(&m); m.cancel_at = i;
		add(&m,(uint8_t[]){0,0x84,0,0,0},0,0,0x6d,0);
		add(&m,case2,0,4,0x90,0)->nulls = 2;
		assert(exchange(reader,&m,batch,2,responses,&result) == -ECANCELED);
		off(&m,&result); bsc_reader_destroy(reader);
	}
	printf("PASS: same-activation batch, case1/2, data, NULLs, application status, %d faults and %d cancellations\n",operations,normal_end);
	/* Le00=256, including payload bytes that look like procedure/status. */
	const uint8_t le256[] = {0,0xb0,0,0,0};
	struct bsc_command command = {le256,5,0};
	for (int single = 0; single <= 1; ++single) {
		reader = create(&m); add(&m,le256,0,256,0x90,0)->single = single;
		assert(exchange(reader,&m,&command,1,responses,&result) == 0);
		assert(responses[0].length == 256 && responses[0].bytes[255] == 255);
		assert(responses[0].bytes[0x60] == 0x60 && responses[0].bytes[0x90] == 0x90);
		assert(responses[0].procedure_bytes == (single ? 257U : 2U));
		off(&m,&result); bsc_reader_destroy(reader);
	}
	/* Maximum case3:255 bytes. Maximum case4:255 outbound,256 inbound. */
	uint8_t large[261] = {0,0xda,0,0,255};
	for (size_t i = 0; i < 255; ++i) large[5+i] = (uint8_t)i;
	command = (struct bsc_command){large,260,0};
	reader = create(&m); add(&m,large,255,0,0x90,0);
	assert(exchange(reader,&m,&command,1,responses,&result) == 0 && responses[0].tx_bytes == 260);
	off(&m,&result); bsc_reader_destroy(reader);
	command.length = 261; command.flags = BSC_GET_RESPONSE;
	reader = create(&m); add(&m,large,255,0,0x90,0);
	add(&m,(uint8_t[]){0,0xc0,0,0,0},0,256,0x90,0);
	assert(exchange(reader,&m,&command,1,responses,&result) == 0);
	assert(responses[0].length == 256 && responses[0].tx_bytes == 265 && responses[0].followups == 1);
	off(&m,&result); bsc_reader_destroy(reader);
	puts("PASS: Le00=256, bulk/single receive ACK, procedure-looking payload, max case3/4, case4 9000 GET RESPONSE");
	/* Case4 61xx then another61xx: append data, clamp by original Le. */
	const uint8_t case4[] = {0,0xda,0,0,1,0,6};
	command = (struct bsc_command){case4,sizeof(case4),BSC_GET_RESPONSE};
	reader = create(&m); add(&m,case4,1,0,0x61,2);
	add(&m,(uint8_t[]){0,0xc0,0,0,2},0,2,0x61,9);
	add(&m,(uint8_t[]){0,0xc0,0,0,4},0,4,0x90,0);
	assert(exchange(reader,&m,&command,1,responses,&result) == 0);
	assert(responses[0].length == 6 && responses[0].followups == 2);
	assert(!memcmp(responses[0].bytes,(uint8_t[]){0,1,0,1,2,3},6));
	off(&m,&result); bsc_reader_destroy(reader);
	/* Early terminal status before command data is sent must not fetch data. */
	reader = create(&m); add(&m,case4,0,0,0x90,0);
	assert(exchange(reader,&m,&command,1,responses,&result) == 0 && !responses[0].followups);
	assert(responses[0].tx_bytes == 5 && !responses[0].length);
	off(&m,&result); bsc_reader_destroy(reader);
	/* A6c response gets one explicitly requested retry, never a write replay. */
	command = (struct bsc_command){case2,5,BSC_CORRECT_LE};
	reader = create(&m); add(&m,case2,0,0,0x6c,0);
	add(&m,(uint8_t[]){0,0xb0,0,0,0},0,256,0x90,0);
	assert(exchange(reader,&m,&command,1,responses,&result) == 0 && responses[0].length == 256);
	assert(responses[0].followups == 1);
	off(&m,&result); bsc_reader_destroy(reader);
	reader = create(&m); add(&m,case2,0,0,0x6c,2);
	add(&m,(uint8_t[]){0,0xb0,0,0,2},0,0,0x6c,3);
	assert(exchange(reader,&m,&command,1,responses,&result) == 0 && responses[0].sw1 == 0x6c);
	assert(responses[0].followups == 1 && m.wire_index == 2);
	off(&m,&result); bsc_reader_destroy(reader);
	command.flags = 0;
	reader = create(&m); add(&m,case2,0,0,0x61,4);
	assert(exchange(reader,&m,&command,1,responses,&result) == 0 && !responses[0].followups);
	off(&m,&result); bsc_reader_destroy(reader);
	puts("PASS: bounded61 chaining, Le clamp, explicit6c00 correction, one retry limit, follow-ups disabled by default");
	/* Follow-up bound against a card that loops61 without producing data. */
	command.flags = BSC_GET_RESPONSE;
	reader = create(&m); add(&m,case2,0,0,0x61,1);
	for (int i=0;i<8;++i) add(&m,(uint8_t[]){0,0xc0,0,0,1},0,0,0x61,1);
	assert(exchange(reader,&m,&command,1,responses,&result) == -EOVERFLOW && responses[0].followups == 8);
	off(&m,&result); bsc_reader_destroy(reader);
	reader = create(&m); m.suppress_response = 1; add(&m,case2,0,4,0x90,0);
	assert(exchange(reader,&m,&command,1,responses,&result) == -ETIMEDOUT && !responses[0].status_valid);
	off(&m,&result); bsc_reader_destroy(reader);
	/* Bad later command prevents the entire batch from activating. */
	const uint8_t invalid[][7] = {{0,0xb0,0},{0,0xb0,0,0,0,0},{0,0xda,0,0,2,0},{0,0x60,0,0}};
	const size_t lengths[] = {3,6,6,4};
	for (size_t i=0;i<4;++i) {
		reader = create(&m); batch[1] = (struct bsc_command){invalid[i],lengths[i],0};
		assert(exchange(reader,&m,batch,2,responses,&result) != 0 && !m.operations);
		bsc_reader_destroy(reader);
	}
	reader = create(&m); command = (struct bsc_command){case4,sizeof(case4),0};
	assert(exchange(reader,&m,&command,1,responses,&result) == -EOPNOTSUPP && !m.operations);
	assert(bsc_exchange(reader,NULL,&command,17,responses,&result) == -EINVAL && !m.operations);
	bsc_reader_destroy(reader);
	puts("PASS: follow-up cap, receive deadline/cleanup, full-batch validation before I/O, extended/ambiguous/malformed APDU rejection");
	return 0;
}
