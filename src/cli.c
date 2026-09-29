/* SPDX-License-Identifier: LGPL-2.1-or-later */
#define _POSIX_C_SOURCE 200809L
#include "bladesc_linux.h"
#include "frontend_trace.h"
#include <dirent.h>
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static volatile sig_atomic_t interrupted;
static void on_signal(int signal) { interrupted = signal; }
static int cancelled(void *unused) { (void)unused; return interrupted != 0; }

static void usage(FILE *out)
{
	fputs("Blade STC Plus smartcard\n"
	      "  bladesc adapters\n"
	      "  bladesc decode HEX_ATR\n"
	      "  bladesc info --device /dev/i2c-N\n"
	      "  bladesc presence --device /dev/i2c-N\n"
	      "  bladesc off --device /dev/i2c-N\n"
	      "  bladesc atr --device /dev/i2c-N [--timeout-ms 1..600000]\n"
	      "  bladesc select-probe --device /dev/i2c-N [--timeout-ms 1..600000]\n\n"
	      "  bladesc apdu --device /dev/i2c-N [--timeout-ms N]\n"
	      "      [--protocol t0|t1] [--ifsd N] [--get-response] [--correct-le]\n"
	      "      [--trace] HEX_APDU [HEX_APDU ...]\n\n"
	      "adapters/decode are offline. info queries adapter capabilities only.\n"
	      "presence reads active STC Plus status/contact registers (may clear a latch).\n"
	      "atr configures the reader, activates once, collects ATR, then powers off.\n"
	      "off performs cleanup only, including deactivation of an already-active card.\n"
	      "atr leaves the reader clock active at 03; no PPS or APDUs are sent.\n", out);
	fputs("select-probe resets once, selects artificial AID BLADESC over supported T=0,\n"
	      "reports SW1/SW2, then powers off. No follow-up or arbitrary APDUs.\n", out);
	fputs("apdu runs up to16 short/extended APDUs in one activation, then powers off.\n"
	      "T=0 follow-ups require flags; short case4 requires --get-response.\n"
	      "T=0 extended APDUs use ENVELOPE/GET RESPONSE mapping; card support is required.\n"
	      "--warm-reset pulses RST after ATR; --pps TA1 negotiates before commands.\n"
	      "--protocol t1 sends complete APDUs without T=0 mapping/follow-up flags.\n"
	      "--ifsd 1..254 negotiates the T=1 receive block size (default32).\n"
	      "Use @PATH for a hex APDU file (spaces/newlines allowed, at most262176 chars).\n", out);
}

static int adapters(void)
{
	DIR *dir = opendir("/sys/bus/i2c/devices");
	struct dirent *entry;
	if (!dir) { perror("I2C sysfs"); return 1; }
	while ((entry = readdir(dir))) {
		char path[512], name[256];
		FILE *file;
		if (strncmp(entry->d_name, "i2c-", 4)) continue;
		snprintf(path, sizeof(path), "/sys/bus/i2c/devices/%s/name", entry->d_name);
		file = fopen(path, "r");
		if (!file) continue;
		if (fgets(name, sizeof(name), file)) {
			name[strcspn(name, "\r\n")] = 0;
			printf("/dev/%s  %s\n", entry->d_name, name);
		}
		fclose(file);
	}
	closedir(dir);
	return 0;
}

static int hex_nibble(char c)
{
	if (c >= '0' && c <= '9') return c - '0';
	if (c >= 'a' && c <= 'f') return c - 'a' + 10;
	if (c >= 'A' && c <= 'F') return c - 'A' + 10;
	return -1;
}
static int parse_hex(const char *text, uint8_t *bytes, size_t capacity, size_t *length)
{
	int high = -1;
	*length = 0;
	for (; *text; ++text) {
		int digit;
		if (*text == ' ' || *text == ':' || *text == '\t' || *text == '\n' || *text == '\r') {
			if (high != -1) return 2;
			continue;
		}
		digit = hex_nibble(*text);
		if (digit < 0) return 2;
		if (high < 0) high = digit;
		else {
			if (*length == capacity) return 2;
			bytes[(*length)++] = (uint8_t)((high << 4) | digit);
			high = -1;
		}
	}
	if (high >= 0) return 2;
	return 0;
}
static int parse_apdu(const char *input, uint8_t *bytes, size_t *length)
{
	if (input[0] != '@') return parse_hex(input,bytes,BSC_APDU_MAX,length);
	FILE *file = fopen(input+1,"rb");
	if (!file) { perror(input+1); return 2; }
	const size_t limit = BSC_APDU_MAX*4U;
	char *text = malloc(limit+1);
	if (!text) { fclose(file); return 2; }
	size_t n = fread(text,1,limit,file);
	int rc = 2;
	if (!ferror(file) && fgetc(file) == EOF && !ferror(file) && !memchr(text,0,n)) {
		text[n] = 0;
		rc = parse_hex(text,bytes,BSC_APDU_MAX,length);
	}
	free(text); fclose(file);
	return rc;
}

static int decode(const char *text)
{
	uint8_t bytes[BSC_ATR_MAX];
	struct bsc_atr_info info;
	size_t length;
	int rc = parse_hex(text, bytes, sizeof(bytes), &length);
	if (rc) return rc;
	rc = bsc_atr_parse(bytes, length, &info);
	if (rc != 1) {
		fprintf(stderr, "ATR: %s\n", rc == 0 ? "incomplete" : strerror(-rc));
		return 1;
	}
	printf("ATR length=%zu convention=%s TD-mask=0x%04x TCK=%s historical=%u\n",
	       length, info.inverse ? "inverse (logical bytes)" : "direct", info.protocols,
	       info.has_tck ? "valid" : "not required", info.historical_length);
	return 0;
}

int main(int argc, char **argv)
{
	struct bsc_backend backend = {0};
	struct bsc_linux_info info;
	struct bsc_reader *reader = NULL;
	static struct bsc_trace_buffer trace_buffer;
	struct bsc_options options = {.cancelled = cancelled};
	struct sigaction action = {.sa_handler = on_signal};
	const char *device = NULL, *command;
	static uint8_t apdus[BSC_COMMAND_MAX][BSC_APDU_MAX];
	struct bsc_command commands[BSC_COMMAND_MAX];
	static struct bsc_response responses[BSC_COMMAND_MAX];
	size_t count = 0;
	unsigned int flags = 0;
	int warm = 0, pps = -1, ifsd = 0, protocol_seen = 0;
	int rc;

	setvbuf(stdout, NULL, _IOLBF, 0);
	if (argc == 2 && !strcmp(argv[1], "--help")) { usage(stdout); return 0; }
	if (argc == 2 && !strcmp(argv[1], "adapters")) return adapters();
	if (argc == 3 && !strcmp(argv[1], "decode")) {
		rc = decode(argv[2]);
		if (rc == 2) fprintf(stderr, "Invalid hex ATR: use whole bytes, at most33 bytes.\n");
		return rc;
	}
	if (argc < 4) { usage(stderr); return 2; }
	command = argv[1];
	if (strcmp(command, "info") && strcmp(command, "presence") && strcmp(command, "atr") && strcmp(command, "off") && strcmp(command, "select-probe") && strcmp(command, "apdu")) {
		usage(stderr); return 2;
	}
	for (int i = 2; i < argc; ++i) {
		if (!strcmp(argv[i], "--device") && i + 1 < argc && !device) device = argv[++i];
		else if (!strcmp(argv[i], "--trace") && !options.trace) {
			options.trace=bsc_trace_record; options.trace_context=&trace_buffer;
		} else if (!strcmp(argv[i], "--timeout-ms") && i + 1 < argc &&
			 (!strcmp(command, "atr") || !strcmp(command, "select-probe") || !strcmp(command, "apdu")) && !options.receive_timeout_ms) {
			char *end;
			unsigned long timeout;
			errno = 0;
			timeout = strtoul(argv[++i], &end, 10);
			if (errno || !*argv[i] || *end || timeout < 1 || timeout > 600000) return 2;
			options.receive_timeout_ms = (unsigned int)timeout;
		} else if (!strcmp(command,"apdu") && !strcmp(argv[i],"--protocol") && i+1 < argc && !protocol_seen) {
			const char *value=argv[++i]; protocol_seen=1;
			if (!strcmp(value,"t0")) options.protocol=0;
			else if (!strcmp(value,"t1")) options.protocol=1;
			else return 2;
		} else if (!strcmp(command,"apdu") && !strcmp(argv[i],"--ifsd") && i+1 < argc && !ifsd) {
			char *end; errno=0;
			unsigned long value=strtoul(argv[++i],&end,10);
			if (errno || !*argv[i] || *end || value < 1 || value > 254) return 2;
			ifsd=(int)value;
		} else if (!strcmp(command,"apdu") && !strcmp(argv[i],"--warm-reset")) warm = 1;
		else if (!strcmp(command,"apdu") && !strcmp(argv[i],"--pps") && i+1 < argc && pps < 0) {
			uint8_t value; size_t length;
			if (parse_hex(argv[++i],&value,1,&length) || length != 1) return 2;
			pps = value;
		} else if (!strcmp(command, "apdu") && !strcmp(argv[i], "--get-response")) flags |= BSC_GET_RESPONSE;
		else if (!strcmp(command, "apdu") && !strcmp(argv[i], "--correct-le")) flags |= BSC_CORRECT_LE;
		else if (!strcmp(command, "apdu") && argv[i][0] != '-' && count < BSC_COMMAND_MAX) {
			size_t length;
			if (parse_apdu(argv[i],apdus[count],&length) || length < 4) {
				fputs("Invalid APDU hex.\n", stderr); return 2;
			}
			commands[count] = (struct bsc_command){apdus[count], length, 0};
			++count;
		} else { usage(stderr); return 2; }
	}
	if (!device) { usage(stderr); return 2; }
	if (ifsd && options.protocol != 1) return 2;
	if (!strcmp(command, "apdu") && !count) { usage(stderr); return 2; }
	for (size_t i=0; i<count; ++i) {
		commands[i].flags = flags;
		size_t bound;
		if ((options.protocol == 1 ? bsc_response_bound_t1(&commands[i],&bound) : bsc_response_bound(&commands[i],&bound))) { fputs("Invalid/unsupported APDU framing.\n",stderr); return 2; }
	}
	sigemptyset(&action.sa_mask);
	if (sigaction(SIGINT, &action, NULL) || sigaction(SIGTERM, &action, NULL) ||
	    sigaction(SIGHUP, &action, NULL) || sigaction(SIGPIPE, &action, NULL) ||
	    sigaction(SIGQUIT, &action, NULL)) { perror("signals"); return 1; }
	rc = bsc_linux_open(&backend, device, &info);
	if (rc) { fprintf(stderr, "adapter: %s\n", strerror(-rc)); return 1; }
	printf("device=%s adapter=%s slave=0x20 functions=0x%lx reader_fast_poll=%d\n",
	       info.device, info.adapter, info.functions, info.reader_fast_poll);
	rc = bsc_reader_create(&reader, &backend);
	if (rc) goto out;
	if (!strcmp(command, "presence")) {
		struct bsc_presence presence;
		rc = bsc_presence_sample(reader, &presence);
		if (!rc) printf("present=%d moving=%d clock=%02x identity=%02x status=%02x io=%02x\n",
			       presence.present, presence.moving, presence.clock, presence.identity,
			       presence.status, presence.io);
	} else if (!strcmp(command, "atr") || !strcmp(command, "off") || !strcmp(command, "select-probe") || !strcmp(command, "apdu")) {
		struct bsc_result result;
		rc = !strcmp(command,"apdu") && (warm || pps >= 0 || ifsd) ? 0
			: !strcmp(command, "apdu") ? bsc_exchange(reader, &options, commands, count, responses, &result)
			: !strcmp(command, "select-probe") ? bsc_select_probe(reader, &options, &result)
			: !strcmp(command, "atr") ? bsc_collect_atr(reader, &options, &result)
			: bsc_power_off(reader, &options, &result);
		if (!strcmp(command,"apdu") && (warm || pps >= 0 || ifsd)) {
			rc = bsc_session_begin(reader,&options,&result);
			if (!rc && warm) rc = bsc_session_reset(reader,&options,&result);
			if (!rc && pps >= 0) rc = bsc_session_pps(reader,&options,(uint8_t)pps,&result);
			if (!rc && ifsd) rc = bsc_session_ifsd(reader,&options,(uint8_t)ifsd,&result);
			for (size_t i=0; !rc && i<count; ++i)
				rc = bsc_session_transmit(reader,&options,&commands[i],&responses[i],&result);
			int ended = bsc_session_end(reader,&options,&result);
			if (rc) result.primary_error = rc;
			else rc = ended;
		}
		printf("ATR (%zu bytes):", result.atr_length);
		for (size_t i = 0; i < result.atr_length; ++i) printf(" %02x", result.atr[i]);
		printf("\nprimary=%d cleanup=%d off_verified=%d clock_changed=%d polls=%u discarded=%u control_readback_mismatches=%u status=%02x io=%02x\n",
		       result.primary_error, result.cleanup_error, result.cleanup_verified,
		       result.reader_clock_changed, result.polls, result.discarded,
		       result.control_readback_mismatches, result.last_status, result.last_io);
		if (!rc && !strcmp(command, "atr")) printf("framing=valid TD-mask=0x%04x TCK=%s\n", result.atr_info.protocols,
			       result.atr_info.has_tck ? "valid" : "not required");
		if (!strcmp(command, "select-probe") || !strcmp(command, "apdu")) printf("confirmed_tx_bytes=%u procedure_bytes=%u status_valid=%d SW1=%02x SW2=%02x\n",
			result.tx_bytes, result.procedure_bytes, result.status_valid, result.sw1, result.sw2);
		if ((!strcmp(command, "select-probe") || !strcmp(command, "apdu")) && !result.protocol) printf("specific_mode=%d TA1=%02x TA2=%02x ETU=%u CGT=%u CWT=%u timers_changed=%d timers_restored=%d\n",
			result.t0.specific_mode, result.t0.ta1, result.t0.ta2, result.t0.etu,
			result.t0.cgt, result.t0.cwt, result.timers_changed, result.timers_restored);
		if (!strcmp(command,"apdu") && result.protocol == 1)
			printf("protocol=T1 ETU=%u CGT=%u CWT=%u BWT=%u IFSC=%u EDC=%s blocks=%u retries=%u resyncs=%u WTX=%u uart_restored=%d\n",
				result.t1.etu,result.t1.cgt,result.t1.cwt,result.t1.bwt,result.t1.ifsc,
				result.t1.crc ? "CRC" : "LRC",result.t1_blocks,result.t1_retries,result.t1_resyncs,result.t1_wtx,result.uart_restored);
		if (!strcmp(command, "apdu")) {
			printf("commands_completed=%zu requested=%zu\n", result.commands_completed, count);
			for (size_t i = 0; i < count; ++i) {
				struct bsc_response *response = &responses[i];
				printf("response[%zu] data(%zu):", i, response->length);
				for (size_t j = 0; j < response->length; ++j) printf(" %02x", response->bytes[j]);
				printf("\nstatus_valid=%d SW1=%02x SW2=%02x error=%d tx_bytes=%u procedure_bytes=%u followups=%u\n",
					response->status_valid, response->sw1, response->sw2, response->error,
					response->tx_bytes, response->procedure_bytes, response->followups);
			}
		}
	}
out:
	if (rc) fprintf(stderr, "%s: %s (%d)\n", command, strerror(-rc), rc);
	bsc_reader_destroy(reader);
	bsc_linux_close(&backend);
	bsc_trace_flush(&trace_buffer,stderr);
	return rc ? 1 : 0;
}
