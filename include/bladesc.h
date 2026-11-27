/* SPDX-License-Identifier: LGPL-2.1-or-later */
#ifndef BLADESC_H
#define BLADESC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSC_ATR_MAX 33
#define BSC_ADDRESS 0x20
#define BSC_APDU_MAX 65544
#define BSC_RESPONSE_MAX 65536
#define BSC_COMMAND_MAX 16
#define BSC_GET_RESPONSE 1U
#define BSC_CORRECT_LE 2U
#define BSC_PROTOCOL_T0 0U
#define BSC_PROTOCOL_T1 1U
#define BSC_PROTOCOL_AUTO 2U

/* Backend operations return 0 or negative errno, except now_ms (time or
 * negative errno). No automatic retries. The context outlives the reader. */
struct bsc_backend {
	void *context;
	int (*read)(void *context, uint8_t reg, uint8_t *value);
	int (*write)(void *context, uint8_t reg, uint8_t value);
	int (*sleep_ms)(void *context, unsigned int milliseconds);
	int64_t (*now_ms)(void *context);
};

struct bsc_atr_info {
	uint16_t protocols; /* TD nibbles; T=15 is included, not transport support. */
	uint8_t historical_offset, historical_length;
	int inverse, has_tck;
};

/* Parse a logical ATR prefix: 0=incomplete, 1=complete, negative errno=invalid.
 * Inverse bytes must already be logical; hardware TS learning does that. */
int bsc_atr_parse(const uint8_t *bytes, size_t length,
		  struct bsc_atr_info *info);

struct bsc_t0_parameters {
	uint8_t ta1, ta2, offered_ta1, wi, extra_guard, default_protocol;
	int global_t15;
	int specific_mode;
	uint16_t etu, cgt;
	uint32_t cwt;
};
/* Parse T=0 parameters from a logical ATR, including inverse and mixed TDs.
 *Negotiable mode starts at372/1; offered_ta1 records capability for PPS.
 *Specific mode uses explicit Fi/Di. Reserved/implicit vendor parameters and
 *STC ETUs below32 are unsupported. CGT rounds conservatively; CWT uses
 *indicated Fi*960*WI (ISO10.2), independent of negotiated D. */
int bsc_t0_parameters(const uint8_t *atr, size_t length,
		      struct bsc_t0_parameters *parameters);

struct bsc_t1_parameters {
	uint8_t ta1, ta2, offered_ta1, extra_guard, default_protocol;
	uint8_t ifsc, cwi, bwi, crc;
	int specific_mode, global_t15;
	uint16_t etu, cgt;
	uint32_t cwt, bwt;
};
int bsc_t1_parameters(const uint8_t *atr, size_t length,
		      struct bsc_t1_parameters *parameters);

struct bsc_reader;
typedef void (*bsc_trace_fn)(void *context, const char *phase, int64_t time_ms,
			     char operation, uint8_t reg, uint8_t value, int error);
struct bsc_options {
	/* 1..600000; zero selects 5000. A validated T=1 S(WTX) extends the
	 * current APDU deadline by its BWT credit, capped at max(this, 60000ms). */
	unsigned int receive_timeout_ms;
	int (*cancelled)(void *context); /* Optional; cleanup bypasses this gate. */
	void *cancel_context;
	bsc_trace_fn trace;
	void *trace_context;
	/* Initial protocol only. Zero preserves the T=0 default. AUTO prefers
	 *T=0 when supported, otherwise T=1. Later selection uses set_protocol. */
	unsigned int protocol;
};
struct bsc_presence {
	uint8_t clock, identity, status, io;
	int present, moving;
};
struct bsc_result {
	int primary_error, cleanup_error;
	uint8_t atr[BSC_ATR_MAX];
	size_t atr_length;
	struct bsc_atr_info atr_info;
	unsigned int polls, discarded, control_readback_mismatches;
	uint8_t last_status, last_io;
	int reader_clock_changed, card_owned, cleanup_verified;
	/* APDU operations: confirmed FIFO writes (failed writes are ambiguous),
	 * procedure bytes excluding SW2, and terminal status without interpretation. */
	unsigned int tx_bytes, procedure_bytes;
	uint8_t sw1, sw2;
	int status_valid;
	struct bsc_t0_parameters t0;
	int timers_changed, timers_restored;
	size_t commands_completed;
	unsigned int protocol;
	struct bsc_t1_parameters t1;
	unsigned int t1_blocks, t1_retries, t1_resyncs, t1_wtx;
	int uart_changed, uart_restored;
};

struct bsc_command {
	const uint8_t *bytes;
	size_t length;
	/* Optional short-APDU mapping: case4 requires GET_RESPONSE; CORRECT_LE
	 *permits one6c retry per read TPDU. Extended APDUs always perform ISO
	 *mapping, including ENVELOPE for Lc>255 and bounded read follow-ups. */
	unsigned int flags;
};
struct bsc_response {
	uint8_t bytes[BSC_RESPONSE_MAX]; /* Data only; status is separate. */
	size_t length;
	uint8_t sw1, sw2;
	int status_valid, error;
	unsigned int tx_bytes, procedure_bytes, followups;
};

/* Owns only its mutex/state; does not own backend context. No bus calls.
 * Use one reader per backend context. Reader calls serialize whole sessions;
 * do not reenter reader calls from trace/cancel callbacks. Destroy/close only
 * after all calls finish. Linux additionally serializes each two-call read. */
int bsc_reader_create(struct bsc_reader **reader, const struct bsc_backend *bus);
void bsc_reader_destroy(struct bsc_reader *reader);
/* One status/contact sample. Requires already-active clock3 and Plus id40.
 * Status reads can acknowledge a movement latch. Does not start the clock. */
int bsc_presence_sample(struct bsc_reader *reader, struct bsc_presence *presence);
/* One Solaris10-derived activation, bounded ATR, mandatory best-effort off.
 * The receive deadline covers all bytes; overall deadline adds 2000ms for
 * initialization. Deadlines apply between backend calls, not inside ioctls.
 * Returns primary_error, or cleanup_error when primary_error is zero. */
int bsc_collect_atr(struct bsc_reader *reader, const struct bsc_options *options,
		    struct bsc_result *result);

/* One reset/ATR then fixed case3 SELECT of artificial AID "BLADESC"
 *(00 a4 04 00 07 42 4c 41 44 45 53 43), then mandatory off. No application
 *follow-up. T=0 selection PPS is sent only if the ATR's default is different.
 *Initial ETU/CGT snapshot must match measured372/12. Changed timers are
 *restored/read back after off. Zero means transport/cleanup succeeded,
 *not that the card accepted SELECT. */
int bsc_select_probe(struct bsc_reader *reader, const struct bsc_options *options,
		     struct bsc_result *result);

/* One reset/ATR/parameters,1..16 explicit APDUs, then mandatory off and
 *timer restoration. Validate the entire batch before bus access. Short
 *case4 requires GET_RESPONSE; extended cases2/3/4 always use ISO12.2 mapping.
 *Lc>255 requires a card implementing interindustry ENVELOPE. Short Le00=256;
 *extended Le0000=65536. Limits:512 procedures/TPDU,1024/262144 per short/
 *extended command;8/1024 follow-ups respectively, plus one finite deadline.
 *No legacy VPP ACK variants. Application status does not abort a batch;
 *transport failure does. Responses after a failed command remain zeroed.
 *T=1 (options.protocol=1) transmits complete APDUs unchanged; nonzero mapping
 *flags are rejected. No GET RESPONSE or6c retries, and no replay after
 *resynchronization.
 *Zero means status pairs and successful cleanup. Response structs now contain
 *65536 data bytes: rebuild callers, and use heap storage for small stacks. */
int bsc_exchange(struct bsc_reader *reader, const struct bsc_options *options,
		 const struct bsc_command *commands, size_t count,
		 struct bsc_response *responses, struct bsc_result *result);

/* Reader initialization for presence polling, as Solaris stc_powerup at attach:
 * start/verify the clock and identity, then apply the STC Plus reader setup.
 * Contact sense depends on it: a powered-on reader reports no card until then.
 * Requires the card off (control00, else EBUSY): call bsc_reader_recover first
 * after a possible crash. No card activation or control writes. Reject while
 * a session/cleanup is pending. */
int bsc_reader_prepare(struct bsc_reader *reader, const struct bsc_options *options,
		       struct bsc_result *result);
/* Persistent session: begin resets once, collects ATR and sets protocol parameters.
 *Mixed-protocol default selection is deferred to explicit PPS/first transmit.
 * Transmit operates without reset; each command gets its own deadline. Invalid
 * input leaves the session intact; transport/removal/cancellation fails closed.
 * End is idempotent and attempts off/timer restoration, even after failure;
 * its return reports cleanup only. Diagnostics retain session counters; reset starts a new command epoch.
 * Call end explicitly to observe cleanup errors; destroy attempts end as fallback.
 * Options/results are borrowed only during each call. No callbacks are retained.
 * Caller owns session lifetime; no idle timer or cleanup after process death.
 * One owner must coordinate calls; the mutex serializes operations, not clients.
 * ATR/batch/off/prepare return EBUSY while live or cleanup is pending. Presence
 * polling is permitted; observed movement/removal/error closes the live session. */
int bsc_session_begin(struct bsc_reader *reader, const struct bsc_options *options,
		      struct bsc_result *result);
int bsc_session_transmit(struct bsc_reader *reader, const struct bsc_options *options,
			 const struct bsc_command *command, struct bsc_response *response,
			 struct bsc_result *result);
int bsc_session_end(struct bsc_reader *reader, const struct bsc_options *options,
		    struct bsc_result *result);
/* The fastest T=1 Fi/Di byte this reader sustains for the card's offer
 *(ETU>=94, CWT>=1ms); 0x11 when only the default speed qualifies. */
uint8_t bsc_t1_fast_ta1(const struct bsc_t1_parameters *offered);
/* PPS is allowed once after ATR and before any command, in negotiable mode.
 * ta1 is the requested Fi/Di byte for the selected protocol; a valid response
 * without PPS1 keeps372/1.
 * Invalid requests do no I/O; exchange failures deactivate the card. */
int bsc_session_pps(struct bsc_reader *reader, const struct bsc_options *options,
		    uint8_t ta1, struct bsc_result *result);
/* Select an offered protocol once before any APDU. Switching negotiable
 *cards performs PPS; specific-mode cards cannot switch. ta1=0 keeps default
 *speed and omits PPS1, otherwise requests the explicit Fi/Di byte. */
int bsc_session_set_protocol(struct bsc_reader *, const struct bsc_options *,
			     unsigned int protocol, uint8_t ta1, struct bsc_result *);
/* Host receive block size, 1..254 (default32). T=1 only; an S(IFS)
 *exchange, not a card reset. Failures deactivate. */
int bsc_session_ifsd(struct bsc_reader *, const struct bsc_options *,
		      uint8_t ifsd, struct bsc_result *);
/* Power-preserving RST pulse, reader ATR timing, new ATR/protocol parameters.
 * Invalid options leave the session intact; transport failure fails closed. */
int bsc_session_reset(struct bsc_reader *reader, const struct bsc_options *options,
		      struct bsc_result *result);
/* Validate APDU framing and compute worst-case response data capacity.
 * Used by frontends before hardware access; short6c correction can need256. */
int bsc_response_bound(const struct bsc_command *command, size_t *capacity);
/* T=1 carries the complete APDU unchanged, including short case4 and
 *extended lengths. Mapping flags are rejected: status bytes remain raw. */
int bsc_response_bound_t1(const struct bsc_command *, size_t *capacity);

/* Explicit cleanup-only operation; validates/starts Plus clock, then asserts
 * reset and zeros control, including an already-active card. No activation,
 * FIFO, UART, PPS or APDU traffic. options timeout is ignored (2000ms setup). */
int bsc_power_off(struct bsc_reader *reader, const struct bsc_options *options,
		  struct bsc_result *result);
/* Exclusive-owner restart recovery: deactivate a stale card and restore the
 * measured ATR timer packet/UART07. No activation or APDU. Call only after
 * acquiring exclusive transport ownership; the pre-crash snapshot is lost. */
int bsc_reader_recover(struct bsc_reader *, const struct bsc_options *, struct bsc_result *);

#ifdef __cplusplus
}
#endif
#endif
