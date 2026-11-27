/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* PC/SC IFD3 frontend. One named ALI1535 adapter and one contact slot (T=0/T=1). */
#include "bladesc.h"
#include "bladesc_linux.h"
#include "frontend_trace.h"
#include <ifdhandler.h>
#include <reader.h>
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
static struct bsc_backend bus;
static struct bsc_reader *reader;
static struct bsc_result state;
static DWORD slot;
static int powered;
/* The card is still inserted but a failed exchange powered it off. Report
 * that as a communication error, never as IFD_ICC_NOT_PRESENT: pcscd marks
 * the reader SCARD_ABSENT on a transmit that returns it (winscard.c,
 * SCardTransmit) and only an absent-to-present change seen by its event
 * thread clears that, which a card that never left never produces. */
static int dropped;
static struct bsc_options options;
static struct bsc_linux_info linux_info;

/* A card that failed at the faster T=1 speed: its next session stays at
 *the default speed. One entry is enough for a one-slot reader. */
static uint8_t slow_atr[BSC_ATR_MAX];
static size_t slow_atr_length;

static void remember_slow_card(void)
{
	if (state.atr_length > sizeof(slow_atr)) return;
	memcpy(slow_atr, state.atr, state.atr_length);
	slow_atr_length = state.atr_length;
}
/* The Fi/Di byte to negotiate for T=1 when pcscd asks for no particular
 *speed (as it does), like libccid: the fastest this reader sustains, unless
 *BLADESC_T1_DEFAULT_SPEED=1 or this card already failed at it. 0 = none. */
static uint8_t t1_wanted_ta1(void)
{
	const char *opt = getenv("BLADESC_T1_DEFAULT_SPEED");
	if (opt && !strcmp(opt, "1")) return 0;
	if (slow_atr_length && state.atr_length == slow_atr_length &&
	    !memcmp(state.atr, slow_atr, slow_atr_length)) return 0;
	uint8_t fast = bsc_t1_fast_ta1(&state.t1);
	return fast == 0x11 ? 0 : fast;
}
static int supported_profile(void)
{
	if (state.atr_info.inverse) return 0;
	if (!state.protocol) return (state.t0.etu==372 || state.t0.etu==94) && state.t0.wi==10;
	struct sched_param schedule;
	return linux_info.reader_fast_poll && sched_getscheduler(0)==SCHED_RR &&
		!sched_getparam(0,&schedule) && schedule.sched_priority>=5 &&
		(state.t1.ta1==0x11 || state.t1.ta1==bsc_t1_fast_ta1(&state.t1)) &&
		!state.t1.crc && state.t1.cwi>=5 && state.t1.bwi==4;
}
static struct bsc_trace_buffer trace_buffer;

static RESPONSECODE error_code(int rc)
{
	if (!rc) return IFD_SUCCESS;
	if (rc == -ENOMEDIUM || rc == -ENOTCONN) return IFD_ICC_NOT_PRESENT;
	if (rc == -ENODEV || rc == -ENOENT) return IFD_NO_SUCH_DEVICE;
	if (rc == -ETIMEDOUT) return IFD_RESPONSE_TIMEOUT;
	if (rc == -EPROTONOSUPPORT || rc == -EOPNOTSUPP) return IFD_NOT_SUPPORTED;
	return IFD_COMMUNICATION_ERROR;
}
static int valid(DWORD lun) { return reader && lun == slot; }
static int close_reader(void)
{
	int rc = bsc_session_end(reader, &options, &state);
	powered = 0; dropped = 0;
	/* Destroy retries pending cleanup once; release resources and preserve
	 *the first failure even when a physical shutdown cannot be verified. */
	bsc_reader_destroy(reader); reader = NULL;
	bsc_linux_close(&bus); memset(&state, 0, sizeof(state));
	return rc;
}
/* pcscd's SIGTERM path exits directly. A normal process exit or dlclose must
 *also shut down a powered session, even without an explicit IFD close call.
 *SIGKILL, crashes and a stuck backend cannot be repaired by this callback. */
static void close_on_exit(void) __attribute__((destructor));
static void close_on_exit(void)
{
	pthread_mutex_lock(&mutex);
	if (reader) (void)close_reader();
	bsc_trace_flush(&trace_buffer,stderr);
	pthread_mutex_unlock(&mutex);
}

RESPONSECODE IFDHCreateChannelByName(DWORD lun, LPSTR device)
{
	int rc;
	pthread_mutex_lock(&mutex);
	if (reader || (lun & 0xffff) || !device) rc = -EINVAL;
	else {
		options = (struct bsc_options){.protocol=BSC_PROTOCOL_AUTO};
		const char *tracing = getenv("BLADESC_TRACE");
		if (tracing && !strcmp(tracing,"1")) {
			options.trace=bsc_trace_record; options.trace_context=&trace_buffer;
		}
		rc = bsc_linux_open(&bus, device, &linux_info);
		if (!rc) rc = bsc_reader_create(&reader, &bus);
		/* bsc_linux_open owns the adapter flock. Recover stale power/timing
		 *left by a previous process, then initialize the reader with the card
		 *verified off. Without that setup a powered-on reader reports no card,
		 *so pcscd would never power up a card inserted before it started. */
		if (!rc) rc = bsc_reader_recover(reader, &options, &state);
		if (!rc) rc = bsc_reader_prepare(reader, &options, &state);
		if (rc) {
			bsc_reader_destroy(reader); reader = NULL;
			bsc_linux_close(&bus);
		} else { slot = lun; powered = 0; }
	}
	bsc_trace_flush(&trace_buffer,stderr);
	pthread_mutex_unlock(&mutex);
	return error_code(rc);
}
RESPONSECODE IFDHCreateChannel(DWORD lun, DWORD channel)
{
	(void)lun; (void)channel;
	return IFD_NOT_SUPPORTED; /* Named-device configuration is required. */
}
RESPONSECODE IFDHCloseChannel(DWORD lun)
{
	RESPONSECODE code = IFD_NO_SUCH_DEVICE;
	pthread_mutex_lock(&mutex);
	if (valid(lun)) {
		code = error_code(close_reader());
	}
	bsc_trace_flush(&trace_buffer,stderr);
	pthread_mutex_unlock(&mutex);
	return code;
}
RESPONSECODE IFDHGetCapabilities(DWORD lun, DWORD tag, PDWORD length, PUCHAR value)
{
	RESPONSECODE code = IFD_NO_SUCH_DEVICE;
	const void *data = NULL;
	size_t size = 0;
	uint8_t byte = 0;
	DWORD number = 0;
	pthread_mutex_lock(&mutex);
	if (!length) code = IFD_ERROR_TAG;
	else if (valid(lun)) {
		switch (tag) {
		case TAG_IFD_ATR: case SCARD_ATTR_ATR_STRING:
			data = state.atr; size = powered ? state.atr_length : 0; break;
		case TAG_IFD_SLOTS_NUMBER: case TAG_IFD_SIMULTANEOUS_ACCESS:
		case TAG_IFD_THREAD_SAFE: byte = 1; data = &byte; size = 1; break;
		case TAG_IFD_SLOT_THREAD_SAFE: data = &byte; size = 1; break;
		case SCARD_ATTR_VENDOR_NAME: data = "SCM Microsystems"; size = sizeof("SCM Microsystems"); break;
		case SCARD_ATTR_VENDOR_IFD_TYPE: data = "Blade STC Plus"; size = sizeof("Blade STC Plus"); break;
		case SCARD_ATTR_ASYNC_PROTOCOL_TYPES: number = SCARD_PROTOCOL_T0 | SCARD_PROTOCOL_T1; data = &number; size = sizeof(number); break;
		case SCARD_ATTR_MAXINPUT: number = BSC_APDU_MAX; data = &number; size = sizeof(number); break;
		default: break;
		}
		if (!data) { *length = 0; code = IFD_ERROR_TAG; }
		else if (*length < size || (size && !value)) {
			*length = (DWORD)size; code = IFD_ERROR_INSUFFICIENT_BUFFER;
		} else {
			if (size) memcpy(value, data, size);
			*length = (DWORD)size; code = IFD_SUCCESS;
		}
	}
	bsc_trace_flush(&trace_buffer,stderr);
	pthread_mutex_unlock(&mutex);
	return code;
}
RESPONSECODE IFDHSetCapabilities(DWORD lun, DWORD tag, DWORD length, PUCHAR value)
{
	(void)lun; (void)tag; (void)length; (void)value;
	return IFD_ERROR_SET_FAILURE;
}
RESPONSECODE IFDHSetProtocolParameters(DWORD lun, DWORD protocol, UCHAR flags,
				     UCHAR pts1, UCHAR pts2, UCHAR pts3)
{
	RESPONSECODE code;
	(void)pts2; (void)pts3;
	pthread_mutex_lock(&mutex);
	if (!valid(lun)) code = IFD_NO_SUCH_DEVICE;
	else if (!powered) code = dropped ? IFD_COMMUNICATION_ERROR : IFD_ICC_NOT_PRESENT;
	else if (protocol != SCARD_PROTOCOL_T0 && protocol != SCARD_PROTOCOL_T1) code = IFD_PROTOCOL_NOT_SUPPORTED;
	else if (!(state.atr_info.protocols & protocol)) code = IFD_PROTOCOL_NOT_SUPPORTED;
	else if (flags & ~IFD_NEGOTIATE_PTS1) code = IFD_ERROR_PTS_FAILURE;
	else if (protocol==SCARD_PROTOCOL_T1 && flags && pts1!=0x11 &&
		 pts1!=bsc_t1_fast_ta1(&state.t1)) code = IFD_ERROR_PTS_FAILURE;
	else {
		const unsigned int t1 = protocol == SCARD_PROTOCOL_T1;
		const uint8_t ta1 = flags ? pts1 : t1 ? t1_wanted_ta1() : 0;
		int rc = bsc_session_set_protocol(reader,&options,t1,ta1,&state);
		if (rc && t1 && !flags && ta1) {
			/* Our own speed choice failed and deactivated the card:
			 *remember it, power up again and stay at the default speed. */
			remember_slow_card();
			rc = bsc_session_begin(reader,&options,&state);
			if (!rc) rc = bsc_session_set_protocol(reader,&options,1,0,&state);
		}
		code = rc ? IFD_ERROR_PTS_FAILURE : IFD_SUCCESS;
		if (!rc && !supported_profile()) {
			(void)bsc_session_end(reader,&options,&state); powered=0;
			code=IFD_PROTOCOL_NOT_SUPPORTED;
		}
		if (rc && (state.cleanup_verified || state.cleanup_error)) {
			powered = 0; dropped = rc != -ENOMEDIUM && rc != -ENOTCONN;
		}
	}
	bsc_trace_flush(&trace_buffer,stderr);
	pthread_mutex_unlock(&mutex);
	return code;
}
RESPONSECODE IFDHPowerICC(DWORD lun, DWORD action, PUCHAR atr, PDWORD length)
{
	RESPONSECODE code = IFD_NO_SUCH_DEVICE;
	pthread_mutex_lock(&mutex);
	if (!length) code = IFD_ERROR_POWER_ACTION;
	else {
		DWORD capacity = *length;
		*length = 0;
		if (valid(lun)) {
			if (action == IFD_POWER_DOWN) {
				code = error_code(bsc_session_end(reader,&options,&state));
				powered = 0; dropped = 0;
				if (atr && capacity) memset(atr,0,capacity < BSC_ATR_MAX ? capacity : BSC_ATR_MAX);
			} else if (action != IFD_POWER_UP && action != IFD_RESET) code = IFD_NOT_SUPPORTED;
			else if (!atr || capacity < BSC_ATR_MAX) code = IFD_ERROR_INSUFFICIENT_BUFFER;
			else {
				int rc = powered ? (action == IFD_RESET ? bsc_session_reset(reader,&options,&state) : 0)
					: bsc_session_begin(reader,&options,&state);
				if (rc) { code = error_code(rc); powered = 0; }
				else {
					powered = 1; dropped = 0; memcpy(atr,state.atr,state.atr_length);
					*length = (DWORD)state.atr_length; code = IFD_SUCCESS;
					if (!supported_profile()) {
						(void)bsc_session_end(reader,&options,&state); powered=0;
						*length=0; code=IFD_PROTOCOL_NOT_SUPPORTED;
					}
				}
			}
		}
	}
	bsc_trace_flush(&trace_buffer,stderr);
	pthread_mutex_unlock(&mutex);
	return code;
}
RESPONSECODE IFDHTransmitToICC(DWORD lun, SCARD_IO_HEADER pci, PUCHAR tx,
			     DWORD tx_length, PUCHAR rx, PDWORD rx_length, PSCARD_IO_HEADER received)
{
	RESPONSECODE code = IFD_NO_SUCH_DEVICE;
	pthread_mutex_lock(&mutex);
	if (rx_length) {
		DWORD capacity = *rx_length;
		*rx_length = 0;
		if (valid(lun)) {
			if (!powered) code = dropped ? IFD_COMMUNICATION_ERROR : IFD_ICC_NOT_PRESENT;
			else if (!supported_profile()) {
				(void)bsc_session_end(reader,&options,&state); powered=0;
				code=IFD_PROTOCOL_NOT_SUPPORTED;
			} else if (pci.Protocol != state.protocol) code = IFD_PROTOCOL_NOT_SUPPORTED; /* IFD protocol index, not PC/SC mask. */
			else if (!tx || tx_length < 4 || tx_length > BSC_APDU_MAX) code = IFD_NOT_SUPPORTED;
			else {
				struct bsc_command command = {tx,tx_length,0};
				/* Short IFD exchanges expose raw61xx to existing clients.
				 *Extended APDUs perform the ISO12.2 mapping here. */
				if (!state.protocol && tx_length > 5 && tx[4] && tx_length == 6U+tx[4]) --command.length;
				size_t bound;
				int rc = state.protocol ? bsc_response_bound_t1(&command,&bound) : bsc_response_bound(&command,&bound);
				if (!rc && !state.protocol && tx_length <= 5) bound = 256;
				if (!rc && !state.protocol && tx_length > 5 && tx[4]) bound = 256;
				if (rc) code = error_code(rc);
				else if (!rx || capacity < bound+2) code = IFD_ERROR_INSUFFICIENT_BUFFER;
				else {
					struct bsc_response *response = malloc(sizeof(*response));
					if (!response) code = IFD_COMMUNICATION_ERROR;
					else {
						rc = bsc_session_transmit(reader,&options,&command,response,&state);
						code = error_code(rc);
						if (!rc && capacity < response->length+2) code=IFD_ERROR_INSUFFICIENT_BUFFER;
						else if (!rc) {
							memcpy(rx,response->bytes,response->length);
							rx[response->length] = response->sw1; rx[response->length+1] = response->sw2;
							*rx_length = (DWORD)response->length+2;
							if (received) *received = (SCARD_IO_HEADER){.Protocol=state.protocol,.Length=sizeof(*received)};
						} else {
							/* A failure at the faster speed: the reconnect
							 *that follows negotiates the default speed. */
							if (state.protocol && state.t1.ta1 != 0x11 &&
							    rc != -ENOMEDIUM && rc != -ENOTCONN) remember_slow_card();
							if (state.cleanup_verified || state.cleanup_error) {
								powered = 0; dropped = rc != -ENOMEDIUM && rc != -ENOTCONN;
							}
						}
						free(response);
					}
				}
			}
		}
	} else code = IFD_COMMUNICATION_ERROR;
	bsc_trace_flush(&trace_buffer,stderr);
	pthread_mutex_unlock(&mutex);
	return code;
}
RESPONSECODE IFDHICCPresence(DWORD lun)
{
	RESPONSECODE code = IFD_NO_SUCH_DEVICE;
	pthread_mutex_lock(&mutex);
	if (valid(lun)) {
		struct bsc_presence presence;
		int rc = bsc_presence_sample(reader,&presence);
		if (rc || !presence.present) { powered = 0; dropped = 0; memset(state.atr,0,sizeof(state.atr)); state.atr_length = 0; }
		code = rc ? error_code(rc) : presence.present ? IFD_ICC_PRESENT : IFD_ICC_NOT_PRESENT;
	}
	bsc_trace_flush(&trace_buffer,stderr);
	pthread_mutex_unlock(&mutex);
	return code;
}
RESPONSECODE IFDHControl(DWORD lun, DWORD control, PUCHAR tx, DWORD tx_length,
			PUCHAR rx, DWORD rx_length, LPDWORD returned)
{
	(void)lun; (void)control; (void)tx; (void)tx_length; (void)rx; (void)rx_length;
	if (returned) *returned = 0;
	return IFD_NOT_SUPPORTED;
}
