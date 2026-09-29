#!/bin/bash
# SPDX-License-Identifier: LGPL-2.1-or-later
# Foreground named-reader test; leaves system service/configuration untouched.
set -eu
if [ "$#" -ne 3 ]; then
	printf 'Usage: %s /dev/i2c-N /absolute/libbladesc_ifd.so /absolute/pcscd\n' "$0" >&2
	exit 2
fi
device=$1
ifd=$(realpath -- "$2")
daemon=$(realpath -- "$3")
[[ "$device" =~ ^/dev/i2c-[0-9]+$ ]] || exit 2
[[ "$ifd" =~ ^/[-/._a-zA-Z0-9]+$ ]] || exit 2
[ -f "$ifd" ] && [ -x "$daemon" ] || exit 2
if pgrep -x pcscd >/dev/null || [ -S /run/pcscd/pcscd.comm ]; then
	printf 'A PC/SC daemon is already running.\n' >&2
	exit 1
fi
if fuser "$device" >/dev/null 2>&1; then
	printf 'The adapter is already in use.\n' >&2
	exit 1
fi
config=$(mktemp -d)
daemon_pid=
finish() {
	if [ -n "$daemon_pid" ]; then
		kill -TERM "$daemon_pid" 2>/dev/null || true
		wait "$daemon_pid" 2>/dev/null || true
	fi
	rm -rf -- "$config"
}
trap finish EXIT
trap 'exit 130' HUP INT TERM
printf 'FRIENDLYNAME "Blade STC Plus"\nDEVICENAME %s\nLIBPATH %s\nCHANNELID 0\n' "$device" "$ifd" > "$config/reader.conf"
test_options=()
if [ "${BLADESC_PCSC_TEST_NO_POLKIT:-0}" = 1 ]; then
	[ "$EUID" = 0 ] || exit 1
	test_options=(--disable-polkit)
fi
schedule=()
if [ "${BLADESC_PCSC_RR:-0}" = 1 ]; then
	schedule=(chrt -r 5)
fi
"${schedule[@]}" "$daemon" --foreground --debug "${test_options[@]}" --config "$config" &
daemon_pid=$!
wait "$daemon_pid"
