# ifd-blade

PC/SC IFD3 handler, C11 library and `bladesc` CLI for the Sun Blade **STC Plus**
contact smartcard reader at address **0x20** on the **ALI1535 SMBus** adapter.
License: **LGPL-2.1-or-later**, see [COPYING](COPYING).

Report all `ifd-blade` issues in the [Sun issue tracker](https://github.com/bog-dan-ro/sun/issues).

## Supported release profiles

One adapter and one slot. The IFD handler accepts direct convention:

| Protocol | Profile |
| --- | --- |
| T=0 | ETU372 or ETU94; WI10 |
| T=1 | F372/D1, or the fastest speed the card offers down to ETU94 (e.g. Fi372/Di4, four times faster) with CWT at least 1ms; LRC, CWI at least5, BWI4; patched ALI1535 polling enabled; worker scheduled SCHED_RR with priority at least5 |

The IFD handler negotiates the faster T=1 speed itself when pcscd asks for none
(pcscd normally does), like libccid. If the card refuses or fails at it, the
handler falls back to the default speed and remembers that card for its next
session. `BLADESC_T1_DEFAULT_SPEED=1` in pcscd's environment keeps every card at
the default speed. Speeds faster than ETU94 (Di8 and up), CRC and inverse cards
are rejected by the IFD frontend: every byte crosses a 100kHz SMBus, and above
Di4 one transfer no longer fits within the card's character waiting time.
For the same reason a host stall inside a block (13-17ms measured under pcscd)
breaks it on the line: the handler stops when the reader reports a waiting-time
overflow or its transmitter stays busy, and the T=1 error recovery resends the
block. A card powered off by a failed exchange stays reported present, so pcscd
powers it up again for the next connection.
The library contains broader protocol implementations covered by offline models;
those paths are experimental until separately qualified on hardware.
The validated cards are expired debit Card B, and two T=1 cards at the negotiated
Di4: a healthcare card (TA1=13) and a Java Card ("JTaxCoreV1", TA1=18).
Hardware tests send artificial SELECTs and public application selections, without
PIN attempts or application writes. Other cards must be qualified independently.

## Build and package

```sh
make all ifd check check-ifd
make install PREFIX=/usr DESTDIR=/tmp/ifd-blade-stage
# From the workspace, with this repo clean on branch debian:
./ifd-blade/debian/build-sparc64.sh
```

The wrapper selects an amd64 build chroot and sparc64 host, imports the installed
Debian Ports public keyring, declares the available C cross compiler instead of
the missing crossbuild-essential-sparc64 metapackage, and enables offline native
checks (sbuild otherwise defaults to nocheck). It requires host sbuild, gpg and
debian-ports-archive-keyring. The shared script retains its existing QEMU default
for other projects.

The source is a standalone git repository with Debian packaging on branch `debian`.
Use `--profiles=cross` to remove sbuild’s default `nocheck` cross profile.
The explicit build architecture selects the native amd64 chroot.
Without it the shared script retains its existing sparc64/QEMU default.
The sbuild workflow cross compiles for sparc64 and executes model tests natively
on the build host. Packages: `ifd-blade`, `bladesc`, `libbladesc0`,
`libbladesc-dev`, and generated debug symbol packages.
No libi2c dependency. The handler needs PC/SC headers for building.

## Installation

Install the packages and matching debug symbols. `ifd-blade` installs:

- a named reader configuration (`DEVICENAME ali1535:0`) selecting the unique ALI1535 adapter;
- a udev rule giving only that adapter to group `pcscd`, mode0660;
- module loading for `i2c_ali1535` and `i2c_dev`;
- a pcscd service drop-in setting SCHED_RR priority5 and restart on failure;
- a helper configuring the reader polling option only if the installed kernel module supports it.

T=0 works with the stock ALI1535 driver. T=1 requires the Linux patch in
`packages/debian/linux/patches/0009-i2c-ali1535-add-smartcard-completion-polling.patch`
in the parent workspace. It polls completion for address0x20 only.
After installing a patched kernel/module, run:

```sh
sudo /usr/libexec/ifd-blade/configure-kernel
# Reboot into the patched kernel, or reload only an idle ALI1535 module.
sudo systemctl restart pcscd.service
pcsc_scan
```

The helper never unloads a module. A stock module leaves T=1 unavailable.
The IFD handler rejects T=1 if fast polling or realtime scheduling is absent.
`pcscd` keeps its normal user. The package grants the `pcscd` group access to
the PC/SC daemon and cards through polkit; other users retain the distribution
policy. The packaged udev rule already restricts the reader to that group.
Add a trusted account with `usermod -aG pcscd USER` and start a new login session.
Scheduling is set by systemd; the handler does not acquire scheduling capabilities.

For a card with the JCAlgTest 1.8.4 applet installed, the focused T=1 RSA
probe can be built with `make pcsc-jcalgtest-rsa-probe` and run as a group member:
`build/pcsc_jcalgtest_rsa_probe 2048`. It SELECTs that applet, clears its
test state and requests a single RSA length check. A validated card S(WTX)
extends a T=1 command's default 5-second deadline by its requested block wait,
up to 60 seconds total. A card that sends nothing retains the short deadline.

## CLI and library

```sh
bladesc adapters
bladesc info --device ali1535
bladesc presence --device ali1535
bladesc atr --device ali1535
bladesc select-probe --device ali1535
bladesc apdu --device ali1535 --protocol t0 '00 a4 04 00 07 42 4c 41 44 45 53 43'
# T=1 direct CLI needs explicit realtime execution and patched polling:
sudo chrt -r 5 bladesc apdu --device ali1535 --protocol t1 '00 a4 04 00 07 42 4c 41 44 45 53 43'
```

Stop pcscd and its activation socket before direct hardware CLI use: both use an
exclusive advisory flock on the canonical adapter node. No bus scan or forced
address selection is performed. `ali1535` discovery fails if more than one
matching adapter exists; explicit canonical `/dev/i2c-N` is also accepted.
APDU batches are validated before opening hardware. Every normal completion or
error attempts card shutdown and timer/UART restoration. The IFD frontend
recovers stale power at startup under the exclusive lock, restoring the measured
ATR timer baseline and UART07. A killed process cannot restore a lost custom
snapshot; startup deliberately establishes the known baseline instead.
SIGKILL leaves power on until the next successful owner recovery.
Userspace timeouts cannot interrupt a stuck kernel ioctl.

Public interfaces: [bladesc.h](include/bladesc.h),
[Linux backend](include/bladesc_linux.h). Use pkg-config `libbladesc`.
The CLI statically links the core; the public shared library has SONAME0.
The private IFD library embeds the same core and does not depend on the public
library package. No arbitrary raw-register PC/SC controls are exposed.
`bladesc --trace` (after the command name) and daemon `BLADESC_TRACE=1` enable
bounded diagnostics. Events are buffered during each reader operation and
printed afterward, so output backpressure cannot delay bytes inside a T=1 frame.
The trace holds4096 events per operation and reports truncation explicitly.
Trace output can delay return to a client after the operation completes.

## Evidence

Reverse engineering, failed and successful hardware traces, source snapshots,
protocol models and release qualification are retained in the parent workspace
under `findings/smartcard/`, especially `production_release_2026-09-29.md`.
Solaris binaries/reference sources are excluded from this source package.
Physical reader clock/voltage and universal card compatibility are unmeasured.
