CC ?= cc
AR ?= ar
BUILD ?= build
CPPFLAGS += -Iinclude
CFLAGS ?= -O2 -g
CFLAGS += -std=c11 -Wall -Wextra -Wpedantic -Werror -fPIC -pthread
LDLIBS += -pthread
TRACEOBJ = $(BUILD)/frontend_trace.o
LIBOBJ = $(BUILD)/core.o $(BUILD)/t1.o $(BUILD)/linux.o

.PHONY: all check clean ifd check-ifd pcsc-probe pcsc-t1-probe pcsc-lifecycle-probe pcsc-jcalgtest-rsa-probe hardware-probes install
VERSION = 0.1.6
PREFIX ?= /usr/local
LIBDIR ?= $(PREFIX)/lib
IFDDIR ?= $(LIBDIR)/pcsc/drivers
all: $(BUILD)/bladesc $(BUILD)/libbladesc.a $(BUILD)/libbladesc.so
install: all ifd
	install -d $(DESTDIR)$(PREFIX)/bin $(DESTDIR)$(LIBDIR)/pkgconfig $(DESTDIR)$(PREFIX)/include $(DESTDIR)$(IFDDIR)
	install -m755 $(BUILD)/bladesc $(DESTDIR)$(PREFIX)/bin/
	install -m644 $(BUILD)/libbladesc.so.0 $(BUILD)/libbladesc.a $(DESTDIR)$(LIBDIR)/
	ln -sf libbladesc.so.0 $(DESTDIR)$(LIBDIR)/libbladesc.so
	install -m644 $(BUILD)/libbladesc_ifd.so $(DESTDIR)$(IFDDIR)/libifd-blade.so
	install -m644 include/bladesc.h include/bladesc_linux.h $(DESTDIR)$(PREFIX)/include/
	sed -e 's|@PREFIX@|$(PREFIX)|g' -e 's|@LIBDIR@|$(LIBDIR)|g' -e 's|@VERSION@|$(VERSION)|g' libbladesc.pc.in > $(DESTDIR)$(LIBDIR)/pkgconfig/libbladesc.pc
ifd: $(BUILD)/libbladesc_ifd.so
PCSC_CPPFLAGS ?= -I/usr/include/PCSC
PCSC_LDLIBS ?= -lpcsclite
pcsc-probe: $(BUILD)/pcsc_probe
pcsc-t1-probe: $(BUILD)/pcsc_t1_probe
pcsc-lifecycle-probe: $(BUILD)/pcsc_lifecycle_probe
pcsc-jcalgtest-rsa-probe: $(BUILD)/pcsc_jcalgtest_rsa_probe
hardware-probes: $(BUILD)/t1_probe $(BUILD)/reader_timing $(BUILD)/reader_snapshot
$(BUILD)/t1_probe $(BUILD)/reader_timing $(BUILD)/reader_snapshot: $(BUILD)/%: tools/%.c $(BUILD)/libbladesc.a
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) $< $(BUILD)/libbladesc.a $(LDLIBS) -o $@
$(BUILD)/pcsc_lifecycle_probe: tools/pcsc_lifecycle_probe.c | $(BUILD)
	$(CC) $(CPPFLAGS) $(PCSC_CPPFLAGS) $(CFLAGS) $(LDFLAGS) $< $(PCSC_LDLIBS) -o $@
$(BUILD)/pcsc_jcalgtest_rsa_probe: tools/pcsc_jcalgtest_rsa_probe.c | $(BUILD)
	$(CC) $(CPPFLAGS) $(PCSC_CPPFLAGS) $(CFLAGS) $(LDFLAGS) $< $(PCSC_LDLIBS) -o $@
$(BUILD)/pcsc_t1_probe: tools/pcsc_t1_probe.c | $(BUILD)
	$(CC) $(CPPFLAGS) $(PCSC_CPPFLAGS) $(CFLAGS) $(LDFLAGS) $< $(PCSC_LDLIBS) -o $@
$(BUILD)/pcsc_probe: tools/pcsc_probe.c | $(BUILD)
	$(CC) $(CPPFLAGS) $(PCSC_CPPFLAGS) $(CFLAGS) $(LDFLAGS) $< $(PCSC_LDLIBS) -o $@
$(BUILD)/ifd.o: src/ifd.c include/bladesc.h include/bladesc_linux.h | $(BUILD)
	$(CC) $(CPPFLAGS) $(PCSC_CPPFLAGS) $(CFLAGS) -c $< -o $@
$(BUILD)/libbladesc_ifd.so: $(BUILD)/ifd.o $(LIBOBJ) $(TRACEOBJ)
	$(CC) $(LDFLAGS) -shared $^ $(LDLIBS) -o $@
$(BUILD)/test_ifd: tests/test_ifd.c tests/card_model.h $(BUILD)/ifd.o $(LIBOBJ) $(TRACEOBJ)
	$(CC) $(CPPFLAGS) $(PCSC_CPPFLAGS) $(CFLAGS) $(LDFLAGS) tests/test_ifd.c $(BUILD)/ifd.o $(LIBOBJ) $(TRACEOBJ) -Wl,--wrap=bsc_linux_open -Wl,--wrap=bsc_linux_close $(LDLIBS) -o $@
$(BUILD)/test_ifd_t1: tests/test_ifd_t1.c tests/t1_model.h $(BUILD)/ifd.o $(LIBOBJ) $(TRACEOBJ)
	$(CC) $(CPPFLAGS) $(PCSC_CPPFLAGS) -Isrc $(CFLAGS) $(LDFLAGS) tests/test_ifd_t1.c $(BUILD)/ifd.o $(LIBOBJ) $(TRACEOBJ) -Wl,--wrap=bsc_linux_open -Wl,--wrap=bsc_linux_close -Wl,--wrap=sched_getscheduler -Wl,--wrap=sched_getparam $(LDLIBS) -o $@
check-ifd: $(BUILD)/test_ifd $(BUILD)/test_ifd_t1
	$(BUILD)/test_ifd
	$(BUILD)/test_ifd_t1

$(BUILD):
	mkdir -p $@
$(BUILD)/%.o: src/%.c include/bladesc.h include/bladesc_linux.h src/linux_internal.h src/t1_internal.h src/frontend_trace.h | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@
$(BUILD)/libbladesc.a: $(LIBOBJ)
	$(AR) rcs $@ $^
$(BUILD)/libbladesc.so.0: $(LIBOBJ)
	$(CC) $(LDFLAGS) -shared -Wl,-soname,libbladesc.so.0 $^ $(LDLIBS) -o $@
$(BUILD)/libbladesc.so: $(BUILD)/libbladesc.so.0
	ln -sf libbladesc.so.0 $@
$(BUILD)/bladesc: $(BUILD)/cli.o $(TRACEOBJ) $(BUILD)/libbladesc.a
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@
$(BUILD)/test_core: tests/test_core.c $(BUILD)/core.o $(BUILD)/t1.o include/bladesc.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) tests/test_core.c $(BUILD)/core.o $(BUILD)/t1.o $(LDLIBS) -o $@
$(BUILD)/test_linux: tests/test_linux.c $(BUILD)/linux.o src/linux_internal.h
	$(CC) $(CPPFLAGS) -Isrc $(CFLAGS) $(LDFLAGS) tests/test_linux.c $(BUILD)/linux.o -Wl,--wrap=ioctl $(LDLIBS) -o $@
$(BUILD)/test_t0: tests/test_t0.c $(BUILD)/core.o $(BUILD)/t1.o include/bladesc.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) tests/test_t0.c $(BUILD)/core.o $(BUILD)/t1.o $(LDLIBS) -o $@
$(BUILD)/test_apdu: tests/test_apdu.c tests/card_model.h $(BUILD)/core.o $(BUILD)/t1.o include/bladesc.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) tests/test_apdu.c $(BUILD)/core.o $(BUILD)/t1.o $(LDLIBS) -o $@
$(BUILD)/test_session: tests/test_session.c tests/card_model.h $(BUILD)/core.o $(BUILD)/t1.o include/bladesc.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) tests/test_session.c $(BUILD)/core.o $(BUILD)/t1.o $(LDLIBS) -o $@
$(BUILD)/test_gaps: tests/test_gaps.c tests/card_model.h $(BUILD)/core.o $(BUILD)/t1.o include/bladesc.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) tests/test_gaps.c $(BUILD)/core.o $(BUILD)/t1.o $(LDLIBS) -o $@
$(BUILD)/test_t1: tests/test_t1.c tests/t1_model.h $(BUILD)/core.o $(BUILD)/t1.o include/bladesc.h
	$(CC) $(CPPFLAGS) -Isrc $(CFLAGS) $(LDFLAGS) tests/test_t1.c $(BUILD)/core.o $(BUILD)/t1.o $(LDLIBS) -o $@
check: $(BUILD)/test_t1 $(BUILD)/test_gaps $(BUILD)/test_core $(BUILD)/test_linux $(BUILD)/test_t0 $(BUILD)/test_apdu $(BUILD)/test_session $(BUILD)/bladesc
	$(BUILD)/test_t1
	$(BUILD)/test_core
	$(BUILD)/test_linux
	$(BUILD)/test_t0
	$(BUILD)/test_apdu
	$(BUILD)/test_session
	$(BUILD)/test_gaps
	python3 tests/test_cli.py $(BUILD)/bladesc
	$(BUILD)/bladesc decode '3b 80 81 00 01'
	$(BUILD)/bladesc --help
clean:
	rm -rf $(BUILD)
