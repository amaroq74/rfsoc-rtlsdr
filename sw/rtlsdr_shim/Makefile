# Builds librtlsdr.so.0, a drop-in replacement for librtlsdr that talks rtl_tcp.
#   make            -> librtlsdr.so.0 (+ librtlsdr.so symlink)
#   make test       -> builds shim_test and runs it against $(HOST):$(PORT)
CC      ?= cc
CFLAGS  ?= -O2 -g -Wall -Wextra -fPIC -fvisibility=hidden
HOST    ?= 127.0.0.1
PORT    ?= 1234

all: librtlsdr.so.0

librtlsdr.so.0: rtlsdr_shim.c
	$(CC) $(CFLAGS) -shared -Wl,-soname,librtlsdr.so.0 -o $@ $< -lpthread
	ln -sf librtlsdr.so.0 librtlsdr.so
	ln -sf librtlsdr.so.0 librtlsdr.so.2   # distros shipping rtl-sdr 2.x

shim_test: shim_test.c librtlsdr.so.0
	$(CC) -O2 -Wall -o $@ shim_test.c -L. -lrtlsdr -Wl,-rpath,'$$ORIGIN'

test: shim_test
	RTLSDR_TCP=$(HOST):$(PORT) ./shim_test

clean:
	rm -f librtlsdr.so librtlsdr.so.0 librtlsdr.so.2 shim_test
