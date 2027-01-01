CC ?= cc
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror -Iinclude -Iplatform/venus
LDFLAGS ?= -lm

CORE_SRCS := \
	src/io_stdio.c \
	src/rw2_parser.c \
	src/rw2_v8.c \
	src/align.c \
	src/dng_writer.c \
	src/hdr_fuse.c \
	src/jpeg_hdr.c \
	src/s9_lut.c

VENUS_SRCS := \
	platform/venus/s9_venus_io.c \
	platform/venus/s9_gyro_reader.c \
	platform/venus/s9_hdr_menu.c \
	platform/venus/s9_crazy_lut.c

CORE_OBJS := $(CORE_SRCS:.c=.o)
VENUS_OBJS := $(VENUS_SRCS:.c=.o)

.PHONY: all test clean

all: s9hdr

s9hdr: $(CORE_OBJS) src/main.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

s9hdr_tests: $(CORE_OBJS) $(VENUS_OBJS) tests/test_s9hdr.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c -o $@ $<

test: s9hdr_tests
	./s9hdr_tests

clean:
	rm -f $(CORE_OBJS) $(VENUS_OBJS) src/main.o tests/test_s9hdr.o s9hdr s9hdr_tests
