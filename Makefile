CC      ?= gcc
CFLAGS  ?= -O2 -std=c99 -Wall -Wextra -Wpedantic
LDFLAGS ?= -lm

LIB      = libtwid.a
TEST_BIN = twid_test
HARNESS  = twid_harness

.PHONY: all test demo clean

all: $(LIB) $(TEST_BIN) $(HARNESS)

$(LIB): twid.o
	$(AR) rcs $@ $^

twid.o: twid.c twid.h
	$(CC) $(CFLAGS) -c twid.c -o $@

$(TEST_BIN): twid_test.c $(LIB) twid.h
	$(CC) $(CFLAGS) twid_test.c $(LIB) -o $@ $(LDFLAGS)

$(HARNESS): twid_harness.c $(LIB) twid.h
	$(CC) $(CFLAGS) twid_harness.c $(LIB) -o $@ $(LDFLAGS)

test: $(TEST_BIN)
	./$(TEST_BIN)

demo: $(HARNESS)
	./$(HARNESS) -o out -c 100 -r 44100 -s all

clean:
	rm -f twid.o $(LIB) $(TEST_BIN) $(HARNESS)
	rm -rf out
