# Host tests of the portable firmware. The MCU builds live in firmware-stm32f1xx and firmware-stm32f4xx.
CC       ?= cc
PROTO    ?= ../lib-protoarisr-c
CFLAGS   ?= -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all
WARN      = -std=c11 -Wall -Wextra -Wno-unused-const-variable
SRC       = $(wildcard source/*.c) $(wildcard $(PROTO)/source/*.c)

test: bin/test_core
	./bin/test_core

bin/test_core: test/test_core.c $(SRC) $(wildcard include/*.h) $(wildcard $(PROTO)/include/*.h)
	@mkdir -p bin
	$(CC) $(WARN) $(CFLAGS) -Iinclude -I$(PROTO)/include -o $@ test/test_core.c $(SRC)

clean:
	rm -rf bin
.PHONY: test clean
