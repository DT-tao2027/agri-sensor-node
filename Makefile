# 适用于 GCC / Clang / MinGW；MSVC 构建命令见 README.md
CC      ?= gcc
CFLAGS  ?= -std=c99 -Wall -Wextra -Werror -O2 -g
CPPFLAGS += -Iinclude

BUILD := build
SRC   := $(wildcard src/*.c)
HDR   := $(wildcard include/*.h)

.PHONY: all test sim clean

all: $(BUILD)/test_node $(BUILD)/main_sim

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/test_node: $(SRC) tests/test_node.c $(HDR) | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) $(SRC) tests/test_node.c -o $@

$(BUILD)/main_sim: $(SRC) apps/main_sim.c $(HDR) | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) $(SRC) apps/main_sim.c -o $@

test: $(BUILD)/test_node
	./$(BUILD)/test_node

sim: $(BUILD)/main_sim
	./$(BUILD)/main_sim

clean:
	rm -rf $(BUILD)
