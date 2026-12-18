CC      ?= cc
CFLAGS  ?= -std=c99 -Wall -Wextra -Wpedantic -Werror -Wconversion -Wno-sign-conversion -O1 -g
SAN     ?= -fsanitize=address,undefined -fno-omit-frame-pointer

SRC  = src/ulink_common.c src/ulink_target.c src/ulink_node.c src/ulink_boot.c src/ulink_host.c
SIM  = hal/posix_sim/ulink_sim.c
TEST = test/test_ulink.c

BUILD = build

.PHONY: test tools-test cpp-check size clean uctrl-test

test: $(BUILD)/test_ulink
	./$(BUILD)/test_ulink

$(BUILD)/test_ulink: $(SRC) $(SIM) $(TEST) src/*.h hal/posix_sim/*.h
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(SAN) -o $@ $(SRC) $(SIM) $(TEST)

tools-test:
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -o $(BUILD)/test_ulf src/ulink_common.c test/test_ulf.c
	head -c 9001 /dev/urandom > $(BUILD)/app.bin
	python3 tools/ulf.py pack $(BUILD)/app.bin -o $(BUILD)/app.ulf --module 0x0010 --version 1.2.3
	python3 tools/ulf.py info $(BUILD)/app.ulf
	./$(BUILD)/test_ulf $(BUILD)/app.ulf

# the C++ wrapper must build as C++11 (uCtrl targets old AVR/Teensy toolchains too)
cpp-check:
	printf '#include "cpp/ULink.hpp"\nulink::HostN<4> h; ulink::Node n;\n' | $(CXX) -std=c++11 -Wall -Wextra -Werror -fsyntax-only -x c++ -

# uCtrl link module, both roles, against a uCtrl checkout next to this repo
uctrl-test:
	$(MAKE) -C test/uctrl test nolink

# rough code size of each role on the host compiler (use arm-none-eabi-gcc -Os -mthumb for the real numbers)
size:
	@mkdir -p $(BUILD)
	@for f in $(SRC); do $(CC) -std=c99 -Os -c $$f -o $(BUILD)/$$(basename $$f .c).o; done
	@size $(BUILD)/*.o

clean:
	rm -rf $(BUILD)
