CC      ?= cc
CFLAGS  ?= -std=c99 -Wall -Wextra -Wpedantic -Werror -Wconversion -Wno-sign-conversion -O1 -g
SAN     ?= -fsanitize=address,undefined -fno-omit-frame-pointer

SRC  = src/ulink_common.c src/ulink_target.c src/ulink_node.c src/ulink_boot.c src/ulink_host.c src/ulink_brain.c
SIM  = hal/posix_sim/ulink_sim.c
TEST = test/test_ulink.c

BUILD = build

.PHONY: test arduino-test tools-test cpp-check size clean uctrl-test py32-test

test: $(BUILD)/test_ulink $(BUILD)/test_ulink_256 $(BUILD)/test_brain
	./$(BUILD)/test_ulink
	./$(BUILD)/test_brain
	./$(BUILD)/test_ulink_256 | tail -1

$(BUILD)/test_ulink: $(SRC) $(SIM) $(TEST) src/*.h hal/posix_sim/*.h
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(SAN) -o $@ $(SRC) $(SIM) $(TEST)

$(BUILD)/test_brain: $(SRC) $(SIM) test/test_brain.c src/*.h modules/*.h hal/posix_sim/*.h
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(SAN) -o $@ $(SRC) $(SIM) test/test_brain.c

# the largest parameter table (8 bit ids up to 255)
$(BUILD)/test_ulink_256: $(SRC) $(SIM) $(TEST) src/*.h hal/posix_sim/*.h
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(SAN) -DULINK_NODE_MAX_PARAMS=256 -o $@ $(SRC) $(SIM) $(TEST)

# the PY32 node port against a model of its I2C peripheral (no hardware, no vendor files)
py32-test: src/*.c src/*.h hal/py32/* test/py32/*
	@mkdir -p $(BUILD)
	$(CXX) -std=c++11 -Wall -Werror $(SAN) -Itest/py32 -include hal/py32/ulink_py32.h -Isrc -Ihal/py32 \
		-o $(BUILD)/test_py32 -x c++ src/ulink_common.c src/ulink_target.c src/ulink_node.c src/ulink_host.c hal/py32/ulink_py32.c test/py32/test_py32.cpp
	./$(BUILD)/test_py32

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

# ulink::Link, the Arduino class, on a stub of the Arduino API
arduino-test: $(BUILD)/test_link
	./$(BUILD)/test_link
$(BUILD)/test_link: $(SRC) $(SIM) test/arduino/test_link.cpp test/arduino/stub/*.h src/*.h modules/*.h cpp/*.hpp hal/arduino/*.hpp hal/posix_sim/*.h
	@mkdir -p $(BUILD)/arduino
	cd $(BUILD)/arduino && $(CC) $(CFLAGS) $(SAN) -c $(addprefix ../../,$(SRC) $(SIM))
	$(CXX) -std=c++11 -Wall -Wextra -Wpedantic -Werror -O1 -g $(SAN) -I. -Itest/arduino/stub -Ihal/posix_sim -o $@ test/arduino/test_link.cpp $(BUILD)/arduino/*.o

# uCtrl link module, both roles, against a uCtrl checkout next to this repo
uctrl-test:
	$(MAKE) -C test/uctrl test
	$(MAKE) -C test/uctrl nolink # changes the sources that test compiles: never at the same time

# rough code size of each role on the host compiler (use arm-none-eabi-gcc -Os -mthumb for the real numbers)
size:
	@mkdir -p $(BUILD)
	@for f in $(SRC); do $(CC) -std=c99 -Os -c $$f -o $(BUILD)/$$(basename $$f .c).o; done
	@size $(BUILD)/*.o

clean:
	rm -rf $(BUILD)
