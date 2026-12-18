# uCtrl link module, end to end on the uLink bus simulator (host build).
#   make            build and run
#   UCTRL=<dir>     uCtrl checkout under test (default: sibling repo ../uCtrl)
#
# uCtrl.h enables modules that need real hardware (oled, midi, touch, sdcard...),
# so the test builds a copy of the sources with only din/dout/ain/link enabled.

UCTRL  ?= ../../../uCtrl
ULINK  ?= ../..
BUILD  ?= build
CXX    ?= c++
CC     ?= cc
SAN    ?= -fsanitize=address,undefined -fno-omit-frame-pointer
WARN    = -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers
INC     = -Istub -I$(ULINK)/hal/posix_sim -I$(BUILD)/uCtrl

LINKSRC = $(BUILD)/uCtrl/module/link/uLink/src
CSRC    = $(LINKSRC)/ulink_common.c $(LINKSRC)/ulink_target.c $(LINKSRC)/ulink_node.c \
          $(LINKSRC)/ulink_boot.c $(LINKSRC)/ulink_host.c $(ULINK)/hal/posix_sim/ulink_sim.c
CXXSRC  = $(BUILD)/uCtrl/uCtrl.cpp $(BUILD)/uCtrl/module/din/din.cpp $(BUILD)/uCtrl/module/dout/dout.cpp \
          $(BUILD)/uCtrl/module/ain/ain.cpp $(BUILD)/uCtrl/module/link/link.cpp

.PHONY: test clean tree nolink

# test_link: uCtrl as a brain, simulated expanders
# test_node: uCtrl as an expander, a uLink host as the brain
test: $(BUILD)/test_link $(BUILD)/test_node
	./$(BUILD)/test_link
	./$(BUILD)/test_node

tree:
	rm -rf $(BUILD)/uCtrl && mkdir -p $(BUILD)/uCtrl/module
	cp $(UCTRL)/uCtrl.h $(UCTRL)/uCtrl.cpp $(BUILD)/uCtrl/
	cp -r $(UCTRL)/module/din $(UCTRL)/module/dout $(UCTRL)/module/ain $(UCTRL)/module/link $(BUILD)/uCtrl/module/
	sed -i -E 's@^#define (USE_(OLED|MIDI|TOUCH|STORAGE|SDCARD|PAGE|PAGE_MODULE_COMPONENT)_MODULE.*|USE_PAGE_MODULE_COMPONENT)$$@// test: \0@; s@^//#define USE_LINK_MODULE@#define USE_LINK_MODULE@' $(BUILD)/uCtrl/uCtrl.h
	sed -i -E 's@^#define USE_PAGE_MODULE_COMPONENT@// test: &@' $(BUILD)/uCtrl/uCtrl.h

$(BUILD)/ulink.stamp: tree
	$(CC) -std=c99 $(WARN) -O1 -g $(SAN) -I$(ULINK)/hal/posix_sim -c $(CSRC)
	mkdir -p $(BUILD)/obj && mv *.o $(BUILD)/obj/
	touch $@

$(BUILD)/test_%: test_%.cpp $(BUILD)/ulink.stamp stub/*.h
	$(CXX) -std=c++11 $(WARN) -O1 -g $(SAN) $(INC) -include stub/platform.h -o $@ $(CXXSRC) $< $(BUILD)/obj/*.o

clean:
	rm -rf $(BUILD)

# the default build (USE_LINK_MODULE off) must still compile
nolink: tree
	sed -i -E 's@^#define USE_LINK_MODULE@//#define USE_LINK_MODULE@' $(BUILD)/uCtrl/uCtrl.h
	for f in $(CXXSRC); do \
		$(CXX) -std=c++11 $(WARN) $(INC) -include stub/platform.h -fsyntax-only $$f || exit 1; done
	@echo "nolink build ok"
