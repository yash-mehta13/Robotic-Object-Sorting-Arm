# Host builds of the firmware core (no Arduino needed).
#
#   make test    build and run the unit tests
#   make sim     build the command-line simulator (build/arm_sim)
#   make clean
#
# The Arduino build itself is done with the Arduino IDE / arduino-cli
# (see firmware/README.md); this Makefile never touches sorting_arm.ino.

CXX      ?= g++
CXXFLAGS ?= -std=c++11 -O2 -Wall -Wextra -Werror -Wshadow -Wconversion -Wno-sign-conversion
BUILD    := build
CORE_SRC := $(wildcard sorting_arm/src/*.cpp)
CORE_HDR := $(wildcard sorting_arm/src/*.h)

.PHONY: all test sim clean

all: test sim

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/unit_tests: test/test_main.cpp test/fakes.h $(CORE_SRC) $(CORE_HDR) | $(BUILD)
	$(CXX) $(CXXFLAGS) -o $@ test/test_main.cpp $(CORE_SRC)

$(BUILD)/arm_sim: sim/arm_sim.cpp $(CORE_SRC) $(CORE_HDR) | $(BUILD)
	$(CXX) $(CXXFLAGS) -o $@ sim/arm_sim.cpp $(CORE_SRC)

test: $(BUILD)/unit_tests
	./$(BUILD)/unit_tests

sim: $(BUILD)/arm_sim

clean:
	rm -rf $(BUILD)
