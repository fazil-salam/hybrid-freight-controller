CXX ?= $(shell command -v clang++ >/dev/null 2>&1 && echo clang++ || echo g++)
CXXFLAGS := -std=c++17 -Wall -Wextra -Werror -O2 -Iinclude

BUILD_DIR := build
CORE_SRCS := src/protocols/j1939_codec.cpp src/protocols/modbus_rtu.cpp src/control/hybrid_controller.cpp
CORE_OBJS := $(patsubst src/%.cpp,$(BUILD_DIR)/%.o,$(CORE_SRCS))

SIM_BIN := $(BUILD_DIR)/hybrid_freight_sim
TEST_BIN := $(BUILD_DIR)/test_hybrid_controller

.PHONY: all test clean

all: $(SIM_BIN) $(TEST_BIN)

$(BUILD_DIR)/%.o: src/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(SIM_BIN): src/sim/host_bridge.cpp $(CORE_OBJS)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $^ -o $@

$(TEST_BIN): tests/test_hybrid_controller.cpp $(CORE_OBJS)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $^ -o $@

test: $(TEST_BIN)
	./$(TEST_BIN)

clean:
	rm -rf $(BUILD_DIR)
