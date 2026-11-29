CXX      ?= g++
CXXFLAGS ?= -std=c++20 -O2 -Wall -Wextra -Iinclude
LIB_OBJ   = build/vehicle_model.o build/double_track.o

all: build/test_double_track

build/%.o: src/%.cpp include/vehicle_model.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -c $< -o $@

build/test_double_track: tests/test_double_track.cpp $(LIB_OBJ)
	$(CXX) $(CXXFLAGS) $^ -o $@

test: build/test_double_track
	./build/test_double_track

clean:
	rm -rf build
.PHONY: all test clean

build/accel_event: tools/accel_event.cpp $(LIB_OBJ)
	$(CXX) $(CXXFLAGS) $^ -o $@

build/skidpad: tools/skidpad.cpp $(LIB_OBJ)
	$(CXX) $(CXXFLAGS) $^ -o $@
