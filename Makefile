CXX      ?= g++
CXXFLAGS ?= -std=c++20 -O2 -Wall -Wextra -Iinclude
LIB_OBJ   = build/vehicle_model.o build/double_track.o build/lapsim.o

all: build/test_double_track

build/%.o: src/%.cpp include/vehicle_model.hpp include/lapsim.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -c $< -o $@

build/test_double_track: tests/test_double_track.cpp $(LIB_OBJ)
	$(CXX) $(CXXFLAGS) $^ -o $@

build/test_lapsim: tests/test_lapsim.cpp $(LIB_OBJ)
	$(CXX) $(CXXFLAGS) $^ -o $@

test: build/test_double_track build/test_lapsim
	./build/test_double_track
	./build/test_lapsim

clean:
	rm -rf build
.PHONY: all test clean

build/accel_event: tools/accel_event.cpp $(LIB_OBJ)
	$(CXX) $(CXXFLAGS) $^ -o $@

build/skidpad: tools/skidpad.cpp $(LIB_OBJ)
	$(CXX) $(CXXFLAGS) $^ -o $@

build/lapsim_cli: tools/lapsim_cli.cpp $(LIB_OBJ)
	$(CXX) $(CXXFLAGS) $^ -o $@

build/make_envelope: tools/make_envelope.cpp $(LIB_OBJ)
	$(CXX) $(CXXFLAGS) $^ -o $@
