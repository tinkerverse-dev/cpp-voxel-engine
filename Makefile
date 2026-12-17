CXX ?= c++
CXXFLAGS ?= -std=c++20 -Wall -Wextra -Werror -O2 -Iinclude
SAN_CXXFLAGS ?= -std=c++20 -Wall -Wextra -Werror -g -O1 -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude

CORE_SRCS = src/mesher.cpp src/world.cpp src/rasterizer.cpp
BIN_SRCS = $(CORE_SRCS) src/main.cpp
TEST_SRCS = $(CORE_SRCS) tests/test_main.cpp

.PHONY: all test sanitize clean

all: build/voxel_engine

build/voxel_engine: $(BIN_SRCS) include/voxel.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(BIN_SRCS) -o build/voxel_engine

test: $(TEST_SRCS) include/voxel.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(TEST_SRCS) -o build/test_voxel
	./build/test_voxel

sanitize: $(TEST_SRCS) include/voxel.hpp
	@mkdir -p build
	$(CXX) $(SAN_CXXFLAGS) $(TEST_SRCS) -o build/test_voxel_san
	./build/test_voxel_san

clean:
	rm -rf build *.o *.dSYM *.ppm *.bmp
