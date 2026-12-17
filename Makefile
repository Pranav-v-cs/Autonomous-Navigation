CXX      := clang++
CXXFLAGS := -std=c++17 -O2 -Wall

TARGET   := build/main
SRC      := src/main.cpp

all: $(TARGET)

$(TARGET): $(SRC)
	$(CXX) $(CXXFLAGS) $(INCLUDES) $(SRC) -o $(TARGET) $(LDFLAGS)


# Path to your cloned RPLIDAR SDK
SDK_DIR  := $(HOME)/rplidar_sdk

DL_INCLUDES := -I$(SDK_DIR)/sdk/include -I$(SDK_DIR)/sdk/src
DL_LDFLAGS  := $(SDK_DIR)/output/Darwin/Release/libsl_lidar_sdk.a -lpthread

DL_TARGET := build/data_logger
DL_SRC := src/data_logger.cpp

dl: $(DL_TARGET)

$(DL_TARGET): $(DL_SRC)
	$(CXX) $(CXXFLAGS) $(DL_INCLUDES) $(DL_SRC) -o $(DL_TARGET) $(DL_LDFLAGS)

VL_INCLUDES := $(shell pkg-config --cflags opencv5 eigen3) -I$(SDK_DIR)/sdk/include -I$(SDK_DIR)/sdk/src
VL_LDFLAGS := $(shell pkg-config --libs opencv5 eigen3) $(SDK_DIR)/output/Darwin/Release/libsl_lidar_sdk.a -lpthread

VL_TARGET := build/visualiser
VL_SRC := src/visualiser.cpp

visual: $(VL_TARGET)
$(VL_TARGET): $(VL_SRC)
	$(CXX) $(CXXFLAGS) $(VL_INCLUDES) $(VL_SRC) -o $(VL_TARGET) $(VL_LDFLAGS)
clean:
	rm -rf build && mkdir -p build

.PHONY: all clean dl visual