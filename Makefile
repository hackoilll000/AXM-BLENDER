CXX = g++
CXXFLAGS = -std=c++20 -O3 -march=native -fopenmp -pthread -Wall -Wextra -s
LDFLAGS = -ldl

TARGET = build/axm-blender-cli
SRC = native/main.cpp native/scene.hpp native/pathtracer.hpp native/compositor.hpp native/scene_renderer.hpp native/ai_vision.hpp native/cad_ops.hpp native/dsl.hpp native/modifiers_v9.hpp

all: $(TARGET)

$(TARGET): $(SRC)
	@mkdir -p build outputs
	$(CXX) $(CXXFLAGS) native/main.cpp $(LDFLAGS) -o $(TARGET)
	@echo "Built $(TARGET) successfully."

clean:
	rm -rf build/*.o build/axm-blender-cli outputs/*

.PHONY: all clean
