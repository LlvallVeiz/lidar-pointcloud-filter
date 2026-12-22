CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra
SRC       = src/io.cpp src/scene.cpp src/filters.cpp src/ransac.cpp \
            src/clustering.cpp src/pipeline.cpp
OBJ       = $(SRC:.cpp=.o)

all: lidar_filter

lidar_filter: src/main.cpp $(OBJ)
	$(CXX) $(CXXFLAGS) -Isrc src/main.cpp $(OBJ) -o $@

src/%.o: src/%.cpp
	$(CXX) $(CXXFLAGS) -Isrc -c $< -o $@

tests/run_tests: tests/test_main.cpp $(OBJ)
	$(CXX) $(CXXFLAGS) -Isrc tests/test_main.cpp $(OBJ) -o $@

test: tests/run_tests
	./tests/run_tests

demo: lidar_filter
	./lidar_filter demo

preview: lidar_filter
	./lidar_filter demo --export-classified assets/classified.csv
	python3 tools/make_preview.py assets/classified.csv assets/preview.png

clean:
	rm -f $(OBJ) lidar_filter tests/run_tests assets/classified.csv

.PHONY: all test demo preview clean
