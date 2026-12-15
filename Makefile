CXX ?= c++
CXXFLAGS ?= -std=c++20 -O2 -Wall -Wextra -Werror
.PHONY: all test demo data clean benchmark
all: build/demo
build:
	mkdir -p build
build/demo: main.cpp $(wildcard *.hpp) | build
	$(CXX) $(CXXFLAGS) main.cpp -o $@
build/test: test.cpp $(wildcard *.hpp) | build
	$(CXX) $(CXXFLAGS) test.cpp -o $@
build/bench: bench.cpp $(wildcard *.hpp) | build
	$(CXX) $(CXXFLAGS) bench.cpp -o $@
test: build/test
	./build/test
demo: build/demo
	./build/demo < sample.txt
data: build/demo
	python3 scripts/export-demo.py
benchmark: build/bench
	./build/bench
clean:
	rm -rf build
