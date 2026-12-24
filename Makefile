# Decoder and controller tests on a PC (no ESP32 needed).
#   make test       build and run the tests
#   make fixtures   regenerate test/fixtures from captures/ (needs python3)

CXX ?= g++
CXXFLAGS = -std=c++17 -O1 -Wall -Wextra -Icomponents/haverland
LIB = components/haverland/marsan.cpp components/haverland/marsan.h
CTRL = components/haverland/controller.cpp components/haverland/controller.h

build/test_marsan: test/test_marsan.cpp $(LIB)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) test/test_marsan.cpp components/haverland/marsan.cpp -o $@

build/test_controller: test/test_controller.cpp test/board.h $(LIB) $(CTRL)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) test/test_controller.cpp components/haverland/controller.cpp components/haverland/marsan.cpp -o $@

test: build/test_marsan build/test_controller
	./build/test_marsan
	./build/test_controller

fixtures:
	@mkdir -p test/fixtures
	@grep -v '^#' test/captures.txt | while read f c; do \
	  [ -n "$$f" ] || continue; \
	  python3 test/frames_from_sr.py captures/$$f $$c > test/fixtures/$${f%.sr}.txt || exit 1; \
	  echo "  $$f"; \
	done

clean:
	rm -rf build

.PHONY: test fixtures clean
