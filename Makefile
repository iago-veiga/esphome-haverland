# Decoder, controller and component tests on a PC (no ESP32 needed).
#   make test       build and run the tests
#   make fixtures   regenerate test/fixtures from captures/ (needs python3)

CXX ?= g++
CXXFLAGS = -std=c++17 -O1 -Wall -Wextra -Icomponents/haverland
LIB = components/haverland/marsan.cpp components/haverland/marsan.h
CTRL = components/haverland/controller.cpp components/haverland/controller.h
COMP = components/haverland/haverland.cpp components/haverland/haverland.h

build/test_marsan: test/test_marsan.cpp $(LIB)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) test/test_marsan.cpp components/haverland/marsan.cpp -o $@

build/test_controller: test/test_controller.cpp test/board.h $(LIB) $(CTRL)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) test/test_controller.cpp components/haverland/controller.cpp components/haverland/marsan.cpp -o $@

# The component itself, with stubs of ESP-IDF and ESPHome.
build/test_component: test/test_component.cpp test/board.h test/stubs/stubs.h $(LIB) $(CTRL) $(COMP)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -std=c++20 -Wno-volatile -Wno-unused-parameter -Wno-empty-body -Itest/stubs test/test_component.cpp components/haverland/haverland.cpp components/haverland/controller.cpp components/haverland/marsan.cpp -o $@

test: build/test_marsan build/test_controller build/test_component
	./build/test_marsan
	./build/test_controller
	./build/test_component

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
