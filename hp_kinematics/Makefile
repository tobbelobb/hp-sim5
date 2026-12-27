# Exercise the numerical headers and the optional calibration sources in both languages.
HEADERS := $(wildcard include/*.h)
WARNINGS := -Wall -Wextra -Werror
CAL_SOURCES := calibration/edge_force.c calibration/spool_probe.c
CAL_OBJECTS := $(patsubst calibration/%.c,build/%.o,$(CAL_SOURCES))

.PHONY: check
check: build/test-c build/test-cpp build/calibration-c build/calibration-cpp
	./build/test-c
	./build/test-cpp
	./build/calibration-c
	./build/calibration-cpp

build/test-c: tests/portable.c $(HEADERS)
	mkdir -p build
	$(CC) $(CPPFLAGS) $(CFLAGS) $(WARNINGS) -std=c99 -Iinclude $< -lm -o $@

build/test-cpp: tests/portable.c $(HEADERS)
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(WARNINGS) -x c++ -std=c++17 -fno-exceptions -fno-rtti -Iinclude $< -lm -o $@

# Publish complete host objects atomically. Workers may start on a fresh checkout together.
publish = set -e; temp="$@.$$$$"; trap 'rm -f "$$temp"' EXIT

build/%.o: calibration/%.c calibration/calibration.h Makefile
	mkdir -p build
	@$(publish); $(CC) $(CPPFLAGS) -O2 $(CFLAGS) $(WARNINGS) -std=c99 -fPIC -c $< -o "$$temp"; mv -f "$$temp" "$@"

build/calibration-c: tests/calibration.c $(CAL_OBJECTS)
	mkdir -p build
	$(CC) $(CPPFLAGS) $(CFLAGS) $(WARNINGS) -std=c99 -Icalibration $^ -lm -o $@

build/calibration-cpp: tests/calibration.c $(CAL_SOURCES) calibration/calibration.h
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(WARNINGS) -x c++ -std=c++17 -fno-exceptions -fno-rtti -Icalibration $< $(CAL_SOURCES) -lm -o $@

# Optional host bindings. CFFI reads the same public declarations as the C adapter.
.PHONY: bindings calibration-node
bindings: build/hp_host.so build/calibration.cdef

build/calibration.cdef: calibration/calibration.h Makefile
	mkdir -p build
	@$(publish); $(CC) -E -P -x c $< -o "$$temp"; mv -f "$$temp" "$@"

build/hp_host.so: bindings/host.c bindings/host.h include/spool_history.h include/hangprinter_homing.h $(CAL_OBJECTS) Makefile
	mkdir -p build
	@$(publish); \
	$(CC) $(CPPFLAGS) -O2 $(CFLAGS) $(WARNINGS) -Wno-unused-function -std=c99 -fPIC -shared \
		-Iinclude $< $(CAL_OBJECTS) $(LDFLAGS) -lm -o "$$temp"; mv -f "$$temp" "$@"

NODE_INCLUDE ?= $(shell node -p "require('node:path').resolve(process.execPath, '../../include/node')")
calibration-node: build/hp_calibration.node

build/hp_calibration.node: bindings/node.c $(CAL_OBJECTS) Makefile
	mkdir -p build
	@$(publish); \
	$(CC) $(CPPFLAGS) -O2 $(CFLAGS) $(WARNINGS) -std=c99 -fPIC -shared -I"$(NODE_INCLUDE)" \
		-Icalibration $< $(CAL_OBJECTS) $(LDFLAGS) -lm -o "$$temp"; mv -f "$$temp" "$@"

# Compile Flex once for both development drivers. The dependency files also
# track changes to the portable headers and the included forward solver.
FLEX := dev/flex
FWD := dev/forward
FLEX_OBJECTS := $(addprefix build/,flex.o flex_qp.o flex_tikhonov.o)
DEV_CXX := $(CXX) $(CPPFLAGS) -O2 $(CXXFLAGS) -std=c++20 -I$(FLEX) -MMD -MP

.PHONY: flex forward comparisons
flex: $(FLEX)/build/test_driver $(FLEX)/build/swivel_driver
forward: $(FWD)/build/test_forward_driver $(FWD)/build/solver_quadratic
comparisons: forward $(FWD)/build/solver_pott $(FWD)/build/solver_nice

build/%.o: $(FLEX)/%.cpp
	mkdir -p $(@D)
	$(DEV_CXX) -c $< -o $@

$(FLEX)/build/test_driver: $(FLEX)/test_driver.cpp $(FLEX_OBJECTS)
	mkdir -p $(@D)
	$(DEV_CXX) $< $(FLEX_OBJECTS) -o $@

$(FLEX)/build/swivel_driver: $(FLEX)/swivel_driver.c include/swivel_pulley.h
	mkdir -p $(@D)
	$(CC) $(CPPFLAGS) -O2 $(CFLAGS) -std=c99 $< -lm -o $@

$(FWD)/build/test_forward_driver: $(FWD)/test_forward_driver.cpp $(FLEX_OBJECTS)
	mkdir -p $(@D)
	$(DEV_CXX) $< $(FLEX_OBJECTS) -o $@

$(FWD)/build/solver_pott: $(FWD)/motorstepstocartesiantest.cpp
$(FWD)/build/solver_nice: $(FWD)/motorstepstocartesiantest_nice.cpp
$(FWD)/build/solver_quadratic: $(FWD)/motorstepstocartesiantest_quadratic.cpp
$(FWD)/build/solver_pott $(FWD)/build/solver_nice $(FWD)/build/solver_quadratic: $(FLEX_OBJECTS)
	mkdir -p $(@D)
	$(DEV_CXX) -DRUN_DATASET_CLI $(filter %.cpp,$^) $(FLEX_OBJECTS) -o $@

-include $(wildcard build/*.d $(FLEX)/build/*.d $(FWD)/build/*.d)
