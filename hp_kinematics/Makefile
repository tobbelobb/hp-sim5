# The portable library has no link step. Exercise both supported languages.
HEADERS := $(wildcard include/*.h)
WARNINGS := -Wall -Wextra -Werror

.PHONY: check
check: build/test-c build/test-cpp
	./build/test-c
	./build/test-cpp

build/test-c: tests/portable.c $(HEADERS)
	mkdir -p build
	$(CC) $(CPPFLAGS) $(CFLAGS) $(WARNINGS) -std=c99 -Iinclude $< -lm -o $@

build/test-cpp: tests/portable.c $(HEADERS)
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(WARNINGS) -x c++ -std=c++17 -fno-exceptions -fno-rtti -Iinclude $< -lm -o $@

# Optional Python host bindings. Publish a complete shared object atomically
# so independent test workers cannot dlopen a partially written library.
.PHONY: bindings
bindings: build/hp_host.so

build/hp_host.so: bindings/host.c bindings/host.h include/spool_history.h include/hangprinter_homing.h Makefile
	mkdir -p build
	@set -e; temp="$@.$$$$"; trap 'rm -f "$$temp"' EXIT; \
	$(CC) $(CPPFLAGS) -O2 $(CFLAGS) $(WARNINGS) -Wno-unused-function -std=c99 -fPIC -shared \
		-Iinclude $< $(LDFLAGS) -lm -o "$$temp"; mv -f "$$temp" "$@"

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
