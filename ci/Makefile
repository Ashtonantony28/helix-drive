# Static analysis and coverage gates. Run from the repo root: make -C ci <target>
ROOT := $(abspath ..)
LIB := $(ROOT)/firmware/lib/drivectl
APP := $(ROOT)/firmware/app/src
BUILD := $(ROOT)/build
CPPCHECK_FLAGS := --std=c11 --enable=warning,style,performance,portability --inconclusive --error-exitcode=1 \
	--suppressions-list=$(ROOT)/ci/misra-suppressions.txt --cppcheck-build-dir=$(BUILD)/cppcheck \
	--template='{file}:{line}: {severity}: {id}: {message}'

ZEPHYR_PLATFORMS := -p native_sim/native/64 -p mps2/an521/cpu0 -p mps3/corstone300/an547
COV_LINES := 95
COV_BRANCHES := 80

.PHONY: analysis misra cppcheck-app clang-tidy warnings coverage ztest

analysis: misra cppcheck-app clang-tidy warnings

misra:
	mkdir -p $(BUILD)/cppcheck
	cppcheck $(CPPCHECK_FLAGS) --addon=misra -I $(LIB)/include $(LIB)/src $(APP)/frame.c

# Zephyr glue: general checks with the generated Zephyr include paths from the HIL build's compile database.
cppcheck-app:
	mkdir -p $(BUILD)/cppcheck-app
	cppcheck --std=c11 --enable=warning,performance,portability --error-exitcode=1 \
		--suppress=missingIncludeSystem --suppress=missingInclude --suppress=unknownMacro \
		--cppcheck-build-dir=$(BUILD)/cppcheck-app -I $(LIB)/include -I $(APP) $(APP)

# Annex K (memcpy_s) does not exist in picolibc/newlib, so the "insecure API" check is disabled; bounds are
# checked explicitly in frame.c.
clang-tidy:
	clang-tidy --quiet --warnings-as-errors='*' \
		--checks='-*,bugprone-*,cert-*,clang-analyzer-*,-bugprone-easily-swappable-parameters,-cert-err33-c,-bugprone-reserved-identifier,-cert-dcl37-c,-cert-dcl51-cpp,-clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling' \
		$(LIB)/src/*.c $(APP)/frame.c -- -std=c11 -I $(LIB)/include -I $(APP)

# Host build of the library with the strict warning set (also done by the ctypes SIL build).
warnings:
	cmake -S $(LIB) -B $(BUILD)/host-warn -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCMAKE_C_COMPILER=clang >/dev/null
	ninja -C $(BUILD)/host-warn

# ztest suites on the host and both emulated Cortex-M boards (QEMU).
ztest:
	cd $(ROOT) && west twister -T firmware/tests $(ZEPHYR_PLATFORMS) --outdir $(BUILD)/twister

# Line/branch coverage of the control library + link codec from the native_sim ztest run (gate: lines >= 95 %,
# branches >= 80 %).
coverage:
	cd $(ROOT) && west twister -T firmware/tests -p native_sim/native/64 --coverage --coverage-tool gcovr \
		--outdir $(BUILD)/twister-cov
	cd $(ROOT) && gcovr -r . --filter 'firmware/lib/drivectl/src/' --filter 'firmware/app/src/frame.c' \
		--gcov-ignore-errors=no_working_dir_found --fail-under-line $(COV_LINES) \
		--fail-under-branch $(COV_BRANCHES) --txt-metric branch -s \
		--html-details $(BUILD)/coverage.html $(BUILD)/twister-cov/native_sim_native_64
