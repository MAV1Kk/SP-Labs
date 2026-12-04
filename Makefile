IMAGE ?= stm32c0-wokwi-build:local
BUILD_ID ?= sealslope-lab3-r1

.DEFAULT_GOAL := build
.PHONY: image build build-bare clean

image:
	docker build -t $(IMAGE) docker

build: qp

build-bare: image
	docker run --rm -v "$(CURDIR):/workspace" -w /workspace \
		--user "$(shell id -u):$(shell id -g)" $(IMAGE) \
		make -C firmware all BUILD_ID="$(BUILD_ID)"
	python3 tools/seed_journal.py firmware/build/firmware.hex firmware/build/wokwi-blank.hex

clean:
	$(MAKE) -C firmware clean BUILD_DIR="$(QP_OUT)"

HOST_CC ?= cc
HOSTFLAGS ?= -O1 -g -std=c11 -Wall -Wextra -Werror
HOST_INCLUDES = -Ifirmware/App -Ifirmware/Devices
HOST_SOURCES = tests/sensors_test.c firmware/App/inputs.c firmware/App/pressure_cycle.c firmware/Devices/bmp180.c
HOST_HEADERS = $(wildcard firmware/App/*.h firmware/Devices/*.h)
TEST_DIR = build-host

.PHONY: test sanitize check-layers

test: check-layers $(TEST_DIR)/sensors_test $(TEST_DIR)/product_test $(TEST_DIR)/product_async_test
	$(TEST_DIR)/sensors_test
	$(TEST_DIR)/product_test
	$(TEST_DIR)/product_async_test

sanitize: check-layers $(TEST_DIR)/sensors_test_sanitized $(TEST_DIR)/product_test_sanitized $(TEST_DIR)/product_async_test_sanitized
	$(TEST_DIR)/sensors_test_sanitized
	$(TEST_DIR)/product_test_sanitized
	$(TEST_DIR)/product_async_test_sanitized

check-layers:
	@if grep -En '^[[:space:]]*#[[:space:]]*include.*(stm32|\<main\.h\>)' firmware/App/*.[ch] firmware/Devices/*.[ch]; then exit 1; fi
	@if grep -En '^[[:space:]]*#[[:space:]]*include.*(board_io|pressure_cycle|sensor_check|inputs\.h)' firmware/Devices/*.[ch]; then exit 1; fi

$(TEST_DIR)/sensors_test: $(HOST_SOURCES) $(HOST_HEADERS) Makefile
	mkdir -p $(TEST_DIR)
	$(HOST_CC) $(HOSTFLAGS) $(HOST_INCLUDES) $(HOST_SOURCES) -o $@

$(TEST_DIR)/sensors_test_sanitized: $(HOST_SOURCES) $(HOST_HEADERS) Makefile
	mkdir -p $(TEST_DIR)
	$(HOST_CC) $(HOSTFLAGS) -fsanitize=address,undefined $(HOST_INCLUDES) $(HOST_SOURCES) -o $@

PRODUCT_SOURCES = tests/product_test.c firmware/App/trial.c firmware/App/journal.c


$(TEST_DIR)/product_test: $(PRODUCT_SOURCES) $(HOST_HEADERS) Makefile
	mkdir -p $(TEST_DIR)
	$(HOST_CC) $(HOSTFLAGS) $(HOST_INCLUDES) $(PRODUCT_SOURCES) -o $@

$(TEST_DIR)/product_test_sanitized: $(PRODUCT_SOURCES) $(HOST_HEADERS) Makefile
	mkdir -p $(TEST_DIR)
	$(HOST_CC) $(HOSTFLAGS) -fsanitize=address,undefined $(HOST_INCLUDES) $(PRODUCT_SOURCES) -o $@

$(TEST_DIR)/product_async_test: $(PRODUCT_SOURCES) $(HOST_HEADERS) Makefile
	mkdir -p $(TEST_DIR)
	$(HOST_CC) $(HOSTFLAGS) -DSEAL_QP $(HOST_INCLUDES) $(PRODUCT_SOURCES) -o $@

$(TEST_DIR)/product_async_test_sanitized: $(PRODUCT_SOURCES) $(HOST_HEADERS) Makefile
	mkdir -p $(TEST_DIR)
	$(HOST_CC) $(HOSTFLAGS) -DSEAL_QP -fsanitize=address,undefined $(HOST_INCLUDES) $(PRODUCT_SOURCES) -o $@

TICK_HZ ?= 1000
HEAP_TEST ?= 0
STACK_CHECK ?= 2
EXPERIMENT ?= 0
RTOS_OUT ?= build-rtos-$(TICK_HZ)-$(HEAP_TEST)-$(STACK_CHECK)-$(EXPERIMENT)
.PHONY: rtos

rtos: image
	docker run --rm -v "$(CURDIR):/workspace" -w /workspace \
		--user "$(shell id -u):$(shell id -g)" $(IMAGE) \
		make -C firmware all SCHEDULER=rtos BUILD_DIR="$(RTOS_OUT)" BUILD_ID=sealslope-lab4-$(TICK_HZ) TICK_HZ="$(TICK_HZ)" HEAP_TEST="$(HEAP_TEST)" STACK_CHECK="$(STACK_CHECK)" EXPERIMENT="$(EXPERIMENT)"
	python3 tools/seed_journal.py firmware/$(RTOS_OUT)/firmware.hex firmware/$(RTOS_OUT)/wokwi-blank.hex

QP_PROBE ?= 0
QP_DIAG ?= 0
QP_MUTEX ?= 0
QP_PROFILE = $(if $(filter 1,$(QP_MUTEX)),-mutex)
QP_OUT ?= build-qp-$(TICK_HZ)-$(QP_PROBE)-$(QP_DIAG)-$(STACK_CHECK)$(QP_PROFILE)
.PHONY: qp

qp: image
	docker run --rm -v "$(CURDIR):/workspace" -w /workspace \
		--user "$(shell id -u):$(shell id -g)" $(IMAGE) \
		make -C firmware all SCHEDULER=qp BUILD_DIR="$(QP_OUT)" BUILD_ID=sealslope-lab5-$(TICK_HZ) TICK_HZ="$(TICK_HZ)" QP_PROBE="$(QP_PROBE)" QP_DIAG="$(QP_DIAG)" QP_MUTEX="$(QP_MUTEX)" STACK_CHECK="$(STACK_CHECK)"
	python3 tools/seed_journal.py firmware/$(QP_OUT)/firmware.hex firmware/$(QP_OUT)/wokwi-blank.hex
