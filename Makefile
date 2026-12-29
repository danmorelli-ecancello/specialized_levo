ARDUINO_CLI ?= arduino-cli
FQBN ?= esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=fatflash,PSRAM=opi,CDCOnBoot=cdc
PORT ?= /dev/ttyACM0
BUILD_DIR ?= .build
SOURCES := $(wildcard *.ino *.cpp *.h)
FQBN_STAMP := $(BUILD_DIR)/.compile-$(subst :,_,$(subst ,,_,$(FQBN))).stamp

.PHONY: all compile load clean

all: compile load

compile: $(FQBN_STAMP)

$(FQBN_STAMP): $(SOURCES) Makefile
	mkdir -p "$(BUILD_DIR)"
	$(ARDUINO_CLI) compile --fqbn "$(FQBN)" --build-path "$(BUILD_DIR)" .
	touch "$@"

load:
	$(ARDUINO_CLI) upload --fqbn "$(FQBN)" --port "$(PORT)" --input-dir "$(BUILD_DIR)"

clean:
	rm -rf -- "$(BUILD_DIR)"
