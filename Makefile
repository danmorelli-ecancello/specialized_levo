ARDUINO_CLI ?= arduino-cli
FQBN ?= esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=fatflash,PSRAM=opi,CDCOnBoot=cdc
PORT ?= /dev/ttyACM0

.PHONY: all compile load

all: compile load

compile:
	$(ARDUINO_CLI) compile --fqbn "$(FQBN)" .

load:
	$(ARDUINO_CLI) upload --fqbn "$(FQBN)" --port "$(PORT)" .
