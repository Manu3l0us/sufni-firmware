# Runs firmware logic on a PC with fake hardware. Needs only make and GCC 12 or newer.
#   make -C tests/host
#   make -C tests/host SANITIZE=address,undefined   (also finds memory errors; needs libasan and libubsan)
ROOT := ../..
OUT  ?= out
SANITIZE ?=
CC   := gcc

SRCS := $(wildcard *.c) fakes/fakes.c \
	$(ROOT)/src/sensor/travel/linear.c \
	$(ROOT)/src/sensor/travel/rotational.c \
	$(ROOT)/src/sensor/gps/gps_sensor.c \
	$(ROOT)/src/sensor/gps/lc76g.c \
	$(ROOT)/src/sensor/gps/nmea_util.c \
	$(ROOT)/src/sensor/imu/imu_sensor.c \
	$(ROOT)/src/sensor/imu/lsm6dso.c \
	$(ROOT)/src/util/config.c \
	$(ROOT)/src/fw/calibration_storage.c \
	$(ROOT)/src/fw/data_acquisition.c \
	$(ROOT)/src/fw/data_storage.c \
	$(ROOT)/src/fw/storage_queue.c \
	$(ROOT)/src/rtc/clock_save.c \
	$(ROOT)/src/rtc/ds3231.c \
	$(ROOT)/src/fw/sst.c \
	$(ROOT)/src/fw/sst_index.c \
	$(ROOT)/src/fw/calibration_flow.c \
	$(ROOT)/external/pico-as5600/as5600.c \
	$(ROOT)/external/lwgps/lwgps/src/lwgps/lwgps.c

# Sensor setup under test: AS5600 fork, linear shock, LSM6DSO fork IMU.
DEFS := -DNDEBUG -DSHOCK_LINEAR -DIMU_FORK=IMU_LSM6DSO -DGPS_IRQ=UART0_IRQ

# src/net resolves the firmware's "../fw/..." includes. Uninitialised variables get a fixed pattern so that bugs
# reading them give the same result every time.
CFLAGS := -std=gnu11 -g -O1 -Wall -Wextra -Wno-unused-parameter -Wno-unused-but-set-variable -Wno-unterminated-string-initialization -ftrivial-auto-var-init=pattern \
	$(if $(SANITIZE),-fsanitize=$(SANITIZE) -fno-sanitize-recover=all) $(DEFS) \
	-Ifakes -I$(ROOT)/src/net -I$(ROOT)/external/pico-as5600/include \
	-I$(ROOT)/external/lwgps/lwgps/src/include -I$(ROOT)/src/sensor/gps

.PHONY: test clean
test: $(OUT)/host_tests
	./$<

$(OUT)/host_tests: $(SRCS) $(wildcard *.h fakes/*.h fakes/*/*.h $(ROOT)/src/*/*.h $(ROOT)/src/*/*/*.h) Makefile
	mkdir -p $(OUT)
	$(CC) $(CFLAGS) $(SRCS) -lm -pthread -o $@

clean:
	rm -rf $(OUT)
