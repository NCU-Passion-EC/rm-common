CC       ?= gcc
CPPFLAGS  = -I../algo -I../devices -I../utils -I../interfaces -I.
CFLAGS   ?= -std=c11 -Wall -Wextra -O2
LDFLAGS  ?=
LDLIBS    = -lm

TEST_TARGETS = crc_test motor_protocol_test remote_protocol_test pid_test arm_gravity_test
ifeq ($(OS),Windows_NT)
TEST_SUFFIX = .exe
endif

.PHONY: all test run sanitize clean

all: $(TEST_TARGETS)

crc_test: crc_test.o ../utils/crc_check.o
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

motor_protocol_test: motor_protocol_test.o ../devices/M3508.o ../devices/GM6020.o ../devices/DM4310.o
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

remote_protocol_test: remote_protocol_test.o ../devices/remote_data.o ../utils/crc_check.o
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

pid_test: main.o ../algo/pid.o
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

arm_gravity_test: arm_gravity_test.o ../algo/arm_gravity_compensation.o
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

%.o: %.c
	$(CC) $(CPPFLAGS) $(CFLAGS) -c -o $@ $<

test: $(TEST_TARGETS)
	@echo "=== crc_test ==="
	./crc_test$(TEST_SUFFIX)
	@echo "=== motor_protocol_test ==="
	./motor_protocol_test$(TEST_SUFFIX)
	@echo "=== remote_protocol_test ==="
	./remote_protocol_test$(TEST_SUFFIX)
	@echo "=== pid_test ==="
	./pid_test$(TEST_SUFFIX)
	@echo "=== arm_gravity_test ==="
	./arm_gravity_test$(TEST_SUFFIX)

run: test

sanitize:
	$(MAKE) clean
	$(MAKE) CFLAGS="-std=c11 -Wall -Wextra -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer" \
		LDFLAGS="-fsanitize=address,undefined" test

clean:
	$(RM) *.o ../algo/*.o ../devices/*.o ../utils/*.o \
		$(TEST_TARGETS) $(TEST_TARGETS:=.exe)
