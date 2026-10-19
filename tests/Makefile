# SIL（软件在环）测试
# 源码在 Src/，头文件在 Inc/ 以及各模块的 Inc/ 目录
#
#   make check    分层检查 + 全部测试（提交前跑这个）
#   make test     只跑测试
#   make sanitize ASan/UBSan 版本

CC       ?= gcc
ROOT     := ..
CPPFLAGS  = -I$(ROOT)/algorithm/Inc -I$(ROOT)/protocol/Inc \
            -I$(ROOT)/utility/Inc -I$(ROOT)/interface/Inc -IInc
CFLAGS   ?= -std=c11 -Wall -Wextra -O2
LDFLAGS  ?=
LDLIBS    = -lm

TEST_TARGETS = crc_test motor_protocol_test remote_protocol_test pid_test arm_gravity_test
ifeq ($(OS),Windows_NT)
TEST_SUFFIX = .exe
endif

LAYERS = $(ROOT)/algorithm $(ROOT)/protocol $(ROOT)/driver $(ROOT)/utility

.PHONY: all test run check check-layout sanitize clean

all: $(TEST_TARGETS)

crc_test: Src/crc_test.c $(ROOT)/utility/Src/crc_check.c
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

motor_protocol_test: Src/motor_protocol_test.c \
		$(ROOT)/protocol/Src/M3508.c $(ROOT)/protocol/Src/GM6020.c $(ROOT)/protocol/Src/DM4310.c
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

remote_protocol_test: Src/remote_protocol_test.c \
		$(ROOT)/protocol/Src/remote_data.c $(ROOT)/utility/Src/crc_check.c
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

pid_test: Src/main.c $(ROOT)/algorithm/Src/pid.c
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

arm_gravity_test: Src/arm_gravity_test.c $(ROOT)/algorithm/Src/arm_gravity_compensation.c
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

# 把架构约定变成可执行的检查，而不是只写在文档里
check-layout:
	@echo "=== 分层检查 ==="
	@fail=0; \
	if grep -rnE '#include[[:space:]]*[<"]stm32[a-z0-9]*xx_hal\.h' $(LAYERS) Src Inc; then \
		echo "  [x] 芯片 HAL 头文件只允许出现在 interface/Inc/mcu_hal.h"; fail=1; fi; \
	if grep -rn 'mcu_hal.h' $(ROOT)/algorithm $(ROOT)/protocol $(ROOT)/utility; then \
		echo "  [x] mcu_hal.h 只允许被 driver/ 包含"; fail=1; fi; \
	if grep -rnE 'can_port\.h|mcu_core\.h|mcu_hal\.h' $(ROOT)/algorithm; then \
		echo "  [x] algorithm/ 不得依赖端口层"; fail=1; fi; \
	if grep -rnE 'mcu_core\.h|mcu_hal\.h' $(ROOT)/protocol; then \
		echo "  [x] protocol/ 不得依赖 MCU 适配层"; fail=1; fi; \
	if [ $$fail -ne 0 ]; then echo "FAIL: 分层边界被破坏"; exit 1; fi; \
	echo "OK: 分层边界完好"

check: check-layout test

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
	$(RM) $(TEST_TARGETS) $(TEST_TARGETS:=.exe)
