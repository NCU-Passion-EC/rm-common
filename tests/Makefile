# =============================================================================
#  SIL（软件在环）测试
# =============================================================================
#  源码在 Src/，头文件在 Inc/（测试框架本身）以及各模块的 Inc/。
#
#    make check      静态检查（分层边界 + 头文件自包含）+ 全部测试 —— 提交前跑这个
#    make test       只跑测试
#    make sanitize   ASan/UBSan 版本（CI 定时任务跑）
#    make check-list 看有哪些检查项
#    make clean
#
#  每个 *_test.c 是一个独立的可执行文件，对应一个模块域：
#    crc_test            CRC8/CRC16 双实现对拍
#    referee_test        裁判系统串口协议 + 流式解析
#    remote_test         DBUS / 图传 VT13 / 图传 0x0311
#    motor_test          M3508/M2006/GM6020/达妙 DM 系列
#    pid_test            PID（位置式/增量式/改进式）+ 闭环阶跃
#    arm_gravity_test    三关节重力补偿
#    user_lib_test       开方/斜坡/限幅/最小二乘
#    matrix_test         矩阵加减乘转置求逆
#
#  为什么不合并成一个可执行文件：不同模块的头文件里存在同名宏（比如 PI 的
#  精度就不一样），混在一个 TU 里会互相打架；分开链接可以让每个测试只看到它
#  真正需要的东西，失败时也能一眼定位到模块。
# =============================================================================

CC       ?= gcc
ROOT     := ..
SRCDIR   := Src

INC      := -I$(ROOT)/algorithm/Inc -I$(ROOT)/protocol/Inc -I$(ROOT)/utility/Inc \
            -I$(ROOT)/interface/Inc -I$(ROOT)/driver/Inc -IInc

# -Werror：主机侧编译不过，说明代码里有真问题（未使用变量、隐式截断等），
# 与其让它带着告警进仓，不如直接失败。板上编译（Keil）不受影响。
CFLAGS   ?= -std=c11 -Wall -Wextra -Werror -O2
LDFLAGS  ?=
LDLIBS   := -lm

# ---- 测试目标与各自的被测源码 ----------------------------------------------
TEST_TARGETS := crc_test referee_test remote_test motor_test \
                pid_test arm_gravity_test user_lib_test matrix_test

COMMON_SRC := $(SRCDIR)/test.c $(SRCDIR)/test_bus.c

crc_test_SRC          := $(ROOT)/utility/Src/crc_check.c \
                         $(ROOT)/protocol/Src/rm_referee_protocol.c
referee_test_SRC      := $(ROOT)/protocol/Src/rm_referee_protocol.c
remote_test_SRC       := $(ROOT)/protocol/Src/remote_data.c \
                         $(ROOT)/utility/Src/crc_check.c
motor_test_SRC        := $(ROOT)/protocol/Src/M3508.c $(ROOT)/protocol/Src/M2006.c \
                         $(ROOT)/protocol/Src/GM6020.c \
                         $(ROOT)/protocol/Src/DM4310.c $(ROOT)/protocol/Src/DM4340.c \
                         $(ROOT)/protocol/Src/DM8009.c
pid_test_SRC          := $(ROOT)/algorithm/Src/pid.c
arm_gravity_test_SRC  := $(ROOT)/algorithm/Src/arm_gravity_compensation.c
user_lib_test_SRC     := $(ROOT)/utility/Src/user_lib.c
matrix_test_SRC       := $(ROOT)/utility/Src/my_matrix.c

# ---- 需要单独检查的公共头文件（interface/ 依赖 CMSIS，主机上无法单独编译）----
HEADERS := user_lib.h crc_check.h my_matrix.h dwt_delay.h \
           pid.h controller.h kalman_filter.h QuaternionEKF.h arm_gravity_compensation.h \
           M3508.h M2006.h GM6020.h DM4310.h DM4340.h DM8009.h \
           remote_data.h rm_referee_protocol.h units.h

LAYERS := $(ROOT)/algorithm $(ROOT)/protocol $(ROOT)/driver $(ROOT)/utility

ifeq ($(OS),Windows_NT)
TEST_SUFFIX = .exe
endif

.PHONY: all test run check check-layout check-headers check-list sanitize ubsan clean

all: $(TEST_TARGETS)

# 展开成：crc_test: Src/crc_test.c $(crc_test_SRC) $(COMMON_SRC)
define TEST_RULE
$(1): $(SRCDIR)/$(1).c $$($(1)_SRC) $$(COMMON_SRC)
	$$(CC) $$(INC) $$(CFLAGS) $$(LDFLAGS) -o $$@ $$^ $$(LDLIBS)
endef

$(foreach t,$(TEST_TARGETS),$(eval $(call TEST_RULE,$(t))))

# ---- 跑测试 ----------------------------------------------------------------
# 某个 suite 失败不影响其它 suite 继续跑，最后统一汇总，
# 一次就能看到"是哪几个模块挂了"，不用反复重跑。
test: $(TEST_TARGETS)
	@fail=0; for t in $(TEST_TARGETS); do \
		echo "=== $$t ==="; \
		./$$t$(TEST_SUFFIX) || fail=1; \
	done; \
	if [ $$fail -ne 0 ]; then echo ""; echo "SIL FAILED"; exit 1; fi; \
	echo ""; echo "SIL PASSED ($(words $(TEST_TARGETS)) suites)"

run: test

# ---- 静态检查 --------------------------------------------------------------
# 把架构约定变成可执行的检查，而不是只写在文档里
check-layout:
	@echo "=== 分层边界检查 ==="
	@fail=0; \
	if grep -rnE '#include[[:space:]]*[<"]stm32[a-z0-9]*xx_hal\.h' $(LAYERS) $(SRCDIR) Inc; then \
		echo "  [x] 芯片 HAL 头文件只允许出现在 interface/Inc/mcu_hal.h"; fail=1; fi; \
	if grep -rn 'mcu_hal\.h' $(ROOT)/algorithm $(ROOT)/protocol $(ROOT)/utility; then \
		echo "  [x] mcu_hal.h 只允许被 driver/ 包含"; fail=1; fi; \
	if grep -rnE 'can_port\.h|mcu_core\.h|mcu_hal\.h' $(ROOT)/algorithm; then \
		echo "  [x] algorithm/ 不得依赖端口层"; fail=1; fi; \
	if grep -rnE 'mcu_core\.h|mcu_hal\.h' $(ROOT)/protocol; then \
		echo "  [x] protocol/ 不得依赖 MCU 适配层"; fail=1; fi; \
	if [ $$fail -ne 0 ]; then echo "FAIL: 分层边界被破坏"; exit 1; fi; \
	echo "OK: 分层边界完好"

# 每个公共头文件都必须能"单独包含"就编译通过：
# 漏 include、把依赖藏在别的头文件里、宏没定义就使用，这些错误在板上
# 往往表现为某个 .c 突然编不过，而在这里能立刻定位到是哪个头文件的问题。
check-headers:
	@echo "=== 头文件自包含检查 ==="
	@fail=0; for h in $(HEADERS); do \
		printf '#include "%s"\nint main(void) { return 0; }\n' "$$h" > .hdr_check.c; \
		if $(CC) $(INC) -std=c11 -Wall -Wextra -Werror -fsyntax-only .hdr_check.c 2>.hdr_check.log; then \
			:; \
		else \
			echo "  [x] $$h 无法单独编译："; sed 's/^/      /' .hdr_check.log | head -5; fail=1; \
		fi; \
	done; \
	rm -f .hdr_check.c .hdr_check.log; \
	if [ $$fail -ne 0 ]; then exit 1; fi; \
	echo "OK: $(words $(HEADERS)) 个公共头文件均可独立包含"

check-list:
	@echo "check-layout   分层边界（HAL 只在 interface，algorithm 不碰端口层）"
	@echo "check-headers  每个公共头文件可独立包含"
	@echo "test           $(words $(TEST_TARGETS)) 个测试套件"

check: check-layout check-headers test

# ---- 内存/未定义行为检查 ---------------------------------------------------
# 用 -O1 而不是 -O2：-O2 下 ASan 的部分越界可能被优化掉，报不出来。
sanitize:
	$(MAKE) clean
	$(MAKE) CFLAGS="-std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer" \
		LDFLAGS="-fsanitize=address,undefined" test

# 只开 UBSan：ASan 需要预留十几 TB 虚拟地址空间做影子内存，
# 在限制了 ulimit -v 的容器/沙箱里会直接起不来；UBSan 没有这个要求，
# 所以本地受限环境（以及不想装 clang 的机器）可以用这个目标做替代。
ubsan:
	$(MAKE) clean
	$(MAKE) CFLAGS="-std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=undefined -fno-sanitize-recover=all" \
		LDFLAGS="-fsanitize=undefined" test

clean:
	$(RM) $(TEST_TARGETS) $(TEST_TARGETS:=.exe) .hdr_check.c .hdr_check.log
