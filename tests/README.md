# tests —— 主机侧 SIL 测试

不接板子、不接电机，`make check` 一条命令验证公共仓里所有"上板才发现就晚了"的逻辑。

```
tests/
├── Inc/
│   ├── test.h        测试框架（断言 / 用例 / 确定性随机数）
│   └── test_bus.h    假 CAN 总线声明
├── Src/
│   ├── test.c        框架实现
│   ├── test_bus.c    RM_Bus_Send() 的主机实现：把发出的帧录下来
│   └── *_test.c      各模块测试，每个都是一份独立可执行文件
└── Makefile
```

## 快速上手

```sh
make check          # 静态检查 + 全部测试（提交前跑这个）
make test           # 只跑测试
make check-layout   # 分层边界
make check-headers  # 头文件自包含
make ubsan          # UBSan 版本（受限容器里 ASan 起不来时用）
make sanitize       # ASan + UBSan（CI 定时任务用）
make clean
```

某个套件失败不会挡住其它套件，最后统一汇总：

```
[referee protocol (串口协议 + 流式解析)]
  FAIL  一字节一字节分片喂入
        Src/referee_test.c:491: frames_this_push == 1  实际 0 / 期望 1
referee protocol (串口协议 + 流式解析): FAILED (20 cases, 808 checks, 1 failures)
```

## 为什么这么设计

**一个模块一个可执行文件。** 不同模块的头文件里存在同名宏（`units.h` 的 `PI` 和 `user_lib.h` 的 `PI` 精度就不一样），塞进同一个编译单元会互相打架。分开链接既避开这个问题，也让失败信息直接指向模块。

**不重复实现被测逻辑。** 协议类测试都自带编码器（按协议字节图独立实现）和逐位 CRC 参考实现，用"自己组帧 → 被测代码解包 → 逐字段比对"的方式验证，而不是把实现抄一遍再自己跟自己比。

**断言写在语义上。** 少写 `CHECK(x == 1234)` 这种从当前输出抄下来的魔数，多写"上电位置为零""跨 8191→0 时累计角度连续""A·A⁻¹ = I""负载加倍力矩加倍"这类只要物理/数学正确就必须成立的命题。这样实现重构时测试不会变成负担，实现出错时测试一定会响。

**故障路径和正常路径一样重要。** 串口和 CAN 上真正折磨人的是半帧、连帧、噪声、假帧头、坏 CRC、缓冲区塞满，所以每个解析类套件都有一组"必须被拒绝"的用例，外加一轮固定种子的随机 fuzz。

**确定性。** 随机数用自带的 xorshift32 并固定种子，不用 `rand()`——`rand()` 的序列随 libc 变，出了偶发问题没法复现。整套测试不读时钟、不读环境变量、不联网。

## 怎么加一个用例

```c
static void case_my_thing(void)
{
    /* 准备 */

    CHECK_INT(got, want);            /* 整数/枚举/指针 */
    CHECK_NEAR(got_f, want_f, 1e-4); /* 浮点，容差写清单位与量级 */
    CHECK_MEM(buf, expect, 8U);      /* 字节级比对 */
    CHECK(cond);                     /* 其它布尔条件 */
}

int main(void)
{
    TEST_SUITE("my module");                 /* 只写一次 */

    TEST_CASE("用例名（中文，读日志的人能看懂）") { case_my_thing(); }

    return TEST_DONE();                      /* 汇总 + 决定退出码 */
}
```

加一个新的测试文件时，在 `Makefile` 顶部做两件事（`TEST_TARGETS` 一行列表 + 一行源码映射，
两者都要写在 `$(foreach ...)` 之前）：

```make
TEST_TARGETS := crc_test ... my_test
my_test_SRC  := $(ROOT)/xxx/Src/my_module.c
```

编译选项是 `-std=c11 -Wall -Wextra -Werror`：主机侧编不过说明代码里有真问题，别用 `#pragma` 压掉告警。

## 覆盖范围与边界

覆盖：字节协议、量纲换算、边界/饱和、多圈累计、流式解析与错误恢复、控制算法数值行为、矩阵运算。

不覆盖（也没打算覆盖）：中断延迟、CAN 仲裁、DMA 时序、传感器噪声、温升、供电压降、机械负载、急停链路。通过 SIL 不等于整车可以上电，硬件验证要在有急停条件的台架上单独做。
