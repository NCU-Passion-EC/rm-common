# rm-common

`rm-common` 是多台机器人共用的嵌入式控制子仓，提供可复用的控制算法、设备协议、传感器驱动、CRC 校验和 IMU 姿态解算。上层主仓负责目标机器的工程组织、板级 HAL、任务调度和安全策略，本仓只提供可移植的业务逻辑与协议实现。

## 分层

按"这行代码离硬件有多远"划成五层。判据只有三条：

1. **直接访问外设（SPI/GPIO/寄存器）** → `driver/`
2. **只处理字节帧、报文字段和设备状态** → `protocol/`
3. **只做数值计算，不关心数据从哪来** → `algorithm/`

`utility/` 放没有业务含义的通用件，`interface/` 只放声明。

```
        tests/  （主机端，只读各层，不参与固件构建）
           │
   ┌───────┼────────┐
   ▼       ▼        ▼
algorithm/ protocol/ driver/
   │       │        │
   └───────┴────────┴──► interface/  ← 声明在这，实现由主仓提供
           │                 ├─ can_port.h   总线抽象
           └─────────────►   ├─ mcu_core.h   CMSIS 器件定义
                             └─ mcu_hal.h    HAL 适配（只有 driver 能用）
```

### 层间约束

| 层 | 允许包含 | 禁止包含 |
| --- | --- | --- |
| `algorithm/` | C 标准库、`utility/`、CMSIS-DSP | `can_port.h`、`mcu_*.h`、任何 HAL |
| `protocol/` | C 标准库、`utility/`、`interface/Inc/can_port.h` | `mcu_*.h`、任何 HAL |
| `driver/` | C 标准库、`interface/Inc/mcu_hal.h` | `can_port.h`（驱动不认识总线抽象） |
| `utility/` | C 标准库、`interface/Inc/mcu_core.h` | `can_port.h`、`mcu_hal.h` |
| `interface/` | 头文件声明 | 实现 |

这些约束不是写在文档里就算数，`make check-layout` 会逐条 grep 检查，CI 每次都会跑。

## 目录结构

每个模块内部统一分成 `Inc/`（对外头文件）和 `Src/`（实现），模块名用单数、不用缩写：

```
rm-common/
├── algorithm/   Inc/ pid.h  controller.h  arm_gravity_compensation.h
│                     kalman_filter.h  QuaternionEKF.h
│                Src/ 与 Inc 一一对应
├── driver/      Inc/ BMI088driver.h  BMI088Middleware.h  BMI088reg.h
│                Src/ BMI088driver.c  BMI088Middleware.c
├── protocol/    Inc/ DM4310.h DM4340.h DM8009.h GM6020.h M2006.h M3508.h
│                     remote_data.h  units.h
│                Src/ 与 Inc 一一对应
├── interface/   Inc/ can_port.h  mcu_core.h  mcu_hal.h
│                Src/ （空，实现由主仓提供）
├── utility/     Inc/ crc_check.h  dwt_delay.h  user_lib.h
│                Src/ 与 Inc 一一对应
└── tests/       Inc/ test.h  test_bus.h（测试框架 / 假总线）
                 Src/ 各 SIL 测试程序
                 Makefile
```

`tests/` 只在主机上编译，永远不参与固件构建。

| 模块 | 主要内容 | 是否依赖具体硬件 |
| --- | --- | --- |
| `algorithm/` | PID、模糊 PID 控制器、机械臂重力补偿、卡尔曼滤波、四元数 EKF | 否（纯计算，例外见「已知债务」） |
| `driver/` | BMI088 六轴 IMU 驱动与 SPI/GPIO 中间件 | 是，唯一允许使用 HAL 的层 |
| `protocol/` | M3508、M2006、GM6020、DM 系列电机协议，DR16/VT13 遥控器解析，单位定义 | 通过 `can_port.h`，不碰 HAL |
| `interface/` | 总线抽象、芯片适配层 | 由主仓实现或选择芯片族 |
| `utility/` | CRC、DWT 计时、通用数学函数 | 仅 CMSIS 内核定义 |
| `tests/` | 主机端 SIL 测试 | 否 |

主仓把各层的 `Inc/` 加入 include 路径即可，源码里一律写 `#include "pid.h"`，不写 `#include "algorithm/pid.h"`：

```sh
-Irm-common/algorithm/Inc -Irm-common/protocol/Inc -Irm-common/driver/Inc \
-Irm-common/utility/Inc -Irm-common/interface/Inc
```

### 为什么电机在 `protocol/` 而不是 `driver/`

`M3508.c`、`GM6020.c` 这些文件里没有一行 HAL 调用——它们只把物理量打包成 8 字节帧，交给 `RM_Bus_Send()` 发出去，再把反馈帧解包回结构体。这是**协议**，换成 FDCAN 只是一个实现文件的差别。

`BMI088Middleware.c` 是另一回事：它直接操作 `GPIO_PIN_x`、`SPI_HandleTypeDef`、`SysTick`，换个板子就得改。这才是**驱动**。

判据是"碰不碰外设"，不是"听起来像不像驱动"。

## 集成约束

- 主仓通过 Git submodule、`git subtree` 或锁定 commit 的清单引入本仓，不复制源码维护第二份。
- 主仓实现 `RM_Bus_Send(void *handle, uint16_t std_id, const uint8_t data[8])`，将标准 CAN ID 和 8 字节负载转发到 F4 CAN 或 H7 FDCAN。
- `protocol/` 不能直接依赖 FreeRTOS、HAL 或具体板卡句柄。
- 升级 `rm-common` 时固定到完整 commit SHA，并在主仓 CI 中重新编译所有控制板。
- 接收外部长度可变的串口或图传数据时，必须保留并传入真实缓冲区长度；解析器不负责处理 DMA 未完成的数据。

## 芯片适配层

业务代码不直接包含 `stm32f4xx_hal.h` 之类的芯片头文件。`interface/Inc/` 里只有两个入口：

| 头文件 | 内容 | 谁可以用 |
| --- | --- | --- |
| `mcu_core.h` | CMSIS 器件头（`stm32f4xx.h` / `stm32h7xx.h`），给出 `DWT`、`CoreDebug`、`SystemCoreClock`、`NVIC` | 所有层，只要不引入 HAL |
| `mcu_hal.h` | 在 `mcu_core.h` 之上再引 `stm32f4xx_hal.h` / `stm32h7xx_hal.h` | **只有 `driver/`** |

芯片族由主仓在编译选项里二选一，不定义时按 `__has_include` 自动探测，两个都找不到才编译期报错：

```
-DRM_MCU_STM32F4   # -> stm32f4xx.h / stm32f4xx_hal.h
-DRM_MCU_STM32H7   # -> stm32h7xx.h / stm32h7xx_hal.h
```

| 位置 | 做法 |
| --- | --- |
| `utility/Src/dwt_delay.c` | 只包含 `mcu_core.h`；内核频率由主仓通过 `DWT_Init(cpu_freq_hz)` 注入 |
| `driver/Src/BMI088Middleware.c` | 包含 `mcu_hal.h`；SPI 句柄与片选引脚是 `#ifndef` 默认值，主仓用 `-D` 覆盖 |

`SystemCoreClock` 不是 F4 专属变量：CMSIS 在 `system_<family>.c` 里为每个 STM32 系列定义了同名变量，H7 工程同样可用。真正需要隔离的是**头文件家族**和**外设句柄**，而不是这个变量。

主仓编译公共仓时需要：

- 在 include 路径中加入 `interface/Inc/`；
- 定义 `RM_MCU_STM32F4` 或 `RM_MCU_STM32H7` 之一；
- 初始化时调用 `DWT_Init(SystemCoreClock)`，不要再用无参版本。

### 已知债务

`algorithm/Src/kalman_filter.c` 仍然包含 `FreeRTOS.h` 并通过 `pvPortMalloc` 申请矩阵内存，这是 `algorithm/` 目前唯一一处平台依赖。后续可改为由主仓注入的分配器（与 `can_port.h` 同样的模式），届时 `algorithm/` 就能在纯主机环境下编译。

## SIL 测试

SIL 在主机上执行，不连接 MCU、电机或整车电源。它优先验证最容易在多仓复用时出错的字节协议、数值换算、边界条件和算法响应。

### 测试分层

每个 `*_test.c` 是一个独立可执行文件，对应一个模块域，合计 8 个套件、约 5400 条断言：

| 测试 | 覆盖内容 |
| --- | --- |
| `crc_test` | CRC8/CRC16 与逐位参考实现对拍、两套实现互相比对、追加/验证、单 bit 篡改、非法长度 |
| `referee_test` | 裁判系统 32 条命令码组帧/解包全量回归、命令码表与结构体尺寸交叉校验、流式解析（分片/连帧/前导噪声/数据段含 0xA5/坏 CRC/超长帧/缓冲溢出）、0x0301 位域布局、数据新鲜度与毫秒回绕 |
| `remote_test` | DR16 通道/死区/16 键位图、新遥控器独有字段清零、VT13 四键优先级、0x0311 关节角度、混流不错位（0x0310 内埋合法假帧头）、噪声 fuzz |
| `motor_test` | M3508/M2006/GM6020 电流帧线序与限幅、扭矩闭环、上下电零点、跨 8191→0 的多圈连续性、DM 系列 MIT 指令-反馈闭环与命令字节 |
| `pid_test` | P/I/D 单步对拍（含微分一阶低通）、积分限幅与退饱和、死区与异常误差保护、增量式、改进式前馈与"微分作用于测量"、闭环阶跃指标 |
| `arm_gravity_test` | 手算姿态值、随机网格与参考模型对拍、对负载线性可叠加、三连杆全竖直时力矩为零、翻转 180° 反号、`init_angle` 与零点一致 |
| `user_lib_test` | 快速开方精度与边界、斜坡速率与限幅、逐点限幅/死区/角度折叠、最小二乘拟合斜率与平滑 |
| `matrix_test` | 加、减、乘、转置与尺寸检查、转置两次还原、1~4 阶求逆后 A·A⁻¹ = I、奇异矩阵与非方阵拒绝 |

`referee_test`、`remote_test`、`motor_test` 是跨机器复用的回归基础。电机控制器、遥控器字段、图传链路或 CAN 抽象接口发生变更时，必须先让这些测试通过，再更新上层机器人工程。

### 静态检查

除了跑测试，`make check` 还做两件事：

- `make check-layout`：分层边界（HAL 头文件只能出现在 `interface/`，`algorithm/` 不得依赖端口层）。
- `make check-headers`：18 个公共头文件逐个单独包含编译，确保没有"靠别的头文件顺带引入"的隐藏依赖。

### 运行方法

需要 GCC/Clang、GNU Make 和数学库。Windows 下可在 Git Bash、MSYS2 或支持 `make` 的开发环境中运行。

```sh
cd tests
make check        # 分层检查 + 全部测试，提交前跑这个
```

只跑测试：

```sh
cd tests
make test
```

只跑静态检查：

```sh
cd tests
make check-layout     # 分层边界
make check-headers    # 头文件自包含
```

sanitizer 扩展测试：

```sh
cd tests
make sanitize         # ASan + UBSan（CI 用）
make ubsan            # 只开 UBSan（受限容器里 ASan 起不来时用这个）
```

清理生成物：

```sh
cd tests
make clean
```

`make test` 会跑完全部套件再汇总——某个模块挂了不会挡住其它模块的结论，一次就能看到整体状态。每个套件独立返回 `0/1` 并打印"用例数 / 断言数 / 失败数"，`make check` 任一环节失败即返回非零状态，适合 CI 判定。

输出样例：

```
[remote link (DBUS / VT13 / 图传 0x0311)]
  FAIL  0x0311 七个关节角度
        Src/remote_test.c:468: pack.arm_angle.angle[0] ~= 888.0  实际 0 / 期望 888 (容差 1e-06, 偏差 888)
  ok    混流不错位（0x0310 内埋假帧头）
remote link (DBUS / VT13 / 图传 0x0311): FAILED (13 cases, 2884 checks, 1 failures)
```

失败信息带文件名、行号、实际值、期望值和容差，不需要再自己加 printf 复现。

## GitHub Actions

`.github/workflows/sil.yml` 使用两个层级：

- **Deterministic SIL**：所有 pull request、`main` push 都执行分层检查和完整快速测试。
- **Extended fault-injection SIL**：每天定时执行，或在手动触发时选择 `extended`，使用 AddressSanitizer 和 UndefinedBehaviorSanitizer 再执行同一测试集。

PR 检查关注分层边界和确定性行为；定时任务负责持续发现越界读写、未定义行为以及偶发但严重的解析故障。

## SIL 能验证什么

- CAN 控制帧是否逐字节符合电机协议。
- 扭矩、电流、角度、速度和温度是否按约定比例换算。
- 输入饱和、零点、编码器绕回和总线发送失败是否符合预期。
- 遥控器数据损坏、截断、带前导垃圾或多帧拼接时是否会误解析。
- 控制算法在明确模型下的响应指标是否回归。
- `rm-common` 被多个主仓引用后，共用接口是否仍保持兼容。

## SIL 不能替代什么

SIL 没有真实中断延迟、CAN 总线仲裁、DMA 时序、传感器噪声、MOS/电机温升、供电压降、机械负载、固件启动状态和急停链路。因此通过 SIL 不能推导整车可安全上电，也不能替代硬件联调和 HIL。

硬件相关验证应在隔离台架上分阶段进行，并由具备急停和断电条件的人员监督。HIL 的详细准入条件、设备组成、测试层级和放行标准应单独形成台架方案后再实施。

## 开发约定

- 修改协议结构、字段语义、量化范围或总线接口时，同步更新对应 SIL 用例和本文档。
- 测试期望优先使用固定黄金帧和独立参考算法，避免只把当前实现复制到测试中互相证明。
- 故障用例至少覆盖损坏 CRC、截断长度、偏移头部和越界输入。
- 保持测试快速、确定、可离线运行；长时间随机压力测试放入扩展任务。
- 合并前在本地运行 `make check`，涉及解析器、指针或位运算时再运行 `make sanitize`。
- 新增文件必须落在某个模块的 `Inc/` 或 `Src/` 里，不往仓库根目录放源码；新增模块沿用同样的两级结构。
- 新增跨层依赖前先想清楚方向：上层可以依赖下层，`algorithm/` 不能反过来依赖 `driver/`。
