# rm-common

`rm-common` 是多台机器人共用的嵌入式控制子仓，提供可复用的控制算法、设备协议、遥控器解析、CRC 校验和 IMU 基础组件。上层主仓负责目标机器的工程组织、板级 HAL、任务调度和安全策略，本仓只提供可移植的业务逻辑与协议实现。

## 仓库边界

| 模块 | 主要内容 | 是否依赖具体硬件 |
| --- | --- | --- |
| `algo/` | PID、机械臂重力补偿 | 否 |
| `devices/` | M3508、M2006、GM6020、DM 系列电机协议，DR16/VT13 遥控器解析 | 通过抽象 CAN 接口 |
| `interfaces/` | 统一 CAN 发送接口、芯片适配层 `mcu_port.h` | 由主仓实现或选择芯片族 |
| `utils/` | CRC、DWT 时间工具 | 仅 CMSIS 级依赖 |
| `imu/` | BMI088 驱动、滤波和姿态解算 | 包含传感器访问层 |
| `test/` | 主机端 SIL 测试 | 否 |

### 集成约束

- 主仓通过 Git submodule、`git subtree` 或锁定 commit 的清单引入本仓，不复制源码维护第二份。
- 主仓实现 `RM_Bus_Send(void *handle, uint16_t std_id, const uint8_t data[8])`，将标准 CAN ID 和 8 字节负载转发到 F4 CAN 或 H7 FDCAN。
- 电机协议和遥控器协议不能直接依赖 FreeRTOS、HAL 或具体板卡句柄。
- 升级 `rm-common` 时固定到完整 commit SHA，并在主仓 CI 中重新编译所有控制板。
- 接收外部长度可变的串口或图传数据时，必须保留并传入真实缓冲区长度；解析器不负责处理 DMA 未完成的数据。

### 芯片适配层

业务代码不直接包含 `stm32f4xx_hal.h` 之类的芯片头文件，芯片族差异只允许出现在 `interfaces/mcu_port.h`：

| 位置 | 做法 |
| --- | --- |
| `interfaces/mcu_port.h` | 按 `RM_MCU_STM32F4` / `RM_MCU_STM32H7` 选择 HAL 头文件；都不定义时按 `__has_include` 自动探测，两个都找不到才编译期报错 |
| `utils/bsp_dwt.c` | 内核频率由主仓通过 `DWT_Init(cpu_freq_hz)` 注入，模块自身不读取芯片时钟 |
| `imu/BMI088Middleware.c` | SPI 句柄与片选引脚是一组 `#ifndef` 默认值，主仓用 `-D` 覆盖 |

`SystemCoreClock` 不是 F4 专属变量：CMSIS 在 `system_<family>.c` 里为每个 STM32 系列定义了同名变量，H7 工程同样可用，所以它可以直接用在板级胶水里。真正需要隔离的是**头文件家族**和**外设句柄**，而不是这个变量。

主仓编译公共仓时需要：

- 在 include 路径中加入 `interfaces/`；
- 定义 `RM_MCU_STM32F4` 或 `RM_MCU_STM32H7` 之一；
- 初始化时调用 `DWT_Init(SystemCoreClock)`，不要再用无参版本。

同类问题尚未处理：`imu/kalman_filter.c` 通过 `FreeRTOS.h` 的 `pvPortMalloc` 申请内存，公共仓因此无法脱离 FreeRTOS 编译。后续可改为由主仓注入的分配器，与 `can_port.h` 的模式保持一致。

## SIL 测试

SIL 在主机上执行，不连接 MCU、电机或整车电源。它优先验证最容易在多仓复用时出错的字节协议、数值换算、边界条件和算法响应。

### 测试分层

| 测试 | 覆盖内容 |
| --- | --- |
| `crc_test` | CRC8/CRC16 独立位运算对照、追加/验证、单 bit 篡改、非法长度 |
| `motor_protocol_test` | M3508、GM6020、DM4310 控制帧、大端/位域打包、限幅、总线错误传播、反馈换算和多圈累计 |
| `remote_protocol_test` | DR16/VT13 黄金帧、通道死区、按键/鼠标映射、偏移帧、坏 CRC、截断数据 |
| `pid_test` | PID 阶跃响应、超调、调节时间、稳态误差 |
| `arm_gravity_test` | 不同机械臂姿态下的重力补偿解析值 |

`motor_protocol_test` 和 `remote_protocol_test` 是跨机器复用的回归基础。电机控制器、遥控器字段或 CAN 抽象接口发生变更时，必须先让这些测试通过，再更新上层机器人工程。

### 运行方法

需要 GCC/Clang、GNU Make 和数学库。Windows 下可在 Git Bash、MSYS2 或支持 `make` 的开发环境中运行。

```sh
cd test
make test
```

只运行 sanitizer 扩展测试：

```sh
cd test
make sanitize
```

清理生成物：

```sh
cd test
make clean
```

每个测试程序独立返回 `0/1`，并打印检查项总数。`make test` 任一程序失败即返回非零状态，适合 CI 判定。

## GitHub Actions

`.github/workflows/sil.yml` 使用两个层级：

- **Deterministic SIL**：所有 pull request、`main` push 都执行完整快速测试。
- **Extended fault-injection SIL**：每天定时执行，或在手动触发时选择 `extended`，使用 AddressSanitizer 和 UndefinedBehaviorSanitizer 再执行同一测试集。

PR 检查关注确定性行为；定时任务负责持续发现越界读写、未定义行为以及偶发但严重的解析故障。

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
- 合并前在本地运行 `make test`，涉及解析器、指针或位运算时再运行 `make sanitize`。
