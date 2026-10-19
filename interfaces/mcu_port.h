#ifndef RM_MCU_PORT_H
#define RM_MCU_PORT_H

/* 芯片适配层 ---------------------------------------------------------------
 * 本仓**只允许在此文件中出现芯片/外设库专属的头文件**。
 * 业务代码（algo/ devices/ imu/ utils/）一律 #include "mcu_port.h"，
 * 不直接写 stm32f4xx_hal.h / stm32h7xx_hal.h 之类的文件，
 * 这样同一个源文件既能编进 F4 工程，也能编进 H7 工程。
 *
 * 主仓编译时二选一：
 *   -DRM_MCU_STM32F4   -> stm32f4xx_hal.h
 *   -DRM_MCU_STM32H7   -> stm32h7xx_hal.h
 * 都不定义时按 __has_include 自动探测，方便单个工程直接使用；
 * 两个芯片族都找不到才报错。
 *
 * 选择整个 HAL 而不是只选 CMSIS 设备头文件，是因为需要外设 API 的
 * 只有 BMI088 中间件这类板级胶水，而 F4 与 H7 的 HAL 在 GPIO/SPI/CAN
 * 上的函数签名是源码级兼容的，上层不需要再写条件编译。
 */

#if defined(RM_MCU_STM32F4)
#  include "stm32f4xx_hal.h"
#elif defined(RM_MCU_STM32H7)
#  include "stm32h7xx_hal.h"
#elif defined(__has_include)
#  if __has_include("stm32f4xx_hal.h")
#    include "stm32f4xx_hal.h"
#  elif __has_include("stm32h7xx_hal.h")
#    include "stm32h7xx_hal.h"
#  else
#    error "未找到 STM32 HAL 头文件：请在主仓编译选项中定义 RM_MCU_STM32F4 或 RM_MCU_STM32H7"
#  endif
#else
#  error "未找到 STM32 HAL 头文件：请在主仓编译选项中定义 RM_MCU_STM32F4 或 RM_MCU_STM32H7"
#endif

/* 需要内核时钟的地方不要把 SystemCoreClock 当成“F4 专属变量”：
 * 它是 CMSIS 的约定，system_<family>.c 为每个 STM32 系列都定义了同名变量，
 * 因此可以从这里直接使用，不需要额外包含任何头文件。
 * 但更推荐由主仓把频率显式传给需要它的模块（例如 DWT_Init(cpu_freq_hz)），
 * 这样公共层的接口不隐含“运行时一定存在某个全局变量”。
 */

#endif /* RM_MCU_PORT_H */
