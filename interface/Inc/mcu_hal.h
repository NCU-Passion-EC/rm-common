#ifndef RM_MCU_HAL_H
#define RM_MCU_HAL_H

/* 外设库（HAL）适配层 ------------------------------------------------------
 * 整个公共仓只有 driver/ 里的实现文件可以包含本文件。
 * 它比 mcu_core.h 多引入 stm32xxx_hal.h，也就是外设驱动 API 和 HAL 配置；
 * algorithm/、protocol/、utility/ 一律不允许包含。
 *
 * 选择整个 HAL 而不是只选 CMSIS 器件头，是因为需要外设 API 的只有
 * 传感器驱动这类板级胶水，而 F4 与 H7 的 HAL 在 GPIO/SPI/CAN 上的
 * 函数签名是源码级兼容的，driver/ 里不需要再写芯片族条件编译。
 */

#include "mcu_core.h"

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

#endif /* RM_MCU_HAL_H */
