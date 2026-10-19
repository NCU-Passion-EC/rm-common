#ifndef RM_MCU_CORE_H
#define RM_MCU_CORE_H

/* 内核与器件定义（CMSIS）—— 不引入 HAL 库 -------------------------------
 * 只用到 DWT、CoreDebug、SystemCoreClock、NVIC 这类内核定义、
 * 不需要外设驱动 API 的模块（例如 utility/dwt_delay.c）包含本文件即可。
 *
 * 芯片族由主仓编译选项选择：
 *   -DRM_MCU_STM32F4   -> stm32f4xx.h
 *   -DRM_MCU_STM32H7   -> stm32h7xx.h
 * 都不定义时按 __has_include 自动探测，两个都找不到才编译期报错。
 *
 * SystemCoreClock 在这里就能拿到：它是 CMSIS 的约定，
 * system_<family>.c 为每个 STM32 系列定义了同名变量。
 */

#if defined(RM_MCU_STM32F4)
#  include "stm32f4xx.h"
#elif defined(RM_MCU_STM32H7)
#  include "stm32h7xx.h"
#elif defined(__has_include)
#  if __has_include("stm32f4xx.h")
#    include "stm32f4xx.h"
#  elif __has_include("stm32h7xx.h")
#    include "stm32h7xx.h"
#  else
#    error "未找到 CMSIS 器件头文件：请在主仓编译选项中定义 RM_MCU_STM32F4 或 RM_MCU_STM32H7"
#  endif
#else
#  error "未找到 CMSIS 器件头文件：请在主仓编译选项中定义 RM_MCU_STM32F4 或 RM_MCU_STM32H7"
#endif

#endif /* RM_MCU_CORE_H */
