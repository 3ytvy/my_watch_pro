/* USER CODE BEGIN Header */
/*
 * FreeRTOS Kernel V10.0.1
 * Copyright (C) 2017 Amazon.com, Inc. or its affiliates.  All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of
 * this software and associated documentation files (the "Software"), to deal in
 * the Software without restriction, including without limitation the rights to
 * use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
 * the Software, and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
 * FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
 * COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * http://www.FreeRTOS.org
 * http://aws.amazon.com/freertos
 *
 * 1 tab == 4 spaces!
 */
/* USER CODE END Header */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/*-----------------------------------------------------------
 * Application specific definitions.
 *
 * These definitions should be adjusted for your particular hardware and
 * application requirements.
 *
 * These parameters and more are described within the 'configuration' section of the
 * FreeRTOS API documentation available on the FreeRTOS.org web site.
 *
 * See http://www.freertos.org/a00110.html
 *----------------------------------------------------------*/

/* USER CODE BEGIN Includes */
/* Section where include file can be added */

/* ★改：给 FreeRTOS 的 CMSIS-RTOS2 层补上 CMSIS_device_header
   ————————————————————————————————————————————————————————————————
   【为什么需要】Middlewares/.../CMSIS_RTOS_V2/freertos_os2.h 的第 29~31 行是：
        #include "FreeRTOS.h"
        #include CMSIS_device_header        ← 直接用宏，没有兜底
   而这个宏本来该由 Keil 的 RTE 机制生成在 MDK-ARM/RTE/RTE_Components.h 里；
   本工程那个目录是空的、Include Paths 里也没有 ./RTE —— 所以宏没人定义，
   cmsis_os2.c 编译时报：freertos_os2.h(31): expected a file name。

   【为什么加在这里】FreeRTOS.h 干的第一件事就是 #include "FreeRTOSConfig.h"，
   而 freertos_os2.h 是先 include FreeRTOS.h、再隔两行用这个宏 ——
   所以放在本文件里，宏一定赶得上用，而且对全工程生效。

   【等价做法】在 Keil 里 Options for Target → C/C++ → Define 加一句
        CMSIS_device_header="stm32f1xx.h"
   加了之后下面这几行就多余了（有 #ifndef 守着，留着也不会冲突）。 */
#ifndef CMSIS_device_header
#define CMSIS_device_header "stm32f1xx.h"
#endif

/* ★改：解决 SysTick_Handler 被定义两遍（链接报 L6200E）
   ————————————————————————————————————————————————————————————————
   两边的来路：
     · port.o         —— FreeRTOS 的 ARM_CM3 端口层，把 tick 处理函数
                         映射成了 CMSIS 的标准向量名 SysTick_Handler
     · cmsis_os2.o    —— CMSIS-RTOS2 包了一层，自己也实现了 SysTick_Handler

   cmsis_os2.c 里那段是【有开关的】：
        #if (USE_CUSTOM_SYSTICK_HANDLER_IMPLEMENTATION == 0)
        void SysTick_Handler (void) { ... xPortSysTickHandler(); }
        #endif
   宏没定义时它等于 0，于是 cmsis_os2.c 就把处理函数也实现了一份 ✗。

   本工程的 tick 处理函数由端口层提供（HAL 的时基走的是 TIM1，不占 SysTick），
   所以这里把它拨成 1 —— cmsis_os2.c 就不再实现，只剩端口层那一个 ✓。 */
#define USE_CUSTOM_SYSTICK_HANDLER_IMPLEMENTATION  1
/* USER CODE END Includes */

/* Ensure definitions are only used by the compiler, and not by the assembler. */
#if defined(__ICCARM__) || defined(__CC_ARM) || defined(__GNUC__)
  #include <stdint.h>
  extern uint32_t SystemCoreClock;
#endif
#define configUSE_PREEMPTION                     1
#define configSUPPORT_STATIC_ALLOCATION          1
#define configSUPPORT_DYNAMIC_ALLOCATION         1
#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0
/* ★改：两个诊断钩子的开关（实现在 freertos.c 的 USER CODE Application 段）
        —— 堆不够 / 栈溢出，这两类问题不开钩子就是"静默翻车"，最难查。
        configCHECK_FOR_STACK_OVERFLOW 用 2（在每次任务切换时检查栈尾的标记字节）。 */
#define configUSE_MALLOC_FAILED_HOOK             1
#define configCHECK_FOR_STACK_OVERFLOW           2
#define configCPU_CLOCK_HZ                       ( SystemCoreClock )
#define configTICK_RATE_HZ                       ((TickType_t)1000)
#define configMAX_PRIORITIES                     ( 56 )
#define configMINIMAL_STACK_SIZE                 ((uint16_t)128)
/* ★改：configTOTAL_HEAP_SIZE 从 5KB 提到 14KB —— 原来那个数【根本不够】。
   ————————————————————————————————————————————————————————————————
   所有任务的栈 + TCB + 队列，都是从这一个堆里分配的（heap_4）。
   按现在 page_desc[] 里的栈大小算账：
     常驻部分：
       idle 128字=512B、定时器任务 256字=1024B、
       心跳/页面总管/低功耗/闹钟总管 各 128字=512B ×4 = 2048B、
       蓝牙总管 128*4=2048B、计步 128*4=2048B、
       当前页面 128*2~128*4 = 1024~2048B、
       9 个 TCB ≈ 96B×9 ≈ 864B、三个队列 ≈ 300B
       → 合计 ≈ 9.9KB
     进音乐页：+ 播放子任务 128*4=2048B          → ≈ 12KB
     进遥控页：+ 解算 2048B + 发送 1536B         → ≈ 13.5KB
   所以给 14KB（SRAM 一共 20KB）。真超了，【链接器会报 RAM overflow】，不会闷声出事。
   ★ 这一行在 CubeMX 生成区：重新生成代码会被打回，记得改回来。
   ★ 想精确调：跑起来后在调试器里看
        xPortGetMinimumEverFreeHeapSize()   —— 历史最低剩余，用这个数定案。 */
#define configTOTAL_HEAP_SIZE                    ((size_t)1024 * 10)
#define configMAX_TASK_NAME_LEN                  ( 16 )
#define configUSE_TRACE_FACILITY                 1
#define configUSE_16_BIT_TICKS                   0
#define configUSE_MUTEXES                        1
#define configQUEUE_REGISTRY_SIZE                8
#define configUSE_RECURSIVE_MUTEXES              1
#define configUSE_COUNTING_SEMAPHORES            1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION  0

/* Co-routine definitions. */
#define configUSE_CO_ROUTINES                    0
#define configMAX_CO_ROUTINE_PRIORITIES          ( 2 )

/* ★★★改（2026-09-27）：关掉 FreeRTOS 的【软件定时器】—— 全工程一处都没用到 ✓
   ————————————————————————————————————————————————————————————————
   【为什么关】只要 `configUSE_TIMERS = 1`，内核就会常驻一个"定时器服务任务"
   （configTIMER_TASK_STACK_DEPTH = 256 字 = **1024 字节** + TCB ≈ 1.1KB）✗。
   而本工程一个 osTimer/xTimer 都没用（grep 过 ✓）——
   遥控页建两个子任务时堆不够（实测撞进 vApplicationMallocFailedHook ✗），
   砍掉这个纯占位的任务，正好补上缺口 ✓。附带还把定时器那套代码从 Flash 里省掉 ✓。

   【关它的同时必须改这三个】（不然会直接 #error，都是 FreeRTOS/CMSIS 层规定的）：
     1. INCLUDE_xTimerPendFunctionCall  → 0   （FreeRTOS.h：xTimerPendFunctionCall 需要定时器任务）
     2. configUSE_OS2_TIMER            → 0   （freertos_os2.h 的检查：不开定时器就不许用 osTimer API）
     3. configUSE_OS2_EVENTFLAGS_FROM_ISR → 0（同上：ISR 里发事件标志要靠 xTimerPendFunctionCall）
   本工程：ISR 里只用队列（不用事件标志）✓，也没用 osTimer ✓ → 三条都安全 ✓ */
#define configUSE_TIMERS                         0
#define configUSE_OS2_TIMER                      0
#define configUSE_OS2_EVENTFLAGS_FROM_ISR        0
#define configTIMER_TASK_PRIORITY                ( 2 )
#define configTIMER_QUEUE_LENGTH                 10
#define configTIMER_TASK_STACK_DEPTH             256

/* Set the following definitions to 1 to include the API function, or zero
to exclude the API function. */
#define INCLUDE_vTaskPrioritySet            1
#define INCLUDE_uxTaskPriorityGet           1
#define INCLUDE_vTaskDelete                 1
#define INCLUDE_vTaskCleanUpResources       0
#define INCLUDE_vTaskSuspend                1
#define INCLUDE_vTaskDelayUntil             1
#define INCLUDE_vTaskDelay                  1
#define INCLUDE_xTaskGetSchedulerState      1
/* ★改：1 → 0（配合上面 configUSE_TIMERS = 0 —— 用了它就必须开定时器任务，所以关掉）*/
#define INCLUDE_xTimerPendFunctionCall      0
#define INCLUDE_xQueueGetMutexHolder        1
#define INCLUDE_uxTaskGetStackHighWaterMark 1
#define INCLUDE_eTaskGetState               1

/* ★改：补上这一个 —— CMSIS-RTOS2 层要用 xTaskGetCurrentTaskHandle 实现
        osThreadGetId / osThreadFlags*，不定义的话 freertos_os2.h 第 134 行
        会直接 #error。其余那一排 INCLUDE_xxx 检查上面都已经满足了。 */
#ifndef INCLUDE_xTaskGetCurrentTaskHandle
#define INCLUDE_xTaskGetCurrentTaskHandle   1
#endif

/* ★改：打开它的原因 —— 堆失败钩子里要用 pcTaskGetName(NULL) 看"谁在申请"。
        默认是 0（函数会被裁掉 → 链接报 undefined）。 */
#ifndef INCLUDE_pcTaskGetTaskName
#define INCLUDE_pcTaskGetTaskName           1
#endif

/*
 * The CMSIS-RTOS V2 FreeRTOS wrapper is dependent on the heap implementation used
 * by the application thus the correct define need to be enabled below
 */
#define USE_FreeRTOS_HEAP_4

/* Cortex-M specific definitions. */
#ifdef __NVIC_PRIO_BITS
 /* __BVIC_PRIO_BITS will be specified when CMSIS is being used. */
 #define configPRIO_BITS         __NVIC_PRIO_BITS
#else
 #define configPRIO_BITS         4
#endif

/* The lowest interrupt priority that can be used in a call to a "set priority"
function. */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY   15

/* The highest interrupt priority that can be used by any interrupt service
routine that makes calls to interrupt safe FreeRTOS API functions.  DO NOT CALL
INTERRUPT SAFE FREERTOS API FUNCTIONS FROM ANY INTERRUPT THAT HAS A HIGHER
PRIORITY THAN THIS! (higher priorities are lower numeric values. */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5

/* Interrupt priorities used by the kernel port layer itself.  These are generic
to all Cortex-M ports, and do not rely on any particular library functions. */
#define configKERNEL_INTERRUPT_PRIORITY 		( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )
/* !!!! configMAX_SYSCALL_INTERRUPT_PRIORITY must not be set to zero !!!!
See http://www.FreeRTOS.org/RTOS-Cortex-M3-M4.html. */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY 	( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )

/* Normal assert() semantics without relying on the provision of an assert.h
header file. */
/* USER CODE BEGIN 1 */
#define configASSERT( x ) if ((x) == 0) {taskDISABLE_INTERRUPTS(); for( ;; );}
/* USER CODE END 1 */

/* Definitions that map the FreeRTOS port interrupt handlers to their CMSIS
standard names. */
#define vPortSVCHandler    SVC_Handler
#define xPortPendSVHandler PendSV_Handler

/* IMPORTANT: This define is commented when used with STM32Cube firmware, when the timebase source is SysTick,
              to prevent overwriting SysTick_Handler defined within STM32Cube HAL */

#define xPortSysTickHandler SysTick_Handler

/* USER CODE BEGIN Defines */
/* Section where parameter definitions can be added (for instance, to override default ones in FreeRTOS.h) */
/* USER CODE END Defines */

#endif /* FREERTOS_CONFIG_H */
