#pragma once
#include <stdint.h>
#define configCPU_CLOCK_HZ                   16000000UL
#define configTICK_RATE_HZ                   1000U
#define configMAX_PRIORITIES                 4
#define configMINIMAL_STACK_SIZE             128U
#define configMAX_TASK_NAME_LEN              10
#define configUSE_PREEMPTION                 1
#define configUSE_TIME_SLICING               0
#define configUSE_IDLE_HOOK                  1
#define configUSE_TICK_HOOK                  0
#define configUSE_16_BIT_TICKS              0
#define configUSE_TASK_NOTIFICATIONS         1
#define configSUPPORT_STATIC_ALLOCATION      1
#define configSUPPORT_DYNAMIC_ALLOCATION     0
#define configCHECK_FOR_STACK_OVERFLOW       2
#define configUSE_TIMERS                     0
#define configUSE_MUTEXES                    0
#define configUSE_CO_ROUTINES                0
#define configUSE_TRACE_FACILITY             0
#define configKERNEL_INTERRUPT_PRIORITY      (15U << 4)
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (5U << 4)
#define INCLUDE_vTaskDelay                   1
#define INCLUDE_vTaskSuspend                 1
#define INCLUDE_uxTaskGetStackHighWaterMark  1
void node_assert(unsigned line);
#define configASSERT(v) do { if (!(v)) node_assert(__LINE__); } while (0)
