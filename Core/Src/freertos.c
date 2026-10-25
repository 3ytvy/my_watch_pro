/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "Menu.h"

extern void My_Main(void *argument); /*引自main.c*/
extern void Task_PageManager(void *argument);	/*引自main.c*/
extern void My_LED_test(void *argument);	/*引自main.c*/

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */



/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */




/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */


	
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
	

	
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
	

	
	
	
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */

  /* ★改：把默认任务接到 My_Main() 上 —— 这一句原来一直是【空的】！
     ————————————————————————————————————————————————————————————————
     My_Main() 才是"应用层总启动"：它创建心跳任务、页面总管、低功耗任务、
     闹钟总管、蓝牙总管（Blue_Init 里）、计步任务，创建页面切换队列，
     最后发第一条切页请求（去首页）。
     它没被调用 → 上面这些一个都没建 → 屏幕上什么都不画、
     整个 CPU 只剩空闲任务在转（现象：一烧进去就像死机）。
     main.c 里那句注释"到 freertos.c 把这个函数给默认任务当任务函数"就是指这里。

     My_Main 自己结尾会 vTaskDelete(NULL) 把自己删掉（它是"一次性启动任务"），
     所以下面的死循环只是保险，正常走不到。 */
  My_Main(argument);

  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* ★新加：两个 FreeRTOS 诊断钩子
   ————————————————————————————————————————————————————————————————
   【为什么加】这两类翻车以前都是"静默"的，查起来最费劲，而 FreeRTOS 正好
              留了两个钩子能把它们变成"一眼看到"：
       · 堆不够（xTaskCreate / pvPortMalloc 失败）→ vApplicationMallocFailedHook
       · 任务栈溢出（把相邻内存踩了）             → vApplicationStackOverflowHook
   【怎么用】调试时在这两个函数里各下一个断点，跑起来谁被断下来就是谁的问题；
            g_malloc_failed / g_stack_overflow 也可以在 Watch 窗口里直接看。
            栈溢出那个钩子的 pcTaskName 就是"哪个任务"的名字（调试器里能看）。
   【开关】在 FreeRTOSConfig.h 里：configUSE_MALLOC_FAILED_HOOK / configCHECK_FOR_STACK_OVERFLOW
   【注意】这两个函数名和签名是 FreeRTOS 规定的，不能改名、不能加 static。 */

volatile uint8_t  g_malloc_failed  = 0;   /* 1 = 堆不够，发生过分配失败 */
volatile uint8_t  g_stack_overflow = 0;   /* 1 = 有任务栈溢出过 */

/* ★新加（2026-09-27）：堆不够时的"现场记录" —— 用来量出【到底差多少】 */
volatile uint32_t g_malloc_fail_cnt  = 0;      /* 失败过几次 */
volatile uint32_t g_malloc_fail_free = 0;      /* 失败那一刻还剩多少字节堆 */
volatile char     g_malloc_fail_task[16] = {0};/* 失败时是【哪个任务】在申请 */
volatile uint32_t g_heap_after_init  = 0;      /* My_Main 把常驻任务都建完之后，还剩多少堆 */

/*函数：堆分配失败钩子----------------------------------------------------------------*/
/* ★改（2026-09-27）：从"关中断死等"改成"【记录现场】+ 继续跑"。
   【为什么改】死等的话整机停住，除了"它卡了"什么都看不到 ✗；
              记录 + 继续跑，就能在调试器 Watch 里读这几个数，直接算出差多少 ✓。
   【顺带的好处】这也正是烧真机时该有的行为：某个页面建不起来，就只是那个页面进不去，
              不至于整机死机 ✗→✓。
   【要看的三个数】g_heap_after_init（常驻账）、g_malloc_fail_free（失败时还剩多少）、
                  g_malloc_fail_task（谁在申请）。 */
void vApplicationMallocFailedHook(void)
{
    const char *p = pcTaskGetName(NULL);    /* 现在是哪个任务在申请内存 */
    uint8_t i;

    g_malloc_fail_cnt++;
    g_malloc_failed    = 1;
    g_malloc_fail_free = xPortGetFreeHeapSize();   /* 失败那一刻还剩多少堆 */

    for(i = 0; (i < (sizeof(g_malloc_fail_task) - 1u)) && (p != NULL) && (p[i] != '\0'); i++)
    {
        g_malloc_fail_task[i] = p[i];
    }
    g_malloc_fail_task[i] = '\0';

    /* 不关中断、不死等 —— 让调用方那条路失败返回，程序继续跑 */
}

/*函数：任务栈溢出钩子----------------------------------------------------------------*/
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    g_stack_overflow = 1;
    (void)xTask;            /* 想看是哪个任务溢出的：调试器里看 pcTaskName */
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    for(;;);
}

/* USER CODE END Application */

