/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "cmsis_os.h"
#include "adc.h"
#include "dma.h"
#include "rtc.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "public.h"
#include "OLED.h"
#include "MyRTC.h"
#include "AD.h"
#include "Key.h"
#include "Menu.h"
#include "dino.h"
#include "MPU6050.h"
#include "step_counting.h"
#include "MyDelay.h"
#include "Serial.h"
#include "lift_int.h"
#include "settime.h"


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

/* USER CODE BEGIN PV */

/* ============ 低功耗 / 系统心跳 全局状态 ============
   原先散落在 main.c 与各硬件文件里的一堆标志位，统一收进这一个结构体，
   避免“一堆全局变量 + 乱码注释”看花眼。字段含义见 public.h 中的 PowerState_t 定义。
   低功耗三态机由 pw.now_flag 表示：
     0 = 亮屏（显示任务 + 计步任务都在跑）
     1 = 熄屏（只有计步任务在跑）
     2 = 进入 STOP 停机
*/
PowerState_t pw = {
    .key_open_flag = 1,   // 是否被按键触发恢复（默认允许按键唤醒）
    .if_open       = 1,   // 是否亮屏（默认亮屏）
};


int Clkflag1;


extern uint8_t game_Flag; // 引入这个判断游戏是否在进行的标志位

extern int press_time;
extern int Key_Num;



uint8_t test_MPU6050_Gesture_IsWristRaise = 0;

/*各任务函数的任务句柄*/

// 计步任务
TaskHandle_t TaskHandle_Step_Counting;

// 各页面任务 任务句柄
TaskHandle_t TaskHandle_FirstPage_Clock; /*首页光标操作任务函数句柄*/
TaskHandle_t TaskHandle_Menu;
TaskHandle_t TaskHandle_Setting;
TaskHandle_t TaskHandle_SetTime;
TaskHandle_t TaskHandle_Stopwatch;
TaskHandle_t TaskHandle_Dino;
TaskHandle_t TaskHandle_Flash;
TaskHandle_t TaskHandle_Music;
TaskHandle_t TaskHandle_BlueRemote;
TaskHandle_t TaskHandle_My_LED_test;
TaskHandle_t TaskHandle_Alarm_Set_UI;
TaskHandle_t TaskHandle_Alarm_Ring;
PAGE_NUM ring_return_page = PAGE_HOME; // 在进入响铃页之前的任务的标记变量
TaskHandle_t ring_suspended_handle = NULL;	// 在进入响铃页之前的任务的任务句柄

QueueHandle_t Queue_PageSwitch;	// 页面总管队列的队列句柄
QueueHandle_t Queue_Menu_Current_Page;	// 各个页面之间共用的滑动菜单当前指向的页面的标志的队列的队列句柄

uint8_t current_page;	// 当前正在显示的页面的标记



/*全局变量*/
/*
当前处于的三种状态：
pw.now_flag：
  NORMAL = 亮屏正常     → 显示任务 + 计步任务 都在跑
  NORMAL = 熄屏只计步   → 显示任务被挂起、OLED 关；但计步任务还在跑
  STOP = STOP 停机    → MCU 休眠，显示+计步全挂起（靠中断唤醒后才恢复）
*/

/*
恢复到正常状态的恢复类型：
熄屏，只有计步任务在运行的状态  →(抬腕中断)→   正常状态		    	pw.resume_flag == 1
停机	  →(抬腕中断)→   正常状态								   pw.resume_flag == 2
*/






/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

void My_Init(void);
extern void Enter_StopMode(void);
void My_TIM2_Handle(void);
extern uint32_t GetTick(void);

void My_Main(void *argument);
void Task_PageManager(void *argument);

extern void My_Send_Task_Queue(uint8_t val);//给外部调用的：可以给页面管理队列写数据的函数

void My_LED_test(void *argument);

void Prepare_To_STOP(void);
void Resume_After_STOP(void);

void Task_LowPower(void *argument);


/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


//函数：程序初始化
/*
说明：用于main函数的初始化，也用于停机被唤醒后的恢复初始化
*/
uint8_t first_open_flag = 1;	// 初次开机标志位，防止按到按键3开机导致一开机就跳转到菜单界面	1 - 初次开机
void My_Init(void)
{
	extern QueueHandle_t Queue_Alarm_Manager;	// 闹钟管理队列的队列句柄
	
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_13,GPIO_PIN_SET); // 给 GPIO13 上电，保持电池供电（与硬件设计有关）
	
	pw.ScreenOnTime = 5;	// 自定义允许无操作亮屏时间
	pw.MCUOnTime = 10;		// 自定义允许无步数持续运行时间

	OLED_Init();
	MyRTC_Init(); // 开启RTC

	MPU6050_Init();	// 开启 MPU6050
	HAL_Delay(500);
	
	MPU6050_EnableMotionInterrupt(); // 开启 MPU6050 的运动中断
	
	Buzzer_SetFreq(0);
	
	filter_init();		// 初始化滤波器
	peak_newvalue_init(&peak);
	sample_count=0;
	pw.loop_test_flag=0;
	uint8_t i = 'A';
	
	first_open_flag = 1;	// 初次开机标志位
	
	Queue_Alarm_Manager = xQueueCreate(4,sizeof(AlarmMsg_t));	// 创建闹钟管理队列
	
	Alarm_Load();	// 反序列化给g_alarm写入存在于 BKP寄存器的值（g_alarm 从 BKP 恢复）
	Alarm_Apply();	// 应用闹钟设置（给 RTC 设置闹钟）
	Snooze_Load();	// 反序列化从DR4寄存器得到贪睡状态snooze结构体（snooze 从 BKP 恢复）
	
	// 关闭 PA4（EXTI4）和 PA6（EXTI9_5）中断
	NVIC_DisableIRQ(EXTI4_IRQn);     // PA4
	NVIC_DisableIRQ(EXTI9_5_IRQn);   // PA6
	
	
}

extern int press_time;	/*引自Key.c*/



// 心跳任务
void vHeartbeatTask(void *argument)
{
	while(1)
	{
	
		pw.Tick++;  // 自定义系统毫秒时钟 +1（每次唤醒后归零）

		pw.time_count_ms++;
		if(pw.time_count_ms >= 1000)
		{
			pw.time_count_ms=0;
			if(pw.now_flag == NORMAL)  // 只有在正常状态时，才会进行这一秒的计数
			{
				pw.time_count_s++;
			}
			if(pw.now_flag == SCREEN_OFF) /* 处于“熄屏只跑计步”态时，每秒判断这一秒有无新步数；无则 no_step_count + 1 */
			{
				//  只有在熄屏态时，才会进行这里的每秒判断这一秒有无新步数；无则 no_step_count+1，直到连续无新步数的秒数达到 MCUOnTime 进入 STOP
				//  所以通过 no_step_count 达到 MCUOnTime 来进入 STOP 的前提是已经进入熄屏
				//  流程：「 正常 」 →(长时间无操作：看pw.time_count_s)→ 「 熄屏 」  →(长时间无新步数：看pw.no_step_count)→ 「 STOP 」
				
				pw.time_count_s = 0;	// （可写可不写）只要进入熄屏态，不需要time_count_s，而是看no_step_count，这里把time_count_s归零，避免time_count_s累积到ScreenOnTime导致重复熄屏请求
				
				if(pw.if_count == 0) // 如果if_count等于0，亦即在最近一秒内，没有新步数出现
				{
					pw.no_step_count++;	// 给 no_step_count（连续无新步数的秒数）加一
				}
			}
			pw.if_count = 0;	// if_count 是本秒是否有新步数，每秒归零：不管亮屏还是熄屏仅跑计步，每过 1 秒都把 if_count 清零
		}
		
		if(pw.if_count || pw.ScreenOff_Permit)  // 一旦检测到新步数，连续无步数计数清零（不连续了） || 禁止自动熄屏/STOP 时，根源性地不让 no_step_count 累积
		{
			// 本 if 判断随心跳进行（1ms进行一次）
			// 以下两种情况，只要有一种成立：
			// 		1. 检测到新步数，连续无步数计数清零（不连续了） 
			//	    2. 禁止自动熄屏/STOP，根源性地不让 no_step_count 累积
			// 就把「 “无操作 + 无新步数” 下 亮屏持续了多少秒 」和 「 连续无新步数的秒数 」直接归零
			// 		其中「 “无操作+无新步数” 下 亮屏持续了多少秒 」积累到 ScreenOnTime ：就会进入熄屏
			// 		其中「 连续无新步数的秒数 」积累到 MCUOnTime ：就会进入 STOP
			// 这是从根源上阻止了连续无步数计数的累积，避免了连续无步数计数的累积导致的熄屏 / STOP
			pw.time_count_s = 0;	// 「“无操作+无新步数” 下 亮屏持续了多少秒」直接归零，防止积累进入熄屏
			pw.no_step_count = 0;  //  no_step_count「 连续无新步数的秒数 」直接归零，防止积累
		}
		
		if(pw.now_flag == NORMAL && pw.time_count_s >= pw.ScreenOnTime) 
		/* 正常状态下，「“无操作+无新步数”下亮屏持续了多少秒」的秒计数 超过 ScreenOnTime ，进入熄屏 */
		{
			pw.key_open_flag = 0;			// 关闭心跳任务里的「是否轮询扫描 3 个主按键」的总开关
			pw.into_screen_off_flag = 1;	// 置熄屏请求标志位
			pw.now_flag = SCREEN_OFF;			    // 置状态位
		}
		
		if(pw.no_step_count >= pw.MCUOnTime)  // 连续约 MCUOnTime 秒无新步数 → 进入 STOP
		{				
			pw.key_open_flag = 0;
			pw.no_step_count = 0;//先归零
			pw.into_stop_flag = 1;//要进入停机了
			pw.now_flag = STOP;//置状态位
		}
		
	
    /*-----------------------------------------------------------------------------熄屏 + STOP 状态机*/			
			
			
			
			pw.loop_test_flag++;//计步用的采样周期
			
			if(pw.key_open_flag) // key_open_flag是心跳任务里「是否轮询扫描 3 个主按键」的总开关。  - 1（亮屏/唤醒后）→ 每 1ms 调 Key_Tick() 正常扫键；  - 0（熄屏/STOP 后）→ 停掉轮询，改由按键外部中断（EXTI4/PA4）把系统唤醒。
			{
				Key_Tick();  // 扫描 3 个按键哪个被按下
			}
			
			Key3_Tick();  // 单独检测 Key3 是否长按
			
			if(press_time >= 2000)	//识别到长按关机键
			{
				press_time = 0;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_13,GPIO_PIN_RESET);  // 关机业务：CTL（PB13）拉低
			}
			
			if(game_Flag==1)  // 游戏进行中才执行游戏时钟分频
			{
				Dino_Tick();
			}

			// 阻塞1ms
			vTaskDelay(pdMS_TO_TICKS(1));
		}
}




void My_Send_Task_Queue(uint8_t val)
//给外部调用的：可以给页面管理队列写数据的函数
{
	uint8_t msg = val;
	xQueueSend(Queue_PageSwitch,&msg,0);
}



//LED测试任务函数：PA5的LED灯来回闪
void My_LED_test(void *argument)
{

	while(1)
	{
		// 翻转LED
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
    
    // 延时500ms
    vTaskDelay(pdMS_TO_TICKS(500));
	}
}




// 返回自定义系统毫秒时钟 pw.Tick（由心跳任务累加，唤醒后归零）
uint32_t GetTick(void)
{
	return pw.Tick;
}




//函数：主任务函数
void My_Main(void *argument)
{
	/* 初始化pw */
	pw.wake_source = WAKE_NONE;
	pw.resume_flag = WAKE_FROM_NONE;
	pw.now_flag = NORMAL;

	/* 创建“系统心跳”任务：负责亮屏计时、熄屏/STOP 判定、按键扫描 */
	 xTaskCreate(vHeartbeatTask, "HeartbeatTask", 128, NULL, osPriorityNormal, NULL);
	
	/*创建页面总管队列*/
	Queue_PageSwitch = xQueueCreate(10,sizeof(uint8_t));//创建页面总管队列
	
	//  创建页面总管任务（优先级24）	// 到freertos.c把这个函数给默认任务当任务函数
  	xTaskCreate(Task_PageManager, "Manager", 128, NULL, (osPriority_t) osPriorityNormal - 1, NULL);

	// 创建低功耗消费任务（优先级24）
	xTaskCreate(Task_LowPower, "LowPower", 128, NULL, (osPriority_t) osPriorityNormal - 1, NULL);

	// 创建闹钟管理任务
 	xTaskCreate(Alarm_Manager, "Alarm_Manager", 128, NULL, (osPriority_t) osPriorityNormal - 1, NULL);
	
	/*创建计步任务*/
	xTaskCreate(step_counting_function,"task_step_counting", 128*4,NULL,(osPriority_t) osPriorityNormal + 1,&TaskHandle_Step_Counting);
	
	current_page = 0; // 随便给个不是PAGE_XX的值，保证第一次进入页面总管任务时能正确切换到首页
	
	// 发送消息给页面总管队列，切换到首页
	My_Send_Task_Queue(PAGE_HOME);
	pw.ScreenOff_Permit = 0;

	vTaskDelete(NULL);

	while(1)
	{
		osDelay(1);
	}
}






// 函数：进入STOP状态的准备
void Prepare_To_STOP(void)
{	
	// 1. 挂起调度器，停止任务切换
	vTaskSuspendAll(); /* 调度器被挂起，所有任务冻结，不再被调度 */
	
	// 2. 熄灭 OLED（清屏，避免关机残影）
    OLED_Clear();
    OLED_Update();

	// 3. 挂起所有用户任务（避免 STOP 期间被唤醒后状态错乱）
    vTaskSuspend(TaskHandle_Step_Counting);
    switch(current_page) {
        case PAGE_HOME:    		vTaskSuspend(TaskHandle_FirstPage_Clock); break;
        case PAGE_MENU:    		vTaskSuspend(TaskHandle_Menu); break;
        case PAGE_SETTING: 		vTaskSuspend(TaskHandle_Setting); break;
        case PAGE_SETTIME: 		vTaskSuspend(TaskHandle_SetTime); break;
        case PAGE_STOPWATCH:	vTaskSuspend(TaskHandle_Stopwatch); break;
        case PAGE_DINO:   		vTaskSuspend(TaskHandle_Dino); break;
        case PAGE_FLASH:   		vTaskSuspend(TaskHandle_Flash); break;
		case PAGE_MUSIC:   		vTaskSuspend(TaskHandle_Music); break;
		case PAGE_BLUEREMOTE:   vTaskSuspend(TaskHandle_BlueRemote); break;
        default: break;
    }

	// 4. 停止 SysTick（否则 SysTick 中断会唤醒 STOP）
    HAL_SuspendTick();

	// 5. 清除所有 EXTI 线挂起位（必须，否则进入流程被跳过）
    for (int i = 0; i < 16; i++) {
        __HAL_GPIO_EXTI_CLEAR_IT(1UL << i);
    }

	// 6. 清除 RTC 唤醒标志（若用了 RTC 闹钟）
    __HAL_RTC_WRITEPROTECTION_DISABLE(&hrtc);
    __HAL_RTC_EXTI_CLEAR_FLAG();
    __HAL_RTC_WRITEPROTECTION_ENABLE(&hrtc);

	// 7. 清除 PWR 唤醒标志
    __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);

	// 8. 关闭全局中断，确保 WFI 执行时无误触发
    __disable_irq();
}





// 函数：刚退出 STOP 后的恢复工作
void Resume_After_STOP(void)
{
    pw.into_screen_off_flag = 0;	// 清除熄屏请求标志位
    pw.Tick = 0;

	// 1. 恢复系统时钟（SystemClock_Config 把 HSI 8MHz 重新配回 72MHz）
    SystemClock_Config();

	// 2. 恢复 FreeRTOS 内核（先 xTaskResumeAll，再 HAL_ResumeTick）
    xTaskResumeAll();
    HAL_ResumeTick();

	// 现在可以安全使用 HAL_Delay（先清空残留中断标志）

    // 先清空可能残留的中断标志
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_1);
    MPU6050_Gesture_ClearInterrupt();

	// 3. 重新开启全局中断
    __enable_irq();

	// 4. 重新初始化外设（OLED / MPU6050 / 运动中断）
    OLED_Init();
    MPU6050_Init();
    MPU6050_EnableMotionInterrupt();

}



uint8_t test = 	0;



 /* ============================================================
   * 辅助函数：把系统从 任意低功耗态 恢复成"亮屏正常态"
   * resume_step_task:
   *   0 = 唤醒前计步任务没被挂起（从「熄屏只跑计步」醒），不用恢复
   *   1 = 唤醒前计步任务被 Prepare_To_STOP 挂起了（从 STOP 醒），需要恢复
   * ============================================================ */
  static void restore_to_normal(uint8_t resume_step_task)
  {
      pw.resume_flag     = 0;   	 // 清除 恢复请求标志位
      pw.into_stop_flag  = 0;  		 // 清除 进 STOP 请求标志位，防重复进停机
      pw.into_screen_off_flag = 0;   // 清除 熄屏请求标志位
      pw.time_count_s    = 0;
      pw.time_count_ms   = 0;

      if (resume_step_task)	// 根据传入的参数决定是否要恢复 计步任务
      {
		vTaskResume(TaskHandle_Step_Counting);
	  }
	  
      /* 恢复当前页面显示任务 */
      switch (current_page)
      {
          case PAGE_HOME:        vTaskResume(TaskHandle_FirstPage_Clock); break;
          case PAGE_MENU:        vTaskResume(TaskHandle_Menu); break;
          case PAGE_SETTING:     vTaskResume(TaskHandle_Setting); break;
          case PAGE_SETTIME:     vTaskResume(TaskHandle_SetTime); break;
          case PAGE_STOPWATCH:   vTaskResume(TaskHandle_Stopwatch); break;
          case PAGE_DINO:        vTaskResume(TaskHandle_Dino); break;
          case PAGE_FLASH:       vTaskResume(TaskHandle_Flash); break;
          case PAGE_MUSIC:       vTaskResume(TaskHandle_Music); break;
          case PAGE_BLUEREMOTE:  vTaskResume(TaskHandle_BlueRemote); break;
          default: break;
      }

  }



// 任务函数：低功耗消费者（读请求标志位并做处理）
void Task_LowPower(void *argument)
// 消费者（读请求标志位 + 清除请求标志位）（有时未过关之类会模拟生产者再给自己消费）
/* 
整体逻辑：
while(1)
{
    块1  熄屏请求：if(into_screen_off_flag && !resume_flag)
                       → 清标志; 开唤醒中断; 挂显示任务; OLED_Clear

    块2  STOP 请求：if(into_stop_flag)
                       → 清标志; Prepare_To_STOP(); EnterSTOPMode(WFI);
                         ← 中断唤醒 → Resume_After_STOP();
                         resume_flag=2; continue;   // 带恢复请求回循环头

    块3  恢复请求：if(resume_flag)
                       → 按 (resume_flag × wake_source) 分类：
					   逻辑：
  							resume_flag分大类：
									① 是从“熄屏”被唤醒	（resume_flag == WAKE_FROM_SCREEN_OFF）
									② 是从“停机”被唤醒	（resume_flag == WAKE_FROM_STOP）
  							wake_sourece分小类：
  									① 按键唤醒	（wake_source == WAKE_KEY）
									② 运动唤醒	（wake_source == WAKE_MOTION）
									③ 闹钟唤醒	（wake_source == WAKE_ALR）

							也就是说：resume_flag说的是被唤醒的环境，wake_source说的是被唤醒的类型
							
							resume_flag是唤醒请求，本消费者任务轮询检查请求，检查到有唤醒的，就计入唤醒处理，内部再根据分类进入不同的分块
							
							根据(resume_flag  ×  wake_source)分类得到：
							     「 从熄屏 」 ×  「 按键 」
							     「 从熄屏 」 ×  「 抬腕 」(真 → 恢复正常, 假 → 自产自消回熄屏)
							     「 从熄屏 」 ×  「 闹钟 」
                                 「 从STOP 」 ×  「 按键 」
							     「 从STOP 」 ×  「 抬腕 」(真 → 恢复正常, 假 → 恢复计步+自产自消回熄屏)
							     「 从STOP 」 ×  「 闹钟 」

    vTaskDelay(10ms);
}
*/
 {
	while(1)
	{

		if(pw.into_screen_off_flag  && !pw.resume_flag) // 请求熄屏：（并且没有恢复请求，可以防止临界冲突）
		{
			pw.into_screen_off_flag = 0;	// 清除请求标志位，防止重复触发

			// 打开外部中断（按键 / 抬腕（运动）唤醒源）： PA4 + PA6 的中断
				NVIC_EnableIRQ(EXTI4_IRQn);
				NVIC_EnableIRQ(EXTI9_5_IRQn);

			// 挂起显示的任务，惟独保留一个计步任务
			switch(current_page) {
        		case PAGE_HOME:    		vTaskSuspend(TaskHandle_FirstPage_Clock); break;
       			case PAGE_MENU:    		vTaskSuspend(TaskHandle_Menu); break;
       			case PAGE_SETTING: 		vTaskSuspend(TaskHandle_Setting); break;
        		case PAGE_SETTIME: 		vTaskSuspend(TaskHandle_SetTime); break;
        		case PAGE_STOPWATCH: 	vTaskSuspend(TaskHandle_Stopwatch); break;
       			case PAGE_DINO:    		vTaskSuspend(TaskHandle_Dino); break;
      			case PAGE_FLASH:   		vTaskSuspend(TaskHandle_Flash); break;
				case PAGE_MUSIC:   		vTaskSuspend(TaskHandle_Music); break;
				case PAGE_BLUEREMOTE:	vTaskSuspend(TaskHandle_BlueRemote); break;
      		    default: break;
				}
				// 熄屏
				OLED_Clear();
				OLED_Update();
		}
		


		if(pw.into_stop_flag)  // 请求停机：进入停机的请求标志已置位，要准备进 STOP
		{
			pw.into_stop_flag  = 0;	// 清零请求标志位，防止重复触发

			// 打开外部中断（按键 / 抬腕（运动）唤醒源）： PA4 + PA6 的中断
			NVIC_EnableIRQ(EXTI4_IRQn);
			NVIC_EnableIRQ(EXTI9_5_IRQn);
			
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5,GPIO_PIN_RESET);
			
			// 停机前的准备
			Prepare_To_STOP();
			
			// HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);
			
			// 进入停机
			HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON,PWR_STOPENTRY_WFI);
																													
			// 停机恢复（唤醒后从这里继续）
			/* 注意：停机恢复只能是中断、RTC闹钟响之类触发 */
			Resume_After_STOP();
			
			// HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);
			
			/* 本次唤醒来自停机 */
			pw.resume_flag = 2;  /* 给恢复请求标志位赋值 */
			continue;	// continue 后就是跳转到 while 的开头，带着resume_flag这个请求标志位，会进入下面的恢复逻辑
		}
		

		if(pw.resume_flag) // 请求恢复：要从 低功耗状态 恢复到 正常状态
		{
			// #情况1. 是从 「 熄屏，只有计步任务在运行 」 中被触发的恢复
			if(pw.resume_flag == WAKE_FROM_SCREEN_OFF)
			{
				pw.into_screen_off_flag = 0;	// 清除 熄屏请求标志位

				if(wake_source == WAKE_KEY)	// 如果是熄屏中被按键触发的恢复
				{
					pw.resume_flag = 0;		// 清除恢复标志位，避免重复触发
					wake_source = WAKE_NONE;	// 清除中断类型标志位，避免重复触发

					pw.key_open_flag = 1;	// 允许心跳任务里的按键轮询扫描

					// 关闭 PA4（EXTI4）和 PA6（EXTI9_5）中断
					NVIC_DisableIRQ(EXTI4_IRQn);     // PA4
					NVIC_DisableIRQ(EXTI9_5_IRQn);   // PA6

					pw.now_flag = NORMAL; // 置状态位为 正常状态
					restore_to_normal(0);	// 恢复到正常状态，0 = 唤醒前计步任务没被挂起（从「熄屏只跑计步」醒），不用恢复
					continue;	// 这个 continue 是为了跳过下面的恢复逻辑，直接回到 while(1) 的开头，继续轮询
				}

				else if(wake_source == WAKE_MOTION)	// 如果是熄屏中被抬腕触发的恢复
				{
					wake_source = WAKE_NONE;	// 清除中断类型标志位，避免重复触发
						
					if(MPU6050_Gesture_IsWristRaise() == 0) // 检测是否真正是抬腕 -0：未检测到抬腕（只是误入） -1：检测到抬腕
					{
						pw.resume_flag = 0; // 因为未检测到抬腕，恢复标志位重新置 0，不会再进入这个大if语块，相当于消除这个中断触发标志位
						pw.into_screen_off_flag = 1; // 因为要重进熄屏状态，所以把 请求「 熄屏，只有计步任务在运行 」的标志位重新置回 1
						pw.now_flag = SCREEN_OFF;  	// 置状态位为 熄屏只跑计步
						continue;	// 这个 continue 是为了跳过下面的恢复逻辑，直接回到 while(1) 的开头，继续轮询
						/* 上面两个标志位满足条件，直接返回while循环然后再跳到进入「 熄屏，只有计步任务在运行 」的处理函数块 */
					}
					
					/* 没进入上面的 if，说明是真正的抬腕了，而且这里是从 「 熄屏，只有计步任务在运行 」 中被触发的恢复 */
				
					/* 从「 熄屏，只有计步任务在运行 」恢复到 正常状态 的处理 */
					pw.now_flag = NORMAL; // 置状态位
					pw.resume_flag = 0;	// 重新置恢复标志位为 0，避免重复触发
					
					restore_to_normal(0);	// 恢复到正常状态，0 = 唤醒前计步任务没被挂起（从「熄屏只跑计步」醒），不用恢复
				}

				else if(wake_source == WAKE_ALR)	// 如果是熄屏中被闹钟触发的恢复
				{
					
					
				}
			}
			
			// #情况2. 从 STOP（停机）中被唤醒
			else if(pw.resume_flag == WAKE_FROM_STOP)
			{
				if(wake_source == WAKE_KEY)	// 如果是停机中被按键触发的恢复
				{
					pw.resume_flag = 0;		// 清除恢复标志位，避免重复触发
					wake_source = WAKE_NONE;	// 清除中断类型标志位，避免重复触发

					pw.key_open_flag = 1;	// 允许心跳任务里的按键轮询扫描

					// 关闭 PA4（EXTI4）和 PA6（EXTI9_5）中断
					NVIC_DisableIRQ(EXTI4_IRQn);     // PA4
					NVIC_DisableIRQ(EXTI9_5_IRQn);   // PA6

					pw.now_flag = NORMAL; // 置状态位为 正常状态
					restore_to_normal(1);	// 恢复到正常状态， 1 = 唤醒前计步任务被 Prepare_To_Sleep 挂起了（从 STOP 醒），需要恢复
					continue;	// 这个 continue 是为了跳过下面的恢复逻辑，直接回到 while(1) 的开头，继续轮询
				}

				else if(wake_source == WAKE_MOTION)	// 如果是停机中被抬腕触发的恢复
				{
					wake_source = WAKE_NONE;	// 清除中断类型标志位，避免重复触发

					if(MPU6050_Gesture_IsWristRaise() == 0) // 检测是否真正是抬腕 -0：未检测到抬腕（只是误入） -1：检测到抬腕
					{
						// 这里是没有检测到抬腕（误触发）的处理：改成进入熄屏

						pw.resume_flag = 0;	// 因为未检测到抬腕，恢复标志位重新置 0，亦即标记没有恢复，从而不会再进入那个处理运动触发中断的函数块，相当于消除这个请求标志位
						pw.into_screen_off_flag = 1;  // 手动置这个 请求进入 “熄屏只跑计步”态 的请求标志位，下次轮询检测到，就进入「熄屏只跑计步」的处理					
						pw.now_flag = SCREEN_OFF;  	// 置状态位为 熄屏只跑计步
						
						vTaskResume(TaskHandle_Step_Counting);	// 重新恢复计步任务
						// （因为从 STOP 醒，计步任务被挂起了，而我们的思路是，误触就要去进入熄屏，而不是重返 STOP）

						// 带着上面的请求标志位去跳转到while(1)的开头，继续轮询，下一次轮询就会进入「熄屏只跑计步」的处理函数块
						continue;	// 这个 continue 是为了跳过下面的恢复逻辑，直接回到 while(1) 的开头，继续轮询
					}
					/* 没进入上面的 if，说明是真正的抬腕了，而且这里是从 STOP（停机）中被唤醒 */				
					/* 从 STOP（停机）恢复到 正常状态 的处理 */
					pw.now_flag = NORMAL; // 置状态位 为 正常状态
					pw.resume_flag = 0;	// 重新置恢复标志位（请求标志位）为 0，避免重复触发
					restore_to_normal(1);	// 恢复到正常状态， 1 = 唤醒前计步任务被 Prepare_To_Sleep 挂起了（从 STOP 醒），需要恢复
				}

				else if(wake_source == WAKE_ALR)	// 如果是停机中被闹钟触发的恢复
				{

				}
			}
		}

		vTaskDelay(pdMS_TO_TICKS(10));	// 10ms轮询一次
	}
 }






// 任务函数：页面总管函数
uint8_t target_page; // 目标页面：从页面总管队列里读取到的，存放到此变量
void Task_PageManager(void *argument)
{
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5,GPIO_PIN_SET);	// 暂时未知
	
	while(1)
	{
		// ==============================================
		// 正常页面逻辑（只有不在睡眠时才执行）
		// ==============================================

		if(xQueueReceive(Queue_PageSwitch,&target_page,pdMS_TO_TICKS(10)) == pdPASS)
			// 阻塞等待页面切换消息：一旦页面管理队列有被写入，就执行，这时的 target_page 就被写入新的值了
			/* 注意：只有在页面管理队列又被写入时候才会执行以下，所以这是同步事件阻塞！*/
		{
			// ==================== 统一切换流程 ====================

			// #1. 删除【当前正在显示（current指向的）】的页面
			//    （如果接下来要切换到的是响铃页，那么当前页面「 挂起 」；如果接下来要切换到的是其他（不是响铃页），那么当前页面要「 删除 」）
			// #1.1 目标页面是响铃页
			if(target_page == PAGE_ALARM_RING)	// 如果接下来要切换到的是响铃页，那么当前页面挂起并且快照
			{
					ring_return_page = current_page; // 当前页面快照：将 current_page 快照一下存进 ring_return_page
					switch(ring_return_page)		 // 当前页面挂起：将当前页面挂起，等响铃页结束后再恢复
					{
						case PAGE_HOME:       ring_suspended_handle = TaskHandle_FirstPage_Clock; 
											  vTaskSuspend(TaskHandle_FirstPage_Clock); break;
						case PAGE_MENU:       ring_suspended_handle = TaskHandle_Menu;
						 					  vTaskSuspend(TaskHandle_Menu); break;
						case PAGE_SETTING:    ring_suspended_handle = TaskHandle_Setting; 
											  vTaskSuspend(TaskHandle_Setting); break;
						case PAGE_SETTIME:    ring_suspended_handle = TaskHandle_SetTime; 
											  vTaskSuspend(TaskHandle_SetTime); break;
						case PAGE_STOPWATCH:  ring_suspended_handle = TaskHandle_Stopwatch; 
										      vTaskSuspend(TaskHandle_Stopwatch); break;
						case PAGE_DINO:       ring_suspended_handle = TaskHandle_Dino; 
											  vTaskSuspend(TaskHandle_Dino); break;
						case PAGE_FLASH:      ring_suspended_handle = TaskHandle_Flash; 
											  vTaskSuspend(TaskHandle_Flash); break;
						case PAGE_MUSIC:      ring_suspended_handle = TaskHandle_Music; 
											  vTaskSuspend(TaskHandle_Music); break;
						case PAGE_BLUEREMOTE: ring_suspended_handle = TaskHandle_BlueRemote; 
											  vTaskSuspend(TaskHandle_BlueRemote); break;
						default: break;
					}
			}
			// #1.2 目标页面非响铃页
			else	// 如果接下来要切换到的是其他（不是响铃页），那么当前页面要删掉
			{
					switch(current_page)		// 当前页面挂起
					{
						case PAGE_HOME: 	   vTaskDelete(TaskHandle_FirstPage_Clock); break;
						case PAGE_MENU:        vTaskDelete(TaskHandle_Menu); break;
						case PAGE_SETTING:     vTaskDelete(TaskHandle_Setting); break;
						case PAGE_SETTIME:     vTaskDelete(TaskHandle_SetTime); break;
						case PAGE_STOPWATCH:   vTaskDelete(TaskHandle_Stopwatch); break;
						case PAGE_DINO:  	   vTaskDelete(TaskHandle_Dino); break;
						case PAGE_FLASH:       vTaskDelete(TaskHandle_Flash); break;
						case PAGE_MUSIC:       vTaskDelete(TaskHandle_Music); break;
						case PAGE_BLUEREMOTE:  vTaskDelete(TaskHandle_BlueRemote); break;
						case PAGE_ALARM_SET:   vTaskDelete(TaskHandle_Alarm_Set_UI); break;
						case PAGE_ALARM_RING:  vTaskDelete(TaskHandle_Alarm_Ring); break;
						default: break;
					}
			}
			
			
			// #2.更新当前页面索引
			current_page = target_page;
			
			// #3.打开目标页面
			//    （如果当前页面是响铃页，那么“打开目标页面”就是「 恢复 」响铃页之前的页面；如果当前页面非响铃页，那么“打开目标页面”就是「 创建 」目标页面）
			// #3.1 当前页面是响铃页
			if(ring_suspended_handle != NULL && target_page == ring_return_page)	// 当前页面是响铃页，那么把之前页面恢复
			{
					vTaskResume(ring_suspended_handle);	// 按之前「 目标页面是响铃页 」时候的处理对之前页面的快照去恢复响铃页之前的页面
					ring_suspended_handle = NULL;	// 恢复后清空快照
			}
			// #3.2 当前页面非响铃页
			else
			{
				switch(target_page)	// 按照目标页面索引，创建对应的页面任务
				{
						case PAGE_HOME: 	 xTaskCreate( FirstPage_Clock,"Task_FirstPage_Clock", 128*2,NULL,(osPriority_t) osPriorityNormal + 1,&TaskHandle_FirstPage_Clock);
																break;
						case PAGE_MENU:    	 xTaskCreate( Menu,"Task_Menu",128*2,NULL,(osPriority_t) osPriorityNormal + 1,&TaskHandle_Menu);
																break;
						case PAGE_SETTING:   xTaskCreate( SettingPage, "Task_SettingPage",128*2, NULL, (osPriority_t) osPriorityNormal + 1, &TaskHandle_Setting);
																break;
						case PAGE_SETTIME:   xTaskCreate( SetTime,"Task_SetTime",128*3,NULL,(osPriority_t) osPriorityNormal + 1,&TaskHandle_SetTime);
																break;
						case PAGE_STOPWATCH: xTaskCreate( stopwatch,"Task_stopwatch",128*3,NULL,(osPriority_t) osPriorityNormal + 1,&TaskHandle_Stopwatch); 
																break;
						case PAGE_DINO:      xTaskCreate( dinopage,"Task_dinopage", 128*4,NULL,(osPriority_t) osPriorityNormal + 1,&TaskHandle_Dino);
																break;
						case PAGE_FLASH:     xTaskCreate( flashpage,"Task_flashpage",128*2,NULL,(osPriority_t) osPriorityNormal + 1,&TaskHandle_Flash);
																break;
						case PAGE_MUSIC:     xTaskCreate( musicpage,"Task_musicpage",128*4,NULL,(osPriority_t) osPriorityNormal + 1,&TaskHandle_Music);
																break;
						case PAGE_BLUEREMOTE:xTaskCreate( gyro_remote_page,"Task_gyro_remote_page",128*4,NULL,(osPriority_t) osPriorityNormal + 1,&TaskHandle_BlueRemote);
																break;
						case PAGE_ALARM_SET: xTaskCreate(Alarm_Set_UI, "Task_Alarm_Set_UI", 128*2, NULL, (osPriority_t)osPriorityNormal + 1, &TaskHandle_Alarm_Set_UI);
																break;
						case PAGE_ALARM_RING:xTaskCreate(Alarm_Ring, "Task_Alarm_Ring", 128*2, NULL, (osPriority_t)osPriorityNormal + 1, &TaskHandle_Alarm_Ring);
																break;
						default:
																break;
				}
			}
		}
		
		// RTOS延时
		vTaskDelay(pdMS_TO_TICKS(10));
	}	
	
}





/* 外部中断回调函数 */
// 生产者（置请求标志位）
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if(GPIO_Pin == GPIO_PIN_1) // MPU6050 的运动中断
	{
		wake_source = WAKE_MOTION;	// 标记中断类型标志位 为 运动中断

		if(pw.now_flag == SCREEN_OFF) // 是从  “熄屏，只有计步任务在运行”  中触发的 运动中断
		{
			pw.resume_flag = 1;	// 置 恢复请求标志位 为 1
		}
		else if(pw.now_flag == STOP) // 是从  “停机”  中触发的 运动中断
		{
			pw.resume_flag = 2;	// 置 恢复请求标志位 为 2
		}
	}
	
	if(GPIO_Pin == GPIO_PIN_4)	// 按键（开机键）的中断
	{
		wake_source = WAKE_KEY;	// 标记中断类型标志位 为 按键中断
		
		if(pw.now_flag == SCREEN_OFF) // 是从  “熄屏，只有计步任务在运行”  中触发的 按键中断
		{
			pw.resume_flag = 1;	// 置 恢复请求标志位 为 1
		}
		else if(pw.now_flag == STOP) // 是从  “停机”  中触发的 按键中断
		{
			pw.resume_flag = 2;	// 置 恢复请求标志位 为 2
		}
	}

}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */


	
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_RTC_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
	
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);  // 只开这一次！
	Buzzer_SetFreq(0);     // 上电立刻静音

	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_13,GPIO_PIN_SET); // 上电立刻拉高 PB13

	My_Init();

	uint8_t n=0;
	

	
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	
	
  while (1)
  {
	

		
		
		
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
	
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_RTC|RCC_PERIPHCLK_ADC;
  PeriphClkInit.RTCClockSelection = RCC_RTCCLKSOURCE_LSI;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */




/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
	
	if (htim->Instance == TIM3) {
    My_TIM3_IRQHandler();
  }
	
  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
