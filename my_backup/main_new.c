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

////////////#include "cmsis_os2.h"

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


extern uint8_t game_Flag;//引入这个判断游戏是否在进行的标志 ?

extern int press_time;
extern int Key_Num;


/* time_count_flag（见 pw.time_count_flag）：标记处于“熄屏只跑计步”态，由心跳任务置位、页面管理任务据此熄屏 */




uint8_t test_MPU6050_Gesture_IsWristRaise = 0;

/*各任务函数的任务句柄*/

// 计步任务
TaskHandle_t TaskHandle_Step_Counting;

// 各页面任 ?
TaskHandle_t TaskHandle_FirstPage_Clock;/*首页光标操作任务函数句柄*/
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


// 当前正在显示的页 ?
uint8_t current_page;
QueueHandle_t Queue_PageSwitch;//页面总管队列的队列句 ?
QueueHandle_t Queue_Menu_Current_Page;//各个页面之间共用的滑动菜单当前指向的页面的标志的队列的队列句 ?


/*全局变量*/
/*
三个状 ? ：
显示任务、计步任务都在跑 			pw.now_flag == 0
熄屏，只有计步任务在运行			pw.now_flag == 1
进入停机											pw.now_flag == 2
*/
/*
状 ? ：
 ? 熄屏，只有计步任务在运行的状 ? 抬腕中断 恢复 ? 正常状 ??				pw.resume_flag == 1
 ? 停机 													抬腕中断 恢复 ? 正常状 ??				pw.resume_flag == 2
*/


uint8_t key_irq = 0;//按键触发的，要从“熄屏，只有计步任务在运行 ? 中恢复过来的标志位，在页面管理任务里轮询检 ?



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

void Prepare_To_Sleep(void);
void Resume_After_Sleep(void);

extern void key_irq_function(void);


/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


// 按键中断的处理函数

void key_irq_function(void)
{
	key_irq = 1;
}


//函数：程序初始化
/*
说明：用于main函数的初始化，也用于停机被唤醒后的恢复初始化
*/
uint8_t first_open_flag = 1;//初次 ?机标志位，防止按 ?按键3 ?机导致一 ?机就跳转到菜单界面 ??	1 - 初次 ? ?
void My_Init(void)
{
	extern QueueHandle_t Queue_Alarm_Manager;	// 闹钟管理队列的队列句 ?
	
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_13,GPIO_PIN_SET);//弿机马上给CTL ?1
	
	pw.ScreenOnTime = 5;
	
	OLED_Init();
	MyRTC_Init();//弿启RTC
	HAL_TIM_Base_Start_IT(&htim2);//启动TIM2，开启TIM2中断
		HAL_Delay(500);
	MPU6050_Init();
		HAL_Delay(500);
	MPU6050_EnableMotionInterrupt();// ?启MPU6050的运动中 ?
	
	Buzzer_SetFreq(0);
	
	filter_init();		//均忼滤波器初始匿
	peak_newvalue_init(&peak);
	sample_count=0;
	pw.loop_test_flag=0;
	uint8_t i = 'A';
	
	first_open_flag = 1;
	
	
	Queue_Alarm_Manager = xQueueCreate(4,sizeof(AlarmMsg_t));	// 创建闹钟管理队列
	
	Alarm_Load();	// 反序列化给g_alarm写入存在BKP寄存器的值（g_alarm  ? BKP 恢复 ?
	Alarm_Apply();
	Snooze_Load();	// 反序列化从DR4寄存器得到贪睡状态snooze结构体（snooze  ? BKP 恢复 ?
	
	// 关闭 PA4（EXTI4） ? PA6（EXTI9_5）中 ?
	NVIC_DisableIRQ(EXTI4_IRQn);     // PA4
	NVIC_DisableIRQ(EXTI9_5_IRQn);   // PA6
	
	
}

extern int press_time;	/*引自Key.c*/








// 系统心跳任务（vHeartbeatTask）：每 1ms 唤醒一次，负责亮屏计时、熄屏/STOP 判定、按键扫描
void vHeartbeatTask(void *argument)
{
	while(1)
	{
			pw.Tick++;  // 自定义系统毫秒时钟 +1（每次唤醒后归零）

// open_time++;//（已废弃：亮屏计时改用 pw.time_count_ms）

			
			/*用于记录亮屏时间---------------------*/
			
			pw.time_count_ms++;
			if(pw.time_count_ms>=1000)
			{
				pw.time_count_ms=0;
				pw.time_count_s++;
				pw.if_count = 0;	// if_count 是本秒是否有新步数，每秒归零：不管亮屏还是熄屏仅跑计步，每过 1 秒都把 if_count 清零

				if(pw.time_count_flag == 1) /* 处于“熄屏只跑计步”态时，每秒判断这一秒有无新步数；无则 no_step_count+1 */
				{
					pw.time_count_s = 0;	// 因为已经进入「熄屏只跑计步」态，每 1s 进一次这里的时候都要在这里把「“无操作+无新步数” 下 亮屏持续了多少秒」归零
					if(pw.if_count == 0)//如果if_count等于0，亦即在最近一秒内，没有新步数出现
					{
						pw.no_step_count++;	// 给 no_step_count（连续无新步数的秒数）加一
					}
				}
			}
			
			if(pw.if_count)  // 一旦检测到新步数，连续无步数计数清零（不连续了）
			{
				pw.no_step_count = 0;  //  no_step_count（连续无新步数的秒数）先归零
			}

			if(pw.time_count_s >= pw.ScreenOnTime && pw.ScreenOff_Permit == 0) /* 屏幕亮屏超过 3s 且允许进入熄屏 则进入熄屏 */
			{
				// 打开 PA4 + PA6 的中断（按键 / 抬腕唤醒源）
				NVIC_EnableIRQ(EXTI4_IRQn);
				NVIC_EnableIRQ(EXTI9_5_IRQn);
				
				pw.key_open_flag = 0;	// 是否被按键触发恢复的标志位先置 0
				pw.time_count_flag = 1;	// 标着当前处于“熄屏只跑计步“态
				pw.now_flag = 1; // 置状态位
			}
			
			if(pw.no_step_count >= 10)  // 连续约 10 秒无新步数 → 进入 STOP（前提：未被 ScreenOff_Permit 禁止）
			{
				// 打开 PA4 + PA6 的中断（按键 / 抬腕唤醒源）
				NVIC_EnableIRQ(EXTI4_IRQn);
				NVIC_EnableIRQ(EXTI9_5_IRQn);
				
				pw.key_open_flag = 0;
				pw.no_step_count = 0;//先归 ?
				pw.into_stop_flag = 1;//要进入停机了
				pw.now_flag = 2;//置状态位
			}
			
		
			/*---------------------用于记录亮屏时间*/
			
			pw.loop_test_flag++;//计步用的采样周期
			
			if(pw.key_open_flag)
			{
				Key_Tick();  // 扫描 3 个按键哪个被按下

			}
			
			Key3_Tick();  // 单独检测 Key3 是否长按

			if(game_Flag==1)  // 游戏进行中才执行游戏时钟分频
			{
				Dino_Tick();
			}
		
			if(press_time >= 2000)	//识别到长按关机键
			{
				press_time = 0;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_13,GPIO_PIN_RESET);  // 关机业务：CTL（PB13）拉低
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
/* 创建“系统心跳”任务：负责亮屏计时、熄屏/STOP 判定、按键扫描 */

	 xTaskCreate(vHeartbeatTask, "HeartbeatTask", 128, NULL, osPriorityNormal, NULL);
	
	/*创建页面总管队列*/
	Queue_PageSwitch = xQueueCreate(10,sizeof(uint8_t));//创建页面总管队列
	
	//  创建页面总管任务（优先级24 ?	//到freertos.c写给默认任务 ?
  xTaskCreate(Task_PageManager, "Manager", 128, NULL, (osPriority_t) osPriorityNormal - 1, NULL);

	// 创建闹钟管理任务
  xTaskCreate(Alarm_Manager, "Alarm_Manager", 128, NULL, (osPriority_t) osPriorityNormal - 1, NULL);
	
	/*创建计步任务*/
	xTaskCreate(step_counting_function,"task_step_counting", 128*4,NULL,(osPriority_t) osPriorityNormal + 1,&TaskHandle_Step_Counting);
	
	current_page = 0;//随便给个不是PAGE_XX的 ??
	
	
	//发 ? 数据到页面管理列表
	My_Send_Task_Queue(PAGE_HOME);
	pw.ScreenOff_Permit = 0;

	

	vTaskDelete(NULL);
	
	
	while(1)
	{
		osDelay(1);
	}
}






// 函数：进入睡眠状态的准备
void Prepare_To_Sleep(void)
{

	
// 1. 挂起调度器，停止任务切换

    vTaskSuspendAll();
		/* 调度器被挂起，所有任务冻结，不再被调度 */

	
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
		 	  case PAGE_BLUEREMOTE: vTaskSuspend(TaskHandle_BlueRemote); break;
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

void Resume_After_Sleep(void)
{
    pw.time_count_flag = 0;
    pw.time_count_ms = 0;	
    pw.time_count_s = 0;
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




uint8_t test=0;
uint8_t target_page;//用于存放从页面 ? 管队列里读取到的数 ?




//函数：页面 ? 管函数
void Task_PageManager(void *argument)
{
	/* ?机先显示首页*/

	
//	vTaskResume(TaskHandle_FirstPage_Clock);//把首页任务从挂起列表搞出 ?
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5,GPIO_PIN_SET);
	
	while(1)
	{
		
		if(key_irq)
		{
			key_irq = 0;
			NVIC_DisableIRQ(EXTI4_IRQn);     // PA4
			NVIC_DisableIRQ(EXTI9_5_IRQn);   // PA6
			
			/*模拟运动触发恢复*/
			
			pw.no_step_count = 0;
			pw.into_stop_flag = 0;
			pw.now_flag = 0;//置状态位
			pw.resume_flag = 0;
			pw.time_count_flag = 0;
			pw.time_count_flag = 0;
			pw.time_count_s = 0;
			pw.time_count_ms  = 0;
			
			/*恢复当前任务*/
			switch(current_page)
			{
				case PAGE_HOME:    		vTaskResume(TaskHandle_FirstPage_Clock); break;
				case PAGE_MENU:    		vTaskResume(TaskHandle_Menu); break;
				case PAGE_SETTING: 		vTaskResume(TaskHandle_Setting); break;
				case PAGE_SETTIME: 		vTaskResume(TaskHandle_SetTime); break;
				case PAGE_STOPWATCH: 	vTaskResume(TaskHandle_Stopwatch); break;
				case PAGE_DINO:    		vTaskResume(TaskHandle_Dino); break;
				case PAGE_FLASH:   		vTaskResume(TaskHandle_Flash); break;
				case PAGE_MUSIC:   		vTaskResume(TaskHandle_Music); break;
				case PAGE_BLUEREMOTE: vTaskResume(TaskHandle_BlueRemote); break;
				default: break;
			}
			
			vTaskDelay(pdMS_TO_TICKS(300));
			
			pw.key_open_flag = 1;
		}
		
		if(pw.time_count_flag == 1 && pw.resume_flag == 0)//从正常状态到屏幕超时，熄屏只跑一个计步，其他任务全部挂起
		{
			// 挂起显示的任务，惟独保留 ?个计步任 ?
			switch(current_page) {
        case PAGE_HOME:    		vTaskSuspend(TaskHandle_FirstPage_Clock); break;
        case PAGE_MENU:    		vTaskSuspend(TaskHandle_Menu); break;
        case PAGE_SETTING: 		vTaskSuspend(TaskHandle_Setting); break;
        case PAGE_SETTIME: 		vTaskSuspend(TaskHandle_SetTime); break;
        case PAGE_STOPWATCH: 	vTaskSuspend(TaskHandle_Stopwatch); break;
        case PAGE_DINO:    		vTaskSuspend(TaskHandle_Dino); break;
        case PAGE_FLASH:   		vTaskSuspend(TaskHandle_Flash); break;
				case PAGE_MUSIC:   		vTaskSuspend(TaskHandle_Music); break;
				case PAGE_BLUEREMOTE: vTaskSuspend(TaskHandle_BlueRemote); break;
        default: break;
														}
				OLED_Clear();
				OLED_Update();
				
		}
		
		
		if(pw.resume_flag)//运动触发（有走动的动作就会触发）
		{
			pw.time_count_flag = 0;
			pw.time_count_s = 0;
			pw.time_count_ms  = 0;
			
			// #1.是从“熄屏，只有计步任务在运行中被触 ?
			if(pw.resume_flag == 1)
			{
				/*判断是否抬腕*//*暂改*/
				if(MPU6050_Gesture_IsWristRaise() == 0)//未检测到抬腕 
				{
					pw.resume_flag = 0;//说明没恢复，不会再进入这个大if语块，相当于消除这个触发标志 ?
					pw.time_count_flag = 1;//标志位手动恢复置 ?
					continue;
					/*上面两个标志位满足条件，直接跳到又进入一次任务挂起 ? 熄屏只跑一个计步任 ?*/
				}
				/* ?测到抬腕*/
				/*要从“熄屏，只有计步任务在运行 ? 恢复正 ?*/
				pw.now_flag = 0;//置状态位
				pw.resume_flag = 0;
					/*恢复当前任务*/
////////////////				vTaskResume(TaskHandle_Step_Counting);/*注意：这里计步任务也要恢复，因为是从停机恢复 ?*/
				switch(current_page)
				{
					case PAGE_HOME:    		vTaskResume(TaskHandle_FirstPage_Clock); break;
					case PAGE_MENU:    		vTaskResume(TaskHandle_Menu); break;
					case PAGE_SETTING: 		vTaskResume(TaskHandle_Setting); break;
					case PAGE_SETTIME: 		vTaskResume(TaskHandle_SetTime); break;
					case PAGE_STOPWATCH: 	vTaskResume(TaskHandle_Stopwatch); break;
					case PAGE_DINO:    		vTaskResume(TaskHandle_Dino); break;
					case PAGE_FLASH:   		vTaskResume(TaskHandle_Flash); break;
					case PAGE_MUSIC:   		vTaskResume(TaskHandle_Music); break;
					case PAGE_BLUEREMOTE: vTaskResume(TaskHandle_BlueRemote); break;
					default: break;
				}
			}
			// #2. 从 STOP（停机）中被唤醒

			else if(pw.resume_flag == 2)
			{
				/*不用管，反正停机恢复后是 ? 进入停机 的代码后面开始运行，只要置个标志位就行了*/
			}
			
		}
		
		if(pw.into_stop_flag == 1)  // 进入停机标志已置位，准备进 STOP

		{
			pw.into_stop_flag  = 0;
			
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5,GPIO_PIN_RESET);
			
			//停机前的准备
			Prepare_To_Sleep();
			
////////			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);
			
			//进入停机
			HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON,PWR_STOPENTRY_WFI);
																													
			// 停机恢复（唤醒后从这里继续）

			Resume_After_Sleep();
			
////////			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);
			
			/*本次唤醒来自停机*/
			pw.resume_flag = 2;  /* 本次唤醒来自 STOP */

			
			if(MPU6050_Gesture_IsWristRaise() == 0)//未检测到抬腕 /*暂改*/
			{
				pw.resume_flag = 0;
				pw.time_count_flag = 1;  // 标志位手动恢复

				vTaskResume(TaskHandle_Step_Counting);  /* 计步任务也要恢复（从 STOP 唤醒） */

				pw.now_flag = 1;  // 设置状态位

				continue;
				/* 满足条件则直接 continue，重新进入“熄屏只跑计步”状态 */

			}
			
			 // 恢复之前挂起的任务

			vTaskResume(TaskHandle_Step_Counting);
			switch(current_page) {
        case PAGE_HOME:   		 vTaskResume(TaskHandle_FirstPage_Clock); break;
        case PAGE_MENU:   		 vTaskResume(TaskHandle_Menu); break;
        case PAGE_SETTING:		 vTaskResume(TaskHandle_Setting); break;
        case PAGE_SETTIME:		 vTaskResume(TaskHandle_SetTime); break;
        case PAGE_STOPWATCH:	 vTaskResume(TaskHandle_Stopwatch); break;
        case PAGE_DINO:   		 vTaskResume(TaskHandle_Dino); break;
        case PAGE_FLASH:  		 vTaskResume(TaskHandle_Flash); break;
				case PAGE_MUSIC:  		 vTaskResume(TaskHandle_Music); break;
				case PAGE_BLUEREMOTE:  vTaskResume(TaskHandle_BlueRemote); break;
				
        default: break;
			/*准备恢复亮屏*/
				pw.now_flag = 0;
				pw.time_count_flag = 0;
				pw.time_count_s = 0;
				pw.time_count_ms = 0;
				

    }
			
			
		}
		
		else
		{
		// ==============================================
		// 正常页面逻辑（只有不在睡眠时才执行）
		// ==============================================
			if(xQueueReceive(Queue_PageSwitch,&target_page,pdMS_TO_TICKS(10)) == pdPASS)
				/*注意！：只有在那个队列又被写入时候才会执行以下， ?以这是同步事件阻塞！*/
				//阻塞等待页面切换消息：一旦有队列有被写入，就执行，这时的target_page就被写入新的值了
			{
	
				// ==================== 统一切换流程 ====================
				// #1. 删除【当前正在显示（current指向的）】的页面 （如果接下来要切换到的是响铃页，那么当前页面挂起；如果接下来要切换到的是其他（不是响铃页），那么当前页面要删掉）
				if(target_page == PAGE_ALARM_RING)	// 如果接下来要切换到的是响铃页，那么当前页面挂起
				{
						ring_return_page = current_page; // 将 current_page 快照一下存进 ring_return_page
						switch(ring_return_page)
						{
								case PAGE_HOME:       ring_suspended_handle = TaskHandle_FirstPage_Clock; vTaskSuspend(TaskHandle_FirstPage_Clock); break;
								case PAGE_MENU:       ring_suspended_handle = TaskHandle_Menu; vTaskSuspend(TaskHandle_Menu); break;
								case PAGE_SETTING:    ring_suspended_handle = TaskHandle_Setting; vTaskSuspend(TaskHandle_Setting); break;
								case PAGE_SETTIME:    ring_suspended_handle = TaskHandle_SetTime; vTaskSuspend(TaskHandle_SetTime); break;
								case PAGE_STOPWATCH:  ring_suspended_handle = TaskHandle_Stopwatch; vTaskSuspend(TaskHandle_Stopwatch); break;
								case PAGE_DINO:       ring_suspended_handle = TaskHandle_Dino; vTaskSuspend(TaskHandle_Dino); break;
								case PAGE_FLASH:      ring_suspended_handle = TaskHandle_Flash; vTaskSuspend(TaskHandle_Flash); break;
								case PAGE_MUSIC:      ring_suspended_handle = TaskHandle_Music; vTaskSuspend(TaskHandle_Music); break;
								case PAGE_BLUEREMOTE: ring_suspended_handle = TaskHandle_BlueRemote; vTaskSuspend(TaskHandle_BlueRemote); break;
								default: break;
						}
				}
				else	// 如果接下来要切换到的是其他（不是响铃页），那么当前页面要删掉
				{
						switch(current_page)
								{
									case PAGE_HOME: 		   vTaskDelete(TaskHandle_FirstPage_Clock); break;
									case PAGE_MENU:        vTaskDelete(TaskHandle_Menu); break;
									case PAGE_SETTING:     vTaskDelete(TaskHandle_Setting); break;
									case PAGE_SETTIME:     vTaskDelete(TaskHandle_SetTime); break;
									case PAGE_STOPWATCH:   vTaskDelete(TaskHandle_Stopwatch); break;
									case PAGE_DINO:  		   vTaskDelete(TaskHandle_Dino); break;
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
				if(ring_suspended_handle != NULL && target_page == ring_return_page)	// 当前页面是响铃页，那么把之前页面恢复
				{
						vTaskResume(ring_suspended_handle);
						ring_suspended_handle = NULL;
				}
				else
				{
					switch(target_page)
					{
							case PAGE_HOME: 	   xTaskCreate( FirstPage_Clock,"Task_FirstPage_Clock", 128*2,NULL,(osPriority_t) osPriorityNormal + 1,&TaskHandle_FirstPage_Clock);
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
		}
		
			//RTOS延时
		vTaskDelay(pdMS_TO_TICKS(10));
		
	}
}





/*外部中断回调函数*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if(GPIO_Pin == GPIO_PIN_1)//是外部中 ?1触发 ?
	{
		pw.time_count_flag = 0;
		pw.time_count_s = 0;
		pw.time_count_ms  = 0;
		if(pw.now_flag == 1)//是从“熄屏，只有计步任务在运行 ? 中被触发中 ?
		{
			pw.resume_flag = 1;
		}
		else if(pw.now_flag == 2)//是从“停机 ? 中被触发中 ?
		{
			pw.resume_flag = 2;
		}
	}
	
	if(GPIO_Pin == GPIO_PIN_4)
	{
		key_irq = 1;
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

	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_13,GPIO_PIN_SET);//弿机马上给CTL ?1

	My_Init();

	uint8_t n=0;
	



//////			xTaskCreate(step_counting_function, // 函数指针, 任务函数
//////							"step_counting_function", // 任务的名 ?
//////							4096, // 栈大 ?,单位为word,10表示40字节
//////							NULL, // 调用任务函数时传入的参数
//////							 (osPriority_t) osPriorityNormal,    // 优先 ?
//////							&handle_step_counting_function); // 任务句柄, 以后使用它来操作这个任务
	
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
	
//////////		Clkflag1=FirstPage_Clock();/*进入主页光标操作函数*/
//////////		if(Clkflag1==1){Menu();}/*进入菜单界面光标操作*/
//////////		else if(Clkflag1==2){SettingPage();}/*进入“设置⿝界面光标操使*/
//////////		else{}
	
		/*【任务函数测试 ? 主页任务函数测 ?*/
//		My_Main();
		
		/*【任务函数测试 ? 计步任务函数测 ?*/
//		step_counting_function();
		
		

		

		/*抬腕亮屏测试------------------------------*/

////////////		if(pw.time_count_flag == 1)
////////////		{
////////////			Enter_StopMode();
////////////			
////////////			/*(((((((((((((原测试GetTick位置)))))))))))))*/
////////////		
////////////			if(MPU6050_Gesture_IsWristRaise() == 0)//未检测到抬腕
////////////			{
////////////				pw.time_count_flag = 1;//标志位手动恢复置 ?
////////////				continue;
////////////			}

////////////		}
////////////		else
////////////		{
////////////			//显示东西 ?
////////////			n++;
////////////			OLED_Clear();
////////////			OLED_Printf(0,0,OLED_8X16,"run!s:%d flag:%d",pw.time_count_s,pw.time_count_flag);
////////////			OLED_Update();
////////////		
////////////		}
////////////			

		/*------------------------------抬腕亮屏测试*/

		
		
////////		/*计步测试-----------------------*/
////////		if(pw.loop_test_flag >= 50)
////////		{
////////			pw.loop_test_flag=0;
////////			Step_Counting();
////////			OLED_Clear();
////////			OLED_Printf(0,0,OLED_8X16,"Step:%d",step_count);
////////			OLED_Update();
////////		}
		/*
		使用注解 ?
		在循环里调用Step_Counting()函数，即可开始采样MPU6050数据同时进行计步 ?
		循环周期（也就是函数调用周期）大 ?40ms即可 ?
		*/
		/*-----------------------计步测试*/


		
		
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
	
////////	////////////			/*测试用：测试GetTick()函数是否正常---------------------------------------------*/
////////////////////////////////////////////////////			uint32_t start = GetTick();
////////////////////////////////////////////////////			uint32_t now = 0;
////////////////////////////////////////////////////			uint32_t last = 0;

////////////////////////////////////////////////////			HAL_Delay(800);
////////////////////////////////////////////////////			
////////////////////////////////////////////////////			last = now;			
////////////////////////////////////////////////////			now = GetTick();
////////////////////////////////////////////////////			OLED_Clear();
////////////////////////////////////////////////////			OLED_Printf(0,0,OLED_8X16,"tick:%d",now - last);
////////////////////////////////////////////////////			OLED_Printf(0,16,OLED_8X16,"s:%d n:%d",start,now);
////////////////////////////////////////////////////			OLED_Printf(0,32,OLED_8X16,"l:%d",last);
////////////////////////////////////////////////////			OLED_Update();
////////////////////////////////////////////////////			HAL_Delay(800);

////////////////////////////////////////////////////			last = now;			
////////////////////////////////////////////////////			now = GetTick();
////////////////////////////////////////////////////			OLED_Clear();
////////////////////////////////////////////////////			OLED_Printf(0,0,OLED_8X16,"tick:%d",now - last);
////////////////////////////////////////////////////			OLED_Printf(0,16,OLED_8X16,"s:%d n:%d",start,now);
////测试 原位 ? crtl+F搜：“原测试GetTick位置 ?///////			OLED_Printf(0,32,OLED_8X16,"l:%d",last);
////测试 原位 ? crtl+F搜：“原测试GetTick位置 ?///////			OLED_Update();
////测试 原位 ? crtl+F搜：“原测试GetTick位置 ?///////			HAL_Delay(800);
////测试 原位 ? crtl+F搜：“原测试GetTick位置 ?///////			
////测试 原位 ? crtl+F搜：“原测试GetTick位置 ?///////			last = now;			
////测试 原位 ? crtl+F搜：“原测试GetTick位置 ?///////			now = GetTick();
////测试 原位 ? crtl+F搜：“原测试GetTick位置 ?///////			OLED_Clear();
////测试 原位 ? crtl+F搜：“原测试GetTick位置 ?///////			OLED_Printf(0,0,OLED_8X16,"tick:%d",now - last);
////测试 原位 ? crtl+F搜：“原测试GetTick位置 ?///////			OLED_Printf(0,16,OLED_8X16,"s:%d n:%d",start,now);
////测试 原位 ? crtl+F搜：“原测试GetTick位置 ?///////			OLED_Printf(0,32,OLED_8X16,"l:%d",last);
////测试 原位 ? crtl+F搜：“原测试GetTick位置 ?///////			OLED_Update();
////////////////////////////////////////////////////			HAL_Delay(800);
////////////////////////////////////////////////////			
////////////////////////////////////////////////////			last = now;			
////////////////////////////////////////////////////			now = GetTick();
////////////////////////////////////////////////////			OLED_Clear();
////////////////////////////////////////////////////			OLED_Printf(0,0,OLED_8X16,"tick:%d",now - last);
////////////////////////////////////////////////////			OLED_Printf(0,16,OLED_8X16,"s:%d n:%d",start,now);
////////////////////////////////////////////////////			OLED_Printf(0,32,OLED_8X16,"l:%d",last);
////////////////////////////////////////////////////			OLED_Update();
////////////////////////////////////////////////////			HAL_Delay(800);
////////////////////////////////////////////////////			/*---------------------------------------------测试用：测试GetTick()函数是否正常*/
////////////////////////////////////////						
//////////////////////////////////////////////////			//做抬腕判 ? 
//////////////////////////////////////////////////			if(MPU6050_Gesture_IsWristRaise() == 0)//如果未检测到抬腕
//////////////////////////////////////////////////			{
//////////////////////////////////////////////////				pw.time_count_flag = 1;//重新手动置一
//////////////////////////////////////////////////				continue;
//////////////////////////////////////////////////			}
	
	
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
