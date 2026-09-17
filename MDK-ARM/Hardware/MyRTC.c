#include "stm32f1xx_hal.h"
#include "rtc.h"
#include "time.h"
#include "queue.h"

extern RTC_HandleTypeDef hrtc;

#define MYRTC_FLAG 0xA5A5

int MyRTC_Time[] = {2026, 3, 22, 9, 27, 50,5};	//extern
int MyRTC_Time_Init[] = {2026, 3, 22, 9, 27, 50,5};	

//如果LSE无法起振导致程序卡死在初始化函数中
//可将CubeMx里使用LSI当作RTCCLK
//但是LSI无法由备用电源供电，故主电源掉电时，RTC走时会暂停

/*
VBAT 不需要在 CubeMX 里点开关，也不需要你写代码开启！
VBAT 是硬件自动的
*/


/* RTC的本质就是一个靠VBAT供电的定时器（外加其他比如闹钟寄存器这样的集训期） */

/*
在备份域（Backup Domain）里有多个备份寄存器
亦即BKP_DRx
用HAL_RTCEx_BKUPRead()函数从指定的RTC备份数据寄存器读取数据
用HAL_RTCEx_BKUPWrite()函数将数据写入指定的RTC备份寄存器里去
*/

/*
BKP 备份寄存器 和 RTC 是【两个独立功能模块】，但是它们被打包放在同一个「备份域（Backup Domain）」里面，共用 VBAT 后备电源、共用访问解锁机制
*/

void MyRTC_SetTime(void);
void MyRTC_Init_Time(void);


/*函数：初次开启RTC，初始化RTC-------------------------------------------------------------------------------*/
void MyRTC_Init(void)
{
	HAL_PWR_EnableBkUpAccess();//开启备份域访问权限（因为平时要防止误写 BKP/RTC，所以都是备份域这整个都是被锁起来的）


	if(HAL_RTCEx_BKUPRead(&hrtc,RTC_BKP_DR1) != MYRTC_FLAG)//判断是否为初次开启RTC，如果是第一次开启，设置初始时间，写入记号
	{		 
			/*这是从rtc.c复制过来的cubemx自动生成的初始化函数-------------*/
			if (HAL_RTC_Init(&hrtc) != HAL_OK)
			{
				Error_Handler();
			}
			/*----------------从rtc.c复制过来的cubemx自动生成的初始化函数*/
		
		//设置初始时间
		MyRTC_Init_Time();
		
		//写入BKP，说明是第一次开启
		HAL_RTCEx_BKUPWrite(&hrtc,RTC_BKP_DR1, MYRTC_FLAG);
	}
	else
	{
			MyRTC_SetTime();//给RTC设置时间（把 全局数组变量MyRTC_Time[]的内容 写入 RTC的counter里）
	}
}
/*------------------------------------------------------------------------------函数初次开启RTC，初始化RTC-*/




/*函数：给RTC初始化时间-----------------------------------------------------------------------------*/
// （把 全局数组变量MyRTC_Time_Init[]的内容 写入 RTC的counter里）
void MyRTC_Init_Time(void)
{		
	RTC_TimeTypeDef sTime={0};//定义HAL库要的结构体sTime
	RTC_DateTypeDef dTime={0};//定义HAL库要的结构体dTime
	sTime.Hours = MyRTC_Time_Init[3];
	sTime.Minutes = MyRTC_Time_Init[4];
	sTime.Seconds = MyRTC_Time_Init[5];
	
	dTime.Year = MyRTC_Time_Init[0] - 2000;
	dTime.Month = MyRTC_Time_Init[1];
	dTime.WeekDay = MyRTC_Time_Init[6];
	dTime.Date = MyRTC_Time_Init[2];
	
	HAL_RTC_SetTime(&hrtc,&sTime,RTC_FORMAT_BIN);//RTC_FORMAT_BCD指的压缩码，RTC_FORMAT_BIN指的是直接填数字
	HAL_RTC_SetDate(&hrtc,&dTime,RTC_FORMAT_BIN);
}
/*-----------------------------------------------------------------------------函数：给RTC初始化时间*/




/*函数：给RTC设置时间-----------------------------------------------------------------------------*/
// （把 全局数组变量MyRTC_Time[]的内容 写入 RTC的counter里）
void MyRTC_SetTime(void)
{		
	RTC_TimeTypeDef sTime={0};//定义HAL库要的结构体sTime
	RTC_DateTypeDef dTime={0};//定义HAL库要的结构体dTime
	sTime.Hours = MyRTC_Time[3];
	sTime.Minutes = MyRTC_Time[4];
	sTime.Seconds = MyRTC_Time[5];
	
	dTime.Year = MyRTC_Time[0] - 2000;
	dTime.Month = MyRTC_Time[1];
	dTime.WeekDay = MyRTC_Time[6];
	dTime.Date = MyRTC_Time[2];
	
	HAL_RTC_SetTime(&hrtc,&sTime,RTC_FORMAT_BIN);//RTC_FORMAT_BCD指的压缩码，RTC_FORMAT_BIN指的是直接填数字
	HAL_RTC_SetDate(&hrtc,&dTime,RTC_FORMAT_BIN);
}
/*-----------------------------------------------------------------------------函数：给RTC设置时间*/


/*函数：读取RTC时间-----------------------------------------------------------------------------*/
// （读取 RTC 的 counter 到 全局数组变量 MyRTC_Time[] 里）
void MyRTC_ReadTime(void)
{	
	RTC_TimeTypeDef sTime={0};//定义HAL库要的结构体sTime
	RTC_DateTypeDef dTime={0};//定义HAL库要的结构体dTime
	
	HAL_RTC_GetTime(&hrtc,&sTime,RTC_FORMAT_BIN);
	HAL_RTC_GetDate(&hrtc,&dTime,RTC_FORMAT_BIN);
	
	MyRTC_Time[0] = dTime.Year + 2000;
	MyRTC_Time[1] = dTime.Month;
	MyRTC_Time[2] = dTime.Date;
	MyRTC_Time[3] = sTime.Hours;
	MyRTC_Time[4] = sTime.Minutes;
	MyRTC_Time[5] = sTime.Seconds;
	MyRTC_Time[6] = dTime.WeekDay;
}
/*-----------------------------------------------------------------------------函数：读取RTC时间*/



/*函数：外部调用的改时间函数-----------------------------------------------------------------------------*/
/*
		参		数：uint8_t i				MyRTC_Time[]数组索引：0 - 年 | 1 - 月 | 2 - 日 | 3 - 时 | 4 - 分 | 5 - 秒 | 6 - 周几
							uint8_t flag		加减标志位 flag=1:往上加1，flag=0往下减1
		说		明：这个是底层函数，可被外部设备的业务函数调用。
*/

void Change_RTC_Time(uint8_t i,uint8_t flag)
{
	if(flag==1)
	{
		MyRTC_Time[i]++;
	}
	else
	{
		MyRTC_Time[i]--;
	}
	MyRTC_SetTime();	
}
/*-----------------------------------------------------------------------------函数：外部调用的改时间函数*/




/* g_alarm 序列化定义：
DR2：[15]  [14] [13] [12] [11] [10] [9] [8] [7]  [6] [5] [4] [3] [2] [1] [0]
														↓		 └-------┬--------┘	  └---------┬---------┘
												 enabled		   hours	   			  		minutes

DR3：[15] [14] [13] [12] [11] [10] [9] [8] [7] [6] [5] [4] [3] [2] [1] [0]
																			     			↓	  └---------┬---------┘		
																							recur 			 seconds
也就是：
	BKP的DR2/DR3的位布局：
	DR2 = [bit12:enabled][bit6~10:hours][bit0~5:minutes]
	DR3 = [bit7:recur][bit0~5:seconds]
*/	

/* snooze 序列化定义：
DR4：[15] [14] [13] [12] [11] [10] [9] [8] [7] [6] [5] [4] [3] [2] [1]       [0]
																			     		                    	↓	        ↓		
																						                     	active  for_recurring
也就是：
	BKP的DR4的位布局：
	DR4 = [bit0:active][bit1:for_recurring]
*/	

AlarmConfig_t g_alarm = {0};	// 实例化得到 g_alarm 结构体（存放于 SRAM 中）
/* 通过 配置页面 或者 初开机反序列化读取（在main.c里的初始化函数里） 这两种方式来写g_alarm */
SnoozeState_t snooze = {0};		// 实例化得到 snooze 结构体（存放于 SRAM 中）
/* 通过在响铃页面进行写 snooze 结构体 */


/*函数：闹钟g_alarm配置序列化存进DR2/DR3寄存器-----------------------------------------------------------------------------*/
// 序列化：g_alarm（结构体） → DR2/DR3
void Alarm_Save(void)
{
	uint16_t dr2 = ((g_alarm.enabled	 & 0x1)   << 12)
								|((g_alarm.hours  	 & 0x1F)  << 6)
								|((g_alarm.minutes   & 0x3F));
	
	uint16_t dr3 = ((g_alarm.recur	 	 & 0x1)   << 7)
								|((g_alarm.seconds 	 & 0x3F));
	
	HAL_RTCEx_BKUPWrite(&hrtc,RTC_BKP_DR2,dr2);
	HAL_RTCEx_BKUPWrite(&hrtc,RTC_BKP_DR3,dr3);
}

/*-----------------------------------------------------------------------------函数：闹钟g_alarm配置序列化存进DR2/DR3寄存器*/


/*函数：反序列化从DR2/DR3寄存器得到闹钟g_alarm配置-----------------------------------------------------------------------------*/
// 反序列化：DR2/DR3 → g_alarm（结构体）
void Alarm_Load(void)
{
	uint16_t dr2 = HAL_RTCEx_BKUPRead(&hrtc,RTC_BKP_DR2);
	uint16_t dr3 = HAL_RTCEx_BKUPRead(&hrtc,RTC_BKP_DR3);
	
	g_alarm.enabled = (dr2 >> 12) & 0x1;
	g_alarm.hours		= (dr2 >> 6)	& 0x1F;
	g_alarm.minutes	= (dr2)				& 0x3F;
	
	g_alarm.recur		= (dr3 >> 7)	& 0x1;
	g_alarm.seconds	= (dr3)				& 0x3F;
}

/*-----------------------------------------------------------------------------函数：反序列化从DR2/DR3寄存器得到闹钟g_alarm配置*/


/*函数：贪睡状态snooze结构体序列化存进DR4寄存器-----------------------------------------------------------------------------*/
// 序列化：snooze（结构体） → DR4
// DR4 排放：bit0 = active(当前ALR是不是贪睡临时闹钟) ；bit1 = for_recurring(这次贪睡是否针对循环闹钟)
void Snooze_Save(void)
{
	uint16_t dr4 = ((snooze.active        & 0x1) << 0)
				|((snooze.for_recurring & 0x1) << 1);

	HAL_RTCEx_BKUPWrite(&hrtc,RTC_BKP_DR4,dr4);
}

/*-----------------------------------------------------------------------------函数：贪睡状态snooze结构体序列化存进DR4寄存器*/





/*函数：反序列化从DR4寄存器得到贪睡状态snooze结构体-----------------------------------------------------------------------------*/
// 反序列化：DR4 → snooze（结构体）
void Snooze_Load(void)
{
	uint16_t dr4 = HAL_RTCEx_BKUPRead(&hrtc,RTC_BKP_DR4);

	snooze.active        = (dr4 >> 0) & 0x1;
	snooze.for_recurring = (dr4 >> 1) & 0x1;
}

/*-----------------------------------------------------------------------------函数：反序列化从DR4寄存器得到贪睡状态snooze结构体





/*辅助函数：把 ALR 设成 " 每日 hh:mm:ss 触发"--------------------------------------------*/
static void help_RTC_Alarm_SetDaily(uint8_t hh, uint8_t mm, uint8_t ss)
{
	// （F103 只有一个 Alarm A）
	/* F103 的 HAL库的RTC_AlarmTypeDef配置，默认就是循环 */
	RTC_AlarmTypeDef sAlarm = {0};
	HAL_RTC_DeactivateAlarm(&hrtc,RTC_ALARM_A);	// 先撤防（取消开启 ALR）
	sAlarm.Alarm = RTC_ALARM_A;
	sAlarm.AlarmTime.Hours	 = hh;
	sAlarm.AlarmTime.Minutes = mm;
	sAlarm.AlarmTime.Seconds = ss;

	HAL_RTC_SetAlarm_IT(&hrtc, &sAlarm, RTC_FORMAT_BIN);
}

/*--------------------------------------------辅助函数：把 ALR 设成 " 每日 hh:mm:ss 触发"*/




//函数：设置闹钟（将g_alarm的信息配置进ALR（闹钟寄存器））--------------------------------*/
void Alarm_Apply(void)
{
	if(g_alarm.enabled)
	{
		help_RTC_Alarm_SetDaily(g_alarm.hours, g_alarm.minutes, g_alarm.seconds);
	}
	else
	{
		HAL_RTC_DeactivateAlarm(&hrtc, RTC_ALARM_A);
	}
}

//--------------------------------函数：设置闹钟（将g_alarm的信息配置进ALR（闹钟寄存器））*/



/*函数：设置一个贪睡闹钟-------------------------------------------------------------------*/
/*
设置贪睡闹钟的逻辑：
来源：响铃页面的贪睡按钮
步骤：
	1.根据当前时间去配置贪睡闹钟（配置ALR）
	2.配置snooze结构体：标记当前这个闹钟是贪睡闹钟，以及标记这次贪睡是否针对循环闹钟（根据g_alarm.recur）
	3.把snooze序列化写入BKP寄存器

因此，贪睡闹钟逻辑与闹钟设置逻辑是解耦的，设置贪睡闹钟时候，不用修改到闹钟配置的东西。
*/

void Alarm_SetSnooze(uint8_t minutes)
{
	/*--1.根据当前时间去配置贪睡闹钟（配置ALR）--*/
			MyRTC_ReadTime();
			uint8_t hh = MyRTC_Time[3];
			uint8_t mm = MyRTC_Time[4] + minutes;
			uint8_t ss = MyRTC_Time[5];
			
			// 防溢出
			mm += ss / 60;	// 秒数除以60得到的余数
			ss %= 60;
			hh += mm / 60;
			mm %= 60;
			hh %= 24;
			
			// 设置一个闹钟（配置ALR）
			help_RTC_Alarm_SetDaily(hh,mm,ss);
	
	/*--2.配置snooze--*/
			snooze.active = 1;	// 标记：当前 ALR 挂的是“贪睡临时闹钟”
			snooze.for_recurring = (g_alarm.recur == ALARM_DAILY);	// 标记：这次贪睡是否针对循环闹钟（0非，1是）
	
	/*--3.把snooze序列化写入BKP寄存器--*/
			Snooze_Save();
}

/*-------------------------------------------------------------------函数：设置一个贪睡闹钟*/





