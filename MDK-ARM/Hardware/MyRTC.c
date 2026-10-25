#include "stm32f1xx_hal.h"
#include "rtc.h"
#include "time.h"
/* ★改：这里原来有一句 `#include "queue.h"`，删掉了。
        原因：本文件根本不用队列；而它排在这里，会在 FreeRTOS.h 之前
        把 queue.h 拉进来 —— queue.h 里有
            #error "include FreeRTOS.h" must appear before "include queue.h"
        于是 MyRTC.c 就报那个错（全工程只剩它一个报，就是这个原因）。
        FreeRTOS.h / queue.h 现在由 MyRTC.h → public.h 按正确顺序带进来。 */

#include <stdint.h> 

#include "stm32f1xx_hal_rtc.h"
#include "MyRTC.h"

#include "public.h"


extern RTC_HandleTypeDef hrtc;

#define MYRTC_FLAG 0xA5A5

/* ★临时探针（定位"闹钟配置存不住"用，查完可删）—— 在 MyRTC_Init 里被赋值，
   调试时在 Watch 窗口看。详见 MyRTC_Init 里的说明。 */
volatile uint32_t g_bkp_dr1       = 0;      /* 开机读到的 DR1（记号，正常 = 0xA5A5）*/
volatile uint32_t g_bkp_dr5       = 0;      /* 开机读到的 DR5（上轮写的探针，正常 = 0x1234）*/
volatile uint32_t g_bkp_bdcr      = 0;      /* 开机时的 RCC->BDCR */
volatile uint8_t  g_bkp_firstboot = 0;      /* 1 = 走了"初次开机"分支（记号没读到）*/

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

	/* ★★新加（2026-09-28）：BKP 外设的时钟必须先开！
	   ————————————————————————————————————————————————————————————————
	   HAL_RTCEx_BKUPWrite/Read 读写的是 BKP 外设（BKP_BASE = 0x40006C00），
	   而 F1 上它是普通 APB1 外设 —— 【时钟门（RCC_APB1ENR.BKPEN）不开，
	   读写就是空操作 / 读回来是垃圾】✗✗
	   而 __HAL_RCC_BKP_CLK_ENABLE() 只写在 HAL_RTC_MspInit 里，
	   MspInit 又只在 HAL_RTC_Init() 时才会被调用 ——
	   于是下面那句"读 DR1 判断是不是初次开机"是在【BKP 还访问不了】的时候做的 ✗
	   ⇒ 记号永远读不回来 ⇒ 每次开机都当成"初次开机"（时间被写回初值、记号重写）。
	   所以在这里先把 BKP 时钟打开。 */
	__HAL_RCC_BKP_CLK_ENABLE();

	/* ★临时探针（定位"配置存不住"用，查完可删）：把开机瞬间的几个关键值抄出来，
	   在 Watch 窗口看：
	     g_bkp_dr1       = 开机读到的 DR1（记号，正常应该是 0xA5A5）
	     g_bkp_dr5       = 开机读到的 DR5（上一轮开机写进去的探针 0x1234）
	                       ★ 这个数是判断"BKP 到底保不保得住"的关键：
	                         下次开机它还是 0x1234 → BKP 保得住 ✓
	                         变成 0 或别的      → BKP 【根本没存住】✗
	     g_bkp_bdcr      = RCC->BDCR（看 RTCSEL 和备份域状态）
	     g_bkp_firstboot = 1 表示走了"初次开机"分支（说明记号没读到）*/
	g_bkp_bdcr      = RCC->BDCR;
	g_bkp_dr1       = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1);
	g_bkp_dr5       = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR5);

	if(HAL_RTCEx_BKUPRead(&hrtc,RTC_BKP_DR1) != MYRTC_FLAG)//判断是否为初次开启RTC，如果是第一次开启，设置初始时间，写入记号
	{
			g_bkp_firstboot = 1;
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
			/* ★★改（2026-09-28）：这里原来调的是 MyRTC_SetTime() —— 删掉了。
			   ————————————————————————————————————————————————————————————————
			   【为什么删】MyRTC_Time[] 是 RAM 里的数组，它的初值是【写死的】
			       {2026, 3, 22, 9, 27, 50} —— 而每次复位，RAM 都会重新加载这个初值。
			   所以原来那句等于：【每次开机都把时钟盖回 9:27:50】✗✗
			   而 RTC 的计数器本来在备份域里一直走着（靠 VBAT 供电），
			   开机只要不碰它，它自己就是准的。
			   【后果举例】设了 07:30 的闹钟 → 每次开机时钟跳回 09:27:50
			   → 要再等约 22 小时才到 07:30 ⇒ 看起来就是"闹钟永远不响"。
			   【正确做法】这条分支【什么都不要写】；要时间就用 MyRTC_ReadTime() 读出来。 */

			/* ★★改（2026-09-28）：必须补上这两句 —— RTC 闹钟的中断使能。
			   ————————————————————————————————————————————————————————————————
			   HAL_NVIC_EnableIRQ(RTC_Alarm_IRQn) 只写在 HAL_RTC_MspInit() 里，
			   而 MspInit 只在 HAL_RTC_Init() 里被调用；
			   上面的 if 分支才会调 HAL_RTC_Init —— 也就是说：
			     【普通开机（BKP 记号还在）走的是这条 else 分支 → MspInit 没跑
			       → 闹钟中断在 NVIC 里从来没使能】✗
			   ⇒ ALR 到点了标志位会置起来，但没有任何中断 → 响铃页永远不会被叫起来
			   ⇒ 症状："闹钟设了、保存了，但从来不会响"。
			   （只有"第一次开机/记号丢了"那一次中断是使能的 ——
			     所以看上去像"偶尔响一次，之后永远不响"）*/
			HAL_NVIC_SetPriority(RTC_Alarm_IRQn, 5, 0);
			HAL_NVIC_EnableIRQ(RTC_Alarm_IRQn);
	}

	/* ★临时探针：往 DR5 写一个固定值。
	   ⚠ 位置有讲究：必须放在 if/else 【之外】—— if 和 else 之间不能夹语句，
	     放在中间会报 "expected a statement"（我第一版就放错了）。
	   下次开机读回 g_bkp_dr5：
	     = 0x1234 → BKP 保得住 ✓（那配置丢失就是别的原因）
	     ≠ 0x1234 → BKP 根本没存住 ✗（那是备份域/时钟/VBAT 这条线的问题）*/
	HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR5, 0x1234);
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
	
	g_alarm.recur		= (AlarmRecur_t)((dr3 >> 7)	& 0x1);	/* ★改：加枚举强转，消 #188-D 警告 */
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




/*函数：读一个"带亚秒"的绝对时间戳（单位：毫秒）-------------------------------------*/
// 实现：返回一个时间戳（单位：毫秒）
/* 【传入参数】无
   【返回】从 RTC 计数起点算起的毫秒数。
           秒表只需要"两次相减"，所以起点是什么时候并不重要。
   【精度】1 个 RTCCLK tick。LSI≈40kHz 时约 25μs。
   【说明】
        RTC 有两个东西：
            RTC->CNT（CNTH + CNTL）—— 秒计数    （CNTL 是低位；CNTH 是高位）
            RTC->DIV（DIVH + DIVL）—— 这一秒里【还剩】多少 tick（从 PRL 递减到 0）
        所以"这一秒里已经过了几个 tick" = PRL - DIV。
        分母用 PRL + 1，因为 RTC 的分频比是 (PRL + 1)。

   ★ 读顺序（L → H → DIV）：不是因为"硬件会锁存"，是这个顺序本身自洽。
        F1 的 RTC【没有】"读 CNTL 顺手把 CNTH/DIV 锁存"这种机制 ——
        那是新一代 RTC（F0/G0/F4，读 SSR/TR 锁日历影子寄存器）才有的东西。
        用这个顺序的真实原因：
          · CNTH 只在 CNTL 回绕（0xFFFF→0）时才跟着变。所以先读 L 再读 H，
            中间万一跳了一秒，读到的那一对值仍然是"跳秒之前"的，自洽；
            只有"L 恰好停在 0xFFFF、且正好在那几纳秒里跳秒"才会错 65535 秒，
            概率 10⁻¹² 量级，不用管。
          · DIV 读晚一步也没事：那一拍算出来 passed 接近满格，
            sec*1000 + 接近1000 —— 正好就是下一秒的值，自愈。
        （ST 自己的 HAL 是另一种写法：CNTH → CNTL → CNTH 比对，两个 CNTH
          不等才重读 CNTL —— 防的是"回绕"这同一件事，可作对照。） */
uint32_t MyRTC_NowMs(void)
{
    uint16_t cnt_l, cnt_h;              /* CNT 的低/高半（★ 先读低半会把高位和 DIV 一起锁存）*/
    uint16_t div_l, div_h;              /* DIV 的低半/高半 */
    uint32_t sec, div, prl, passed;     /* 秒 / 分频余数 / 分频重装载值 / 这一秒已过的 tick */

    /* ★★★改（2026-09-27 第二版）：读之前【只等 RSF，绝不清 RSF】
       ————————————————————————————————————————————————————————————————
       【为什么要等】从【停机(STOP)】唤醒后、或 APB 时钟刚恢复时，RTC 的寄存器
       要和 APB 接口重新同步 —— 第一次读到的值可能是坏的。ST 自己的 HAL 注释
       （stm32f1xx_hal_rtc.c:260）写着：
           "To read the calendar after wakeup from low power modes
            (Standby or Stop) the software must first wait for the RSF bit
            in the RTC_CRL register to be set by hardware."
       【为什么不加会出问题】（本项目实测）
         · 秒表偶尔"蹦到 169h"：读数突然变小 → 计时变负数 → 回绕成 4294966296ms
           → /3600000 = 1193h → 被 uint8_t 一截 = 169
         · 音乐出不了声：播放任务算出 pos 是天文数字 → 以为"歌已经放完了" →
           一直待在静音分支里
       秒表最明显，因为它是唯一 keep_on=0（允许自动熄屏/进 STOP）的页面，睡醒最多。

       【★ 为什么不用 HAL_RTC_WaitForSynchro()】
       那个函数干的是"**清** RSF → 等硬件再置起来"，而且带超时，
       超时值 RTC_TIMEOUT_VALUE = 1000（stm32f1xx_hal_rtc.h:67）——
       也就是说：RSF 要是没按预期回来，它就在这儿【卡整整 1 秒】✗
       （实测症状：秒表"一卡一卡的，一秒卡一下"）。
       ★ 正确写法是【只等、不清】，而且【必须有上限】：
           硬件已经把 RSF 置起来了 → 立刻返回（开销为零）
           真的还没同步好 → 等到它由硬件置起来为止
           万一它就是不置（不该发生）→ 等一小会儿就算了，照读不误
             —— 绝不做"无上限死等"，那等于把卡死从 1 秒变成永久。
       ★ 还有一个坑要记住：RSF 在 APB 接口里（不在备份域），复位后是 0，
         要由硬件在同步完成后置 1；所以这里等不到就往下走，别赌。 */
    {
        uint32_t guard = 0u;
        while(((RTC->CRL & RTC_CRL_RSF) == 0u) && (guard < 10000u))
        {
            guard++;        /* 上限 10000 次空转（大约几十微秒），够硬件同步用了 */
        }
    }

    /* ★★★改（2026-09-27 第四版）：分频值【不能从 RTC->PRL 读】✗✗
       ————————————————————————————————————————————————————————————————
       【实测证据】Debug 里显示：RTC->PRLL 读回来是 32768 = 0x8000 = 该寄存器的
       **复位值** —— 而 RTC->DIV（分频计数器）明明是从"三万八左右"往下数的，
       并且 passed = prl - div 会超过 32768 被钳住。
       ⇒ 【F1 上 RTC_PRL 是"写得进、读不回来"的】：读它只能拿到复位值 0x8000 ✗

       【后果】拿 32768 当分母：
           真值 ~39999  →  div 会超过 32768
                         →  命中下面的 `if(div > prl) div = 0;` 钳位
                         →  passed 被钉死在 32768 → ms 恒等于 999 ✗✗
       （症状：秒表亚秒"卡在 999"、passed"卡在 32768"）

       【正确做法】用【配置时写进去的那个值】—— 它在 hrtc.Init.AsynchPrediv 里。
       那个字段平时是 RTC_AUTO_1_SECOND（= "让 HAL 自己按时钟源算"）这个哨兵值，
       所以再兜一个底：LSI≈40kHz 下 HAL 算出来的 1 秒分频就是 39999。 */

    prl = hrtc.Init.AsynchPrediv;
    if((prl == 0u) || (prl == (uint32_t)RTC_AUTO_1_SECOND) || (prl > 0xFFFFFu))
    {
        prl = 39999u;   /* LSI≈40kHz、HAL 自动 1 秒分频的实际值（对照：LSE 是 32767）*/
    }

    /* ★★★改（2026-09-27 第三版）：回到"靠硬件锁存"的读法 —— 顺序是【不能变】的
       ————————————————————————————————————————————————————————————————
       【F1 的硬件机制】读 RTC_CNTL 的那一刻，**CNTH 和 DIV 会被一起锁存**到影子寄存器 ——
       所以紧接着读到的 CNTH / DIV 和 CNTL 是【同一时刻】的值。
       （这就是最早那份代码里"读顺序不能变"的由来。我中途判定那条是错的 ✗，
         现在收回：ST 的 F1 HAL 里 HAL_RTC_GetTime() 【根本不读 DIV】，
         所以它不能当作"亚秒该怎么读"的参考 —— 我拿它当反证是无效论证 ✗。）

       【顺序必须是】CNTL → CNTH → DIVL → DIVH
           · 先读 CNTL：它一读，CNTH 和 DIV 就被锁存（同一时刻的值）
           · 再读 CNTH / DIV：拿到的就是锁存值，天然配得上对
           · DIV 先低后高：读 DIVL 会把 DIVH 也锁住，拿一对一致的低/高位

       【我上一版错在哪（实测症状，留着当教训）】
         我改成 CNTH→CNTL→CNTH 的"三读"✗ —— 那套是 ST 给"只读 CNT"的辅助函数用的，
         它和这里的【锁存协议打架】✗，结果 sec 和 div 配不上对：
           · 秒在 N 和 N+1 之间来回跳（0、1、0、1、2、1、2、3 …）
           · 亚秒一动不动，卡在某个相位（实测卡在 32 = 0.32 秒处）✗✗ */
    cnt_l  = RTC->CNTL;     /* ← 必须先读它：CNTH 和 DIV 会被一起锁存 */
    cnt_h  = RTC->CNTH;
    div_l  = RTC->DIVL;     /* ← 低半先读（顺带锁 DIVH）*/
    div_h  = RTC->DIVH;

    sec = ((uint32_t)cnt_h << 16) | cnt_l;

    div = ((uint32_t)div_h << 16) | div_l;

    /* ★防呆（2026-09-27）：理论上 div 只能 0~PRL。万一 prl 又是个假的（比 div 还小），
       就【信 DIV、不信 prl】—— DIV 是硬件真实在跑的分频计数器，它不会撒谎。
       ⚠️ 这里以前写的是反过来的（`div = 0`）✗ —— 那等于"信 prl 不信硬件"，
          一旦 prl 是假的，passed 就被钉死在 prl 上（实测卡在 32768、ms 恒 999）✗✗ */
    if(div > prl)
    {
        prl = div;
    }

    // 这一秒里已经过了多少 tick（0 ~ PRL）
    passed = prl - div;

    /* 秒 × 1000 + 这一秒里已经过了多少毫秒（0~999）
       ★ 注意：sec 大了以后 sec*1000 会在 u32 里回绕（每 49.7 天一次）——
         对"两次相减"的用法没影响（同一段里回绕会抵消），所以不用管。 */
    return sec * 1000u + (passed * 1000u) / (prl + 1u);
    /*
        sec * 1000u 就是当前时间戳秒数部分转为用毫秒计，也就是转为多少毫秒
        passed：这一秒已经走了多少个小格（tick），小格：就是 PRL 决定的一周期有几个脉冲，就是这个精度
        prl + 1：这一秒总共有多少个小格
        passed / (prl + 1)：这一秒已经过了几分之一，其实就是 “几分之一秒” 的意思
        再乘 1000：把这个 “几分之一秒” 换成毫秒单位

        然后两个再加起来，就是现在的时间戳（单位：毫秒）
    */

}
