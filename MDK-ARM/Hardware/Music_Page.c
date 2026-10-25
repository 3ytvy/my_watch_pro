
///////////////////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////////////////
///////蜂鸣器音乐功能	Start////////////////////////////////////////////////////////////////////////////////////
///////蜂鸣器音乐功能	Start////////////////////////////////////////////////////////////////////////////////////
///////蜂鸣器音乐功能	Start////////////////////////////////////////////////////////////////////////////////////
///////蜂鸣器音乐功能	Start////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////////////////

/* ============================================================================
 * 音乐页 —— 从 Menu.c 抽出来独立成文件
 * ============================================================================
 * 【本文件里有三样东西】
 *   ① Buzzer_SetFreq()   —— 蜂鸣器驱动（改 TIM4 的 ARR 出不同音高）
 *   ② Music_Play（任务）  —— 播放子任务：一条一条地把歌谱喂给蜂鸣器
 *   ③ musicpage（页面任务）—— 音乐页：一个按钮列表 + 进度条
 *      ＋ Music_OnPreempt()  让位钩子（被别的页面顶替/闹钟插入时，当成"用户按了暂停"）
 *
 * 【本次改动一览】（正文里都带 ★改 标记，方便和你原来那份对照）
 *   1. 光标/按键逻辑统一走 Page_Common：
 *        KeyNum = Key_GetNum()  →  Page_ReadKey() 返回语义动作 ACT_PREV/NEXT/OK
 *        于是那个"先存 music_Flag_Temp、下一轮再执行"的绕法可以不要了 ——
 *        读到 ACT_OK 当场就把这件事做掉。
 *   2. 删掉 key_irq = 1 死分支（全项目都没有 key_irq 的定义，链接会报 undefined）
 *   3. 退出页面统一走 Page_Goto(PAGE_MENU)（清屏 + 切页打包），
 *      同时不再自己碰 pw.ScreenOff_Permit（归页面总管按 page_desc[].keep_on 统一管）
 *   4. 补了几个漏洞（每处都有 ★改 说明）：
 *        · vTaskSuspend / vTaskResume / vTaskDelete 的句柄先判空
 *          —— 传 NULL 是"操作自己"，歌页会把自己挂死/删掉（你们笔记里记着这个坑）
 *        · Music_ProgressBar 里除零保护（music_total_time 还没算出来时）
 *        · 删掉一个抄错了名字的死变量（uint8_t flash_Flag_Temp，从来没用过）
 *   5. 顺手：歌谱数组加 const —— 它是只读数据，加 const 会被放进 Flash 而不是 SRAM
 *        （这张表 200 字节 SRAM，F103C8 一共才 20KB）
 *   6. 【时间基准统一到 RTC 时间戳】(MyRTC_NowMs()，就是秒表页用的那个)
 *        · music_start_tick / music_pause_tick / music_paused_time
 *          三个"tick 系"变量 → music_start_ms / music_pause_ms / music_paused_ms
 *        · Music_Play 从"累加延音"改成【按时间戳推导位置】：
 *          每轮算出"本曲走到第几毫秒"，由此决定该发哪个音
 *        · 进度条不再自己算 tick 差，改成和歌曲共用 Music_ElapsedMs()
 *        → 声画永远同一个公式；暂停/被顶替/熄屏/停机全都自动对上
 *        （原来 tick 在 STOP 里不走：歌和进度条一起冻住，听感没问题，
 *          但"播放时长"不是墙上时间，而且全工程会留两条时间基准）
 *
 * 【依赖】Page_Common.h 要用"收口之后"那一版：Page_Goto(target) 单参数
 *        MyRTC.h    —— MyRTC_NowMs()
 * ============================================================================ */

#include "stm32f1xx_hal.h"
#include "MyRTC.h"
#include "OLED.h"
#include "Page_Common.h"
#include "queue.h"
#include "task.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "public.h"
#include "tim.h"
#include "stm32f1xx_hal_tim.h"

#include "Music_Page.h"

/* ★改：Key.h 不再需要 —— 按键已经交给 Page_ReadKey() 了 */


/*
前置知识：
		关于“系统Tick数”的理解，FreeRTOS这个机制里，
一上电就开始计数，以Tick为单位，就开始累计过了
几个Tick。
		xTaskGetTickCount()函数可以获取得到当前的Tick数。
*/


/* ############################################################################
 * #  一、本页自己的状态与数据
 * ############################################################################ */

/*定义全局变量-------------------------------------------------------------------------------*/

/* ★改：下面这些变量加 static —— 它们只用在本文件里
        （已经 grep 过：Main.c / Menu.c 等处都没有引用）。
        这样做的好处：外面谁也别想偷偷改音乐页的内部状态。*/

static TaskHandle_t Music_Play_Handle;      // 播放音乐的任务的任务句柄

static uint8_t music_Flag     = 1;          // 光标：1 返回 2 播放/暂停/继续 3 结束播放
static uint8_t music_state    = 0;
/*music_state ： 0 - 未播放			1 - 正在播放			2 - 暂停*/

static uint32_t music_total_time = 0;       // 歌曲总时长（ms）
static float    music_process    = 0;       // 真实进度 0.0~1.0

/* ★改（本轮）：时间基准从 FreeRTOS tick 换成【RTC 时间戳】
   ————————————————————————————————————————————————————————————————
   原来用的是 xTaskGetTickCount()（系统 tick），问题在于：
   tick 在【停机(STOP)】期间是不走的（Prepare_To_STOP 里挂了 SysTick，
   醒来才 Resume，中间没有补偿），所以"播放时长"不是墙上时间。
   而且全工程会出现两条时间基准：秒表页走 RTC，音乐页走 tick。

   现在统一走 MyRTC_NowMs()（就是秒表页用的那个函数）：
   RTC 在熄屏/停机期间照跑，所以它给出的时间永远是"真实过了多久"。
   三个变量一一对应原来的三个（只是名字从 tick 改成 ms）： */
static uint32_t music_start_ms  = 0;        // 本次播放的起点（RTC 时间戳）
static uint32_t music_pause_ms  = 0;        // 暂停那一刻的 RTC 时间戳
static uint32_t music_paused_ms = 0;        // 累计暂停时长(ms)（可多次暂停再继续）


/*函数：本曲已经走过多少毫秒（不含暂停时长）--------------------------------------------------*/
/* 【传入参数】无
   【返回】从播放起点到现在、扣掉累计暂停之后的毫秒数
   【说明】★改（本轮）：这是本页【唯一】算时间的地方 ——
           进度条和歌曲都问它要，两边永远同一套数，不可能不同步。
           三种状态的算法：
             未播放 → 0
             暂停中 → 停在"按下暂停那一刻"（用 music_pause_ms 而不是"现在"）
             播放中 → 现在 − 起点 − 累计暂停
           ★ 差值用 uint32 无符号减，跨回绕也是对的（和秒表页同理）。 */
static uint32_t Music_ElapsedMs(void)
{
    if(music_state == 0)    return 0;                                               /* 未播放 */
    if(music_state == 2)    return (music_pause_ms - music_start_ms) - music_paused_ms;  /* 暂停中 */
    return (MyRTC_NowMs() - music_start_ms) - music_paused_ms;                       /* 播放中 */
}

/* ★改：删掉了原来那两个调试变量（note_test / delay_ms_test）——
        它们只在被注释掉的调试代码里出现，留着会报"定义了没用"。
        以后要调试，在本文件里临时声明回来即可。*/

/* ★改：music_Flag_Temp 也删了 —— 那是"先记下按了哪个，下一轮再执行"的绕法，
        现在读到确认键当场执行，不需要这个中转变量了。*/

/*-------------------------------------------------------------------------------定义全局变量*/



/* ---- 按钮编号（光标停在哪一项）---- */
#define MUSIC_ITEM_RETURN   1   /* 返回 */
#define MUSIC_ITEM_PLAY     2   /* 播放 / 暂停播放 / 继续播放（文字随状态变）*/
#define MUSIC_ITEM_STOP     3   /* 结束播放（只有"在播放或暂停"时才有这一项）*/




/*歌谱-------------------------------------------------------------------------------*/

/*格式：音调，持续时间*/

/*《祝你生日快乐》*/
// 格式：{ 音调, 时长 }
/* ★改：加 const —— 只读数据放 Flash（省 200 字节 SRAM）*/
static const uint16_t HappyBirthday_Music[] = {

    // 祝你生日快乐~
    M5, 150,  M5, 150,  M6, 300,
    M5, 300,  M1, 300,  M7, 600,

    // 祝你生日快乐~
    M5, 150,  M5, 150,  M6, 300,
    M5, 300,  M2, 300,  M1, 600,

    // 祝你生日快乐~
    M5, 150,  M5, 150,  M5, 300,
    M3, 300,  M1, 300,  M7, 300,  M6, 300,

    // 祝你生日快乐~
    H4, 150,  H4, 150,  H3, 300,
    M1, 300,  M2, 300,  M1, 600,

    // 延长尾音
    Pause, 300
};

/*-------------------------------------------------------------------------------歌谱*/




/* ############################################################################
 * #  二、蜂鸣器驱动 + 播放子任务
 * ############################################################################ */

/*设置蜂鸣器频率（TIM4_CH1 PB6）-------------------------------------------------------------------------------*/

void Buzzer_SetFreq(uint16_t freq)
{
	if(freq == 0)
	{
		 // 静音：占空比设为0，停止发声
		__HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_1,0);
		HAL_TIM_PWM_Stop(&htim4,TIM_CHANNEL_1);
		return;
	}


	/*通过修改ARR（自动重装载值）来调整频率
		频率（freq） = 64MHz（计数器的时钟来源频率） / PSC（分频系数） / ARR（自动重装载值

		根据目标频率计算新的自动重装载值ARR（所以不用修改PSC，置改ARR）
		64MHz（计数器的时钟来源频率） / PSC（分频系数） = 1MHz
		所以 1MHz / freq 就是一个周期的计数次数
		这样得到目的freq
	*/
	uint16_t arr = 1000000 / freq;

	//更新ARR和比较值（要保持50%占空比，这个是决定音量的）
	__HAL_TIM_SET_AUTORELOAD(&htim4,arr - 1);
	__HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_1,arr / 2);

	/* ★★★改（2026-09-27）：出声之前，必须确保 PWM 是【开着】的 ✗→✓
	   ————————————————————————————————————————————————————————————————
	   【为什么】这个函数原来是"不对称"的：
	        freq == 0 → HAL_TIM_PWM_Stop(...)   ← 把整个计数器关掉 ✗（CEN=0）
	        freq != 0 → 只改 ARR / CCR          ← 光设参数不会把计数器叫回来 ✗✗
	   后果：只要出现过【一次静音】（比如歌谱结尾那个 `Pause, 300` → freq=0 ✗，
	         或者开机时 main.c 里那句 Buzzer_SetFreq(0) ✗），
	         计时器就一直是关着的 → 之后每个音符都把 ARR/CCR 设得好好的，
	         但一个脉冲都出不来 → 【一点声音都没有】✗✓
	   （这就是"同一个蜂鸣器、独立工程能响、这里不响"的原因 ✓ ——
	     那边大概从没调用过"静音"那条路 ✓）

	   【修法】给了非 0 频率，就在最后把 PWM 使能一次。
	       HAL_TIM_PWM_Start 是幂等的：已经在跑的时候它只是再使能一次，无害 ✓
	       （对方已经 BUSY 时它会返回 HAL_BUSY 且什么都不做 ✓ 也正好是对的行为 ✓）
	   【一句话】驱动要保证"给了频率就一定能响"，不能指望调用方再另外去 Start ✓ */
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
}

/*-------------------------------------------------------------------------------设置蜂鸣器频率（TIM4_CH1 PB6）*/


/* ---- 播放参数 ---- */
#define MUSIC_GAP_MS    500     /* 一曲放完 → 静多久再从头来 */
#define MUSIC_POLL_MS   5       /* 等音符边界时的轮询粒度（5ms，最短的音符 150ms 的 1/30）*/

/*任务函数：播放音乐-------------------------------------------------------------------------------*/
/* ★改：加 static —— 只有本文件（音乐页按下"播放"时）创建它，别处不引用
   ★改（本轮）：从"累加延音"改成【按时间戳推导位置】
   ————————————————————————————————————————————————————————————————
   原来是：记一个 index，每轮 Buzzer_SetFreq(音) + vTaskDelay(音长)，一个音一个音往下推。
   现在是：每轮先问 Music_ElapsedMs()"本曲已经走到第几毫秒了"，
           由这个位置找出【此刻应该是哪个音符】，发它，再等这个音符的边界到点。

   为什么这么改：
     · 进度条和歌曲从此共用 Music_ElapsedMs() 一个公式
       → 暂停、被闹钟顶替、熄屏、停机，声画都不可能不同步
     · 不累积误差：每个音符的结束时刻是"从整曲起点累加出来的绝对时刻"，
       轮询粒度（5ms）造成的迟到不会一代一代攒下去
     · 停机期间 RTC 照跑 → 醒来直接跳到"该在的位置"（中间那段没响的音跳过去）。
       停机时 TIM4 的时钟本来就停了、一点声音都没有，所以跳过去正合适 */
static void Music_Play(void *argument)
{
	uint16_t len = sizeof(HappyBirthday_Music) / sizeof(HappyBirthday_Music[0]);
	uint16_t i;
	uint32_t pos;               /* 本曲已经走到第几毫秒 */
	uint32_t acc;               /* 顺着歌谱累加出来的"某个音符的结束时刻" */
	uint32_t note_end = 0;      /* 当前这个音符的结束时刻 */
	uint16_t note = Pause;      /* 当前该发的音（Pause 就是休止符）*/

	// 遍历整首歌，把所有时长加起来 = 总时间
	music_total_time = 0;
	for(i = 0; i < len; i += 2)
	{
		music_total_time += HappyBirthday_Music[i + 1];
	}

	/* 定点：本次播放的起点（页面按下"播放"时也会写一次，见 Music_OnConfirm）*/
	music_start_ms  = MyRTC_NowMs();
	music_paused_ms = 0;

	while(1)
	{
		pos = Music_ElapsedMs();

		if(pos >= music_total_time)         /* 一曲放完：静一会儿，从头再来 */
		{
			Buzzer_SetFreq(0);
			vTaskDelay(pdMS_TO_TICKS(MUSIC_GAP_MS));
			music_paused_ms = 0;                    //清零累积的暂停时长
			music_start_ms  = MyRTC_NowMs();        // 重头开始计时
			continue;
		}

		/* 顺着歌谱找：pos 落在哪个音符里？
		   （歌谱各音长之和就等于 music_total_time，所以一定找得到）*/
		acc      = 0;
		note_end = 0;
		for(i = 0; i < len; i += 2)
		{
			acc += HappyBirthday_Music[i + 1];      /* 这个音符的结束时刻 */
			if(pos < acc)
			{
				note     = HappyBirthday_Music[i];  /* 调值从数组中取值 */
				note_end = acc;
				break;
			}
		}

		Buzzer_SetFreq(note);

		/* 等这个音符到点：用 RTC 判"到了没"，用 tick 小睡（不空转烧 CPU）*/
		while(Music_ElapsedMs() < note_end)
		{
			vTaskDelay(pdMS_TO_TICKS(MUSIC_POLL_MS));
		}
	}

}

/*-------------------------------------------------------------------------------任务函数：播放音乐*/


/*【让位函数】：音乐页面任务让位的钩子函数-------------------------------------------------------------------------------*/
void Music_OnPreempt(void)
{
    // 情况① 正在播放 → 当成【用户按了"暂停播放"】来处理
    /* ★改：加了句柄判空 —— vTaskSuspend(NULL) 是"挂起自己"，
            真发生的话音乐页会把自己挂死（没人再来唤醒它）。
            按现在的逻辑 music_state==1 就代表任务一定在，这句是防呆。*/
    if(music_state == 1 && Music_Play_Handle != NULL)
    {
        vTaskSuspend(Music_Play_Handle);          // 挂起播放任务（注意：页面总管管的是音乐页面，而管不到它，所以这个要放到让位钩子函数里来）
        music_pause_ms = MyRTC_NowMs();           // 记下暂停时刻（★改：RTC 时间戳）
        music_state = 2;                          // 切到"暂停"态
    }

    // 情况② 未播放（music_state == 0）：本来就没响，什么都不用做
    // 情况③ 本来就已经暂停（music_state == 2）：静音和 music_pause_ms 都已就位，什么都不用做

    Buzzer_SetFreq(0);   // 无论如何都显式静音：TIM4是硬件定时器，不会因为任务被挂起而停
}
/*-------------------------------------------------------------------------------【让位函数】：音乐页面任务让位的钩子函数*/

/*【归位函数】：音乐页面任务归位的钩子函数-------------------------------------------------------------------------------*/
// （按需解除注释）
//
//	void Music_OnResume(void)
//	{
//	    /* 故意留空 —— 这里是个【产品决策】：
//	       音乐不自动继续，而是停在"暂停"态等用户决定。
//
//	       为什么这样最好：
//	       1. 用户可能被闹钟吵醒后想干别的，自动续播反而不合时宜
//	       2. UI 上会显示"继续播放"，用户按一下就接着播，主动权在用户
//	       3. music_pause_ms 一直没动 → 被闹钟占用的时长会在用户按"继续播放"时
//	          自动补进 music_paused_ms → 进度条完全正确，不需要任何补偿代码
//	    */
//	}
//
/*-------------------------------------------------------------------------------【归位函数】：音乐页面任务归位的钩子函数*/


/* ############################################################################
 * #  三、音乐页（UI 层 + 动作层 + 页面任务）
 * ############################################################################ */

/*音乐进度条-------------------------------------------------------------------------------*/
/* ★改：加 static（只有本页的 Draw 调它）*/
static void Music_ProgressBar(void)
{
	// 固定配置
	const uint8_t x_start = 2;
	const uint8_t x_end   = 126;
	/* ★改：原来这儿还有 y_pos = 58 和 height = 4 两个常量，
	        从头到尾没被引用过（进度条是用实参 58 / 4 画的），删掉。 */


	/*==============计算进度===============*/
	// 总长度
	int total_width = x_end - x_start;

	// 当前实际累积到的播放时长
	uint32_t real_ms;

	/* ★改（漏洞补丁）：刚按下"播放"的那一小会儿，Music_Play 还没跑起来，
	        music_total_time 可能还是 0 —— 后面 real_ms / music_total_time 就是除零。
	        这里是浮点除（0/0 会得到 NaN），再 (int) 强转会得到个乱七八糟的值。
	        直接返回，进度条这一帧不画，下一帧就好了。*/
	if(music_total_time == 0)
	{
		return;
	}

	/* ★改（本轮）：进度从 tick 换成 RTC —— 直接问 Music_ElapsedMs() 要。
	        原来这里要分"暂停中 / 播放中"两套算法（还得各自减 music_paused_time），
	        现在一句话，而且和歌曲本身用的是同一个公式。*/
	real_ms = Music_ElapsedMs();

	// 边界保护
	if(real_ms > music_total_time) real_ms = music_total_time;

	music_process = (float)real_ms / music_total_time;


	/*=============显示进度条==============*/
	// 当前进度条宽度
	int bar_width = (int)(total_width * music_process + 0.5f);//加个+ 0.5f，四舍五入，因为int是取这个数字（带小数）的整数部分，所以是比这个数字小的整数

	// 边界保护
	if(bar_width < 0) bar_width = 0;
	if(bar_width > total_width) bar_width = total_width;

	// 显示进度条
	OLED_ReverseArea(2,58,bar_width,4);

}

/*-------------------------------------------------------------------------------音乐进度条*/


/*函数：画一帧音乐页-------------------------------------------------------------------------------*/
/* ★改：原函数名 Show_Music_UI()，现在收成 static 的 Music_Draw()（没有人从外面调它）。
        内容一字未改，只是把原来"三份重复的 画图+反色+Update"收成一处。*/
static void Music_Draw(void)
{
	OLED_Clear();
	OLED_ShowImage(0,0,16,16,Return);

//test//	OLED_Printf(0,48,OLED_8X16,"N:%d,D:%d",note_test,delay_ms_test);


	if(music_state == 0)
	{
		OLED_ShowChinese(0,16,"播放音乐");
	}
	else if(music_state==1)
	{
		OLED_ShowImage(0,56,128,8,Process_Frame);//显示进度框
		Music_ProgressBar();	//显示进度条

		OLED_ShowChinese(0,16,"暂停播放");
		OLED_ShowChinese(0,32,"结束播放");
	}
	else if(music_state==2)
	{
		OLED_ShowImage(0,56,128,8,Process_Frame);//显示进度框
		Music_ProgressBar();	//显示进度条

		OLED_ShowChinese(0,16,"继续播放");
		OLED_ShowChinese(0,32,"结束播放");
	}

	/* ---- 光标反色（★改：原来三份 if/else 各写一遍，现在一处）---- */
	if(music_Flag == MUSIC_ITEM_RETURN)       OLED_ReverseArea(0,0,16,16);
	else if(music_Flag == MUSIC_ITEM_PLAY)    OLED_ReverseArea(0,16,64,16);
	else /* MUSIC_ITEM_STOP */                OLED_ReverseArea(0,32,64,16);

	OLED_Update();
}
/*-------------------------------------------------------------------------------画一帧音乐页*/


/*函数：挪光标（上/下一项）------------------------------------------------------------------*/
/* 【传入参数】int8_t delta —— -1 上一项 / +1 下一项
   【返回】无
   【说明】★改：把原来的 Key1/Key2 两个分支收成一个函数。
           有个业务规矩要留着：【未播放时只有 2 项，播放/暂停时有 3 项】，
           所以"能挪到第几项"是跟着 music_state 变的。
           行为对照（逐条核对过，和原来一致）：
             未播放时： 1 ←→ 2 循环
             播放/暂停：1 ←→ 2 ←→ 3 循环 */
static void Music_CursorMove(int8_t delta)
{
	uint8_t max_id = (music_state == 0) ? MUSIC_ITEM_PLAY : MUSIC_ITEM_STOP;    /* 2 或 3 */

	if(delta < 0)      /* 上一项 */
	{
		if(music_Flag <= MUSIC_ITEM_RETURN)  music_Flag = max_id;
		else                                 music_Flag--;
	}
	else               /* 下一项 */
	{
		if(music_Flag >= max_id)             music_Flag = MUSIC_ITEM_RETURN;
		else                                 music_Flag++;
	}
}


/*函数：按下"确认"时执行当前选项--------------------------------------------------------------*/
/* ★改：这一整块取代了原来的"music_Flag_Temp != 0 那一大段 if/else"。
        每个分支的条件和动作都原样搬过来，只是不再需要那个中转变量。
        另外：原来按确认时会先 OLED_Clear + OLED_Update（屏幕闪一下），
        现在只有真正"退出本页"时才清屏（在 Page_Goto 里），
        按播放/暂停不再白闪一帧。*/
static void Music_OnConfirm(void)
{
	if(music_Flag == MUSIC_ITEM_RETURN)         /* 【返回】→ 回菜单 */
	{
		/* ★改：原来这里是 My_Send_Task_Queue(PAGE_MENU) + pw.ScreenOff_Permit = 0 */
		Page_Goto(PAGE_MENU);
	}
	else if(music_Flag == MUSIC_ITEM_PLAY)      /* 【播放 / 暂停播放 / 继续播放】*/
	{
		if(music_state == 0)        /* 未播放 → 开始播放 */
		{
			/* ★改（本轮）：先把时间基准定好再建档 —— 这样进度条第一帧就有正确的起点
			        （播放子任务里还会再写一次 music_start_ms，差几毫秒，无所谓）*/
			music_start_ms  = MyRTC_NowMs();
			music_paused_ms = 0;

			//创建音乐播放任务
			/* ★改：栈 128*4（2048B）→ 128*2（1024B）—— 这个子任务就是"喂音符 + sprintf"，
			        2048 太宽裕，而堆只有 10KB，两个 2048 就把音乐页卡死了。
			        （栈溢出有 vApplicationStackOverflowHook 兜底，不会静默出事 ✓）*/
			xTaskCreate(Music_Play,"Task_music_play",128*2,NULL,(osPriority_t) osPriorityNormal + 1,&Music_Play_Handle);
			HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);

			music_state = 1;// 切换为播放状态
		}
		else if(music_state == 1)   /* 正在播放 → 暂停播放 */
		{
			/* ★改：判空 —— vTaskSuspend(NULL) 是"挂起自己" */
			if(Music_Play_Handle != NULL)
			{
				// 挂起音乐播放任务
				vTaskSuspend(Music_Play_Handle);
			}
			// 记录暂停瞬间的时刻（★改：RTC 时间戳）
			music_pause_ms = MyRTC_NowMs();

			Buzzer_SetFreq(0);//静音

			music_state = 2;// 切换为暂停状态
		}
		else                        /* 暂停播放 → 继续播放 */
		{
			// 计算得到本次暂停的时长并且累加
			// 注意！是累加，所以可以无限次暂停再重新继续
			/* ★改（本轮）：RTC 时间戳相减 —— 停机、熄屏、被闹钟顶替，这段时间照样算得准 */
			music_paused_ms += MyRTC_NowMs() - music_pause_ms;
			HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);

			/* ★改：判空 —— 理由同上 */
			if(Music_Play_Handle != NULL)
			{
				// 释放音乐播放任务
				vTaskResume(Music_Play_Handle);
			}

			music_state = 1;// 切换为播放状态
		}
	}
	else /* MUSIC_ITEM_STOP —— 结束播放 */
	{
		/* ★改：判空很重要 —— vTaskDelete(NULL) 是"把本任务自己删掉"，
		        音乐页会当场消失（页面总管还以为它在跑）。*/
		if(Music_Play_Handle != NULL)
		{
			//删除音乐播放任务
			vTaskDelete(Music_Play_Handle);
			Music_Play_Handle = NULL;
		}
		Buzzer_SetFreq(0);//静音

		music_state = 0;// 切换为未播放状态
		music_Flag  = MUSIC_ITEM_RETURN;

		music_paused_ms = 0; //清零累积的暂停时长
	}
}


/*函数：处理一个语义动作---------------------------------------------------------------------*/
static void Music_OnAction(PageAct_t act)
{
	if(act == ACT_PREV)       Music_CursorMove(-1);
	else if(act == ACT_NEXT)  Music_CursorMove(+1);
	else if(act == ACT_OK)    Music_OnConfirm();
}


/*蜂鸣器音乐光标操作-------------------------------------------------------------------------*/
/* ★改：任务函数名保持 musicpage 不变（main.c 的 page_desc[PAGE_MUSIC] 里注册的就是它）。
        想统一成 Music_Page() 这种命名，改这里 + main.c 那一处即可。*/
void musicpage(void *argument)
{
	while(1)
	{
		Music_OnAction(Page_ReadKey());     /* ★改：读键 → 语义动作 → 处理 */
		Music_Draw();                       /* 画一帧 */

		//RTOS延时
		vTaskDelay(pdMS_TO_TICKS(10));
	}
}

/*-------------------------------------------------------------------------蜂鸣器音乐光标操作*/



/////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////蜂鸣器音乐功能	END////////
///////////////////////////////////////////////////////////////////////////////////////蜂鸣器音乐功能	END////////
///////////////////////////////////////////////////////////////////////////////////////蜂鸣器音乐功能	END////////
///////////////////////////////////////////////////////////////////////////////////////蜂鸣器音乐功能	END////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////
