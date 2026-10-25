
//////////////////////////////////////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////闹钟功能	START///////////////////////////////////////////////////////////////////////////////////////
////////闹钟功能	START///////////////////////////////////////////////////////////////////////////////////////
////////闹钟功能	START///////////////////////////////////////////////////////////////////////////////////////
////////闹钟功能	START///////////////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////

/* ============================================================================
 * 闹钟模块 —— 从 Menu.c 抽出来独立成文件
 * ============================================================================
 * 【本文件里有四位住户】
 *   ① Alarm_Manager（任务）        —— 常驻后台，ALR 的唯一写者。不是页面
 *   ② HAL_RTC_AlarmAEventCallback  —— RTC 闹钟中断回调（生产者）
 *   ③ Alarm_Set_UI（页面任务）      —— 闹钟配置页（覆盖型）
 *   ④ Alarm_Ring（页面任务）        —— 响铃页（插入型：被压进来、自己弹出去）
 *
 * 【本次改动一览】（正文里都带 ★改 标记，方便和你原来那份对照）
 *   1. 光标/按键逻辑统一走 Page_Common：
 *        KeyNum = Key_GetNum()  →  Page_ReadKey() 返回语义动作 ACT_PREV/NEXT/OK
 *        因此删掉了两个页面里手写的 pw.time_count_ms/s = 0（Page_ReadKey 内部做了）
 *   2. 删掉 key_irq = 1 死分支 —— 全项目都没有 key_irq 的定义，链接会报 undefined
 *   3. 退出页面统一走 Page_Goto()（清屏 + 发切页请求打包）；响铃页退出走 Page_Pop()（弹栈）
 *        顺带补了个缺失：本文件原来调 My_Send_Task_Queue / My_Send_Pop 是"隐式声明"
 *        （既没 include Menu.h 也没写 extern），现在走 Page_Common，只剩总管那一处显式 extern
 *   4. 页面不再自己碰 pw.ScreenOff_Permit —— 现在由页面总管按 page_desc[].keep_on 统一设
 *   5. 补了一个漏洞：响铃页已经在最上面时又收到 CMD_FIRED，不再压第二层
 *        （原来会把第一层响铃任务的句柄覆盖掉 → 那个任务永久挂起 + 栈泄漏，见 CMD_FIRED 分支）
 *
 * 【依赖】Page_Common.h 要用"收口之后"那一版：
 *        Page_Goto(target)   ← 单参数（permit 已归页面总管管）
 *        Page_Pop()          ← 退出插入页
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

#include "stm32f1xx_hal_rtc.h"

#include "Alarm.h"

/* ★改：Key.h 不再需要 —— 按键已经交给 Page_ReadKey() 了，本文件不再直接碰 Key_GetNum/KeyNum */


/* ★改：这两个函数定义在 main.c。原来本文件直接调它们却没声明（隐式声明），这里补上。
        只有"总管请求切页"这一处要直接用它 —— 它不该清屏（那是页面的活），
        所以这里不用 Page_Goto。 */
extern void My_Send_Task_Queue(PAGE_NUM target_page);


/* ############################################################################
 * #  一、闹钟管理任务（常驻后台，不是页面）
 * ############################################################################ */

QueueHandle_t Queue_Alarm_Manager = NULL;	// 闹钟管理队列的队列句柄

/* ★改：加 static —— 全项目只有本文件用（已经 grep 过，没有别处引用）*/
static uint8_t snooze_time = 5;	// 存于SRAM的贪睡时长（已赋默认值）

/* ★改（漏洞补丁）：响铃页是不是正开着 —— 本模块自己的状态，只在本文件用。
       用途：响铃页已经在最上面了，又收到 CMD_FIRED 时不要再压一层
       （原因见下面 CMD_FIRED 分支的注释）。*/
static uint8_t alarm_ring_shown = 0;

void Alarm_Manager(void *argument)
{
	AlarmMsg_t buffer;	// 实例化一个AlarmMsg_t结构体来存放队列读取到的信息
	while(1)
	{
		/* #1. 事件驱动：无限阻塞等待队列
			  非 NORMAL 期间和 NORMAL 期间发来的信息都可读到，但是非 NORMAL 期间发来的信息等世界还未恢复成 NORMAL 才去处理，否则一直阻塞在下面 while 里 */
		if(pdPASS == xQueueReceive(Queue_Alarm_Manager,&buffer,portMAX_DELAY))	// 阻塞等待别的地方给闹钟管理队列发消息
		{
			/* #2. 闸门：世界还未恢复成 NORMAL，就阻塞在这里，不处理命令 */
			while(pw.now_flag != NORMAL)
			{
				vTaskDelay(pdMS_TO_TICKS(10));	// 阻塞
			}

			/* #3. 走到这里，说明世界就是“完全就绪的 NORMAL” */

			switch(buffer.cmd)	// 根据消息（消息存于buffer.cmd），判断是哪个命令，进行对应的处理
			{
				case CMD_SNOOZE:
				/* 来自 响铃页 按了“贪睡”，所以要设置一个贪睡的对应的对 RTC 的闹钟寄存器的配置和对snooze这个结构体的信息配置 */
				/* 调用 MyRTC.c 的 Alarm_SetSnooze 函数去设置贪睡闹钟 */
				Alarm_SetSnooze(snooze_time);
				break;

				case CMD_FIRED:
				/* 来自 RTC 中断（一共有4种类型的中断）：结合snooze结构体（存在于SRAM）来判断是来自哪种中断 ①循环闹钟 ②一次性闹钟 ③循环闹钟的贪睡到时 ④一次性闹钟的贪睡到时*/
				/* 知道是什么类型的中断，进行对应的对 RTC 的闹钟寄存器的配置和对snooze结构体的信息配置 */

				/* ★改（漏洞补丁）：先看响铃页在不在最上面。
				   【为什么要这道门】响铃页是【插入型】页面，压栈深度是有限的
				   （main.c 的 PAGE_STACK_DEPTH）。如果已经在响铃页了还再压一层：
				     · 页面总管会把【原来那个响铃任务】挂起，然后用新任务覆盖
				       page_task[PAGE_ALARM_RING] 这个句柄 —— 老任务从此永久挂起，
				       栈也永远收不回来（任务泄漏）
				     · 页面栈也被多占一层，闹钟自己就把自己的位置挤掉了
				   【规矩】已经在响铃页 → 只让它接着响，不再切页。
				   （这也是当初设计里写的"已在响铃页又收 CMD_FIRED 只重响不切页"。）*/
				if(alarm_ring_shown == 0)
				{
					My_Send_Task_Queue(PAGE_ALARM_RING);
				}

				break;
			}
		}
	}
}


/*-------------------------------------------------------------------------任务：闹钟管理任务（一开机就后台运行）*/


/*函数：给Queue_Alarm_Manager队列发送队列信息（非中断）--------------------------------------------------------------------*/
/* ★改：加 static —— 只有响铃页（本文件内）调它，没有别处引用 */
static void Send_Queue_Alarm_Manager(AlarmCmd_t cmd_to_send)
{
	AlarmMsg_t msg = {0};
	msg.cmd = cmd_to_send;
	xQueueSend(Queue_Alarm_Manager, &msg, 0);
}

/*--------------------------------------------------------------------函数：给Queue_Alarm_Manager队列发送队列信息（非中断）*/






/*ALR闹钟时间到触发的中断的中断回调函数的实现-------------------------------------------------------------------------*/
/*
   RTC 闹钟响
   → 📌中断回调发 CMD_FIRED，如果当前处于低功耗，先通过pw总线的请求位去通知低功耗框架先恢复成 NORMAL 态
   → 唤醒 Alarm_Manager
   → Alarm_Manager 处理（只有在 NORMAL 态才会处理），发 PAGE_ALARM_RING
   → 唤醒 Task_PageManager
   → Task_PageManager 挂起当前页，创建响铃页
*/
void HAL_RTC_AlarmAEventCallback(RTC_HandleTypeDef *hrtc)
{
	AlarmMsg_t msg = {0};
	msg.cmd = CMD_FIRED;

	// 定义局部变量xHigherPriorityTaskWoken
	// 它是一个“标记”，用来记一件事：这次发队列，有没有唤醒一个比当前被打断任务优先级更高的任务
	// 默认值给 pdFALSE
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;

	// #1. 只要 ALR 触发中断，就无条件发送队列去通知闹钟管理任务
	xQueueSendToBackFromISR(Queue_Alarm_Manager,&msg,&xHigherPriorityTaskWoken);
	/*这个函数的第三个参数（输出参数 xHigherPriorityTaskWoken）：
			1. 如果本次发队列操作唤醒了比 “被打断的当前任务” 优先级更高的任务 → 标记为`pdTRUE`
			2. 没有唤醒任何任务，或被唤醒的任务优先级不高于被打断任务 → 标记为 `pdFALSE`
	*/

	// #2. 根据当前状态通知低功耗框架是否要恢复（通过置请求位）：
	if(pw.now_flag != NORMAL)	// 低功耗状态（熄屏/停机）
	{
		pw.wake_source = WAKE_ALR;	// 置【标记标志位】唤醒类型标志位
		pw.resume_flag = (pw.now_flag == SCREEN_OFF) ? WAKE_FROM_SCREEN_OFF : WAKE_FROM_STOP; // 置【请求标志位】恢复方式
	}

	portYIELD_FROM_ISR( xHigherPriorityTaskWoken );
	/* portYIELD_FROM_ISR() 宏的作用：
		1. 如果 xHigherPriorityTaskWoken == pdTRUE → 中断退出后，调度器从就绪链表里挑优先级最高的任务来跑。
		2. 如果 xHigherPriorityTaskWoken == pdFALSE → 中断退出后，回到刚才被打断的任务继续跑，高优先级任务要等到下一次调度机会才跑。
      注意：
		xHigherPriorityTaskWoken 只决定“中断退出后立刻切不切”，重点是“立刻切”，它并不决定“这个任务能不能跑”。
		就算不立即切，等当前那个任务跑完阻塞，就轮到闹钟管理任务了，它也能跑，只是要等到下一次调度机会。
		xQueueSendToBackFromISR发送队列唤醒了闹钟管理任务，本质是把闹钟管理任务从阻塞态变成就绪态，
		xHigherPriorityTaskWoken 只决定根据闹钟管理任务（被唤醒的任务）和当前被打断任务的优先级，决定中断退出后是立刻切到闹钟管理任务（也就是立马调动一次调度器），还是继续跑当前被打断任务。
	 */
}

/*-------------------------------------------------------------------------ALR闹钟时间到触发的中断的中断回调函数的实现*/




/* ############################################################################
 * #  二、闹钟配置页（覆盖型页面）
 * ############################################################################ */

/* ---- 光标位置：导航态改成【5 项】----
   ★改（2026-09-28）：反色改成"两级"之后，导航态是按【选项名】走的：
     使能 / 时间 / 循环 / 保存 / 返回 —— 原来的 时/分/秒 三项
     合并成「时间」一项（时分秒变成"进了时间的填框之后"才出现的三个框）。
   所以编号从 1~7 重排成 0~4。 */
#define ALARM_ITEM_ENABLE   0       /* 使能 */
#define ALARM_ITEM_TIME     1       /* 时间（进填框后内部再分 时/分/秒）*/
#define ALARM_ITEM_RECUR    2       /* 循环 */
#define ALARM_ITEM_SAVE     3       /* 保存 */
#define ALARM_ITEM_RETURN   4       /* 返回 */
#define ALARM_ITEM_COUNT    5       /* 纯计数哨兵（不是选项）*/

/* ---- 页面状态：两级光标 ----
   ★ 导航态（alarm_edit==0）：反色在【选项名】上（使能 / 时间 / 循环 / 保存 / 返回）
   ★ 编辑态（alarm_edit==1）：反色在【值】上（开/关、时/分/秒、每天/一次）
   进页面时必须把 alarm_edit 清 0（见 Alarm_Set_UI 开头）。 */
static uint8_t alarm_cursor     = ALARM_ITEM_ENABLE;   /* 导航态：光标在第几项（0~4）*/
static uint8_t alarm_edit       = 0;                   /* 0=导航态；1=编辑态 */
static uint8_t alarm_time_field = 0;                   /* 编辑「时间」时当前在哪个框：0=时 1=分 2=秒 */

/* ★改：g_alarm / snooze / Alarm_Save / Alarm_Load / Alarm_Apply / Snooze_Save
        这些声明原本写在函数内部（extern），但 MyRTC.h 里本来就有，
        本文件已经 include 了 MyRTC.h，所以函数里那些 extern 是多余的，一并去掉。*/


/*函数：画一帧配置页-------------------------------------------------------------------------*/
/* ★改：原来这段是直接摊在任务循环里的，现在单独抽成"UI 层"一个函数（内容一字未改）。 */
static void Alarm_Set_Draw(void)
{
    OLED_Clear();

    /* ===================== 布局：128×64 / 汉字 16×16 ⇒ 只有 4 行 =====================
       ★ 原来那版有两个毛病：
         · 三行用的是 12 像素行距（16 / 28 / 40）→ 每两行重叠 4 个像素 ✗
         · 保存/返回放在 y=54 → 54+16 = 70 > 64，下面 6 个像素被屏幕切掉 ✗
         现在改成 4 行 × 16 像素：0 / 16 / 32 / 48，正好铺满 64 ✓
       ★ 七个选项这样摆：第 2 行分左右两栏（使能 | 循环），第 3 行整行给时间，
         第 4 行放两个按钮。 */

    /* ---- 第 1 行：标题 ---- */
    OLED_ShowChinese(0, 0, "闹钟设置");

    /* ---- 第 2 行：左栏 使能 / 右栏 循环 ---- */
    OLED_ShowChinese(0, 16, "使能");
    if(g_alarm.enabled) OLED_ShowChinese(40, 16, "开");
    else                OLED_ShowChinese(40, 16, "关");

    OLED_ShowChinese(64, 16, "循环");
    if(g_alarm.recur) OLED_ShowChinese(96, 16, "每天");
    else              OLED_ShowChinese(96, 16, "一次");

    /* ---- 第 3 行：时间（换成 8×16 大字，8 个字符 = 64 像素 ⇒ 40..104）---- */
    OLED_ShowChinese(0, 32, "时间");
    OLED_Printf(40, 32, OLED_8X16, "%02d:%02d:%02d",
                g_alarm.hours, g_alarm.minutes, g_alarm.seconds);

    /* ---- 第 4 行：两个按钮 ---- */
    OLED_ShowChinese(8,  48, "保存");
    OLED_ShowChinese(88, 48, "返回");

    /* ===================== 光标反色：两级 =====================
       ★ 导航态（alarm_edit==0）→ 反色在【选项名】上（名字都是 2 字 = 32 像素宽）
       ★ 编辑态（alarm_edit==1）→ 反色在【值】上（进了填框才反色到框上）
       ★ 保存 / 返回 没有填框：导航态反色＝选中，按确认直接执行
       ★ 一律 16 高（和汉字一样），否则盖不住 */
    if(alarm_edit == 0)
    {
        /* ---- 导航态：反色在选项名上 ---- */
        switch(alarm_cursor)
        {
            case ALARM_ITEM_ENABLE: OLED_ReverseArea(0,  16, 32, 16);  break;   /* 「使能」*/
            case ALARM_ITEM_TIME:   OLED_ReverseArea(0,  32, 32, 16);  break;   /* 「时间」*/
            case ALARM_ITEM_RECUR:  OLED_ReverseArea(64, 16, 32, 16);  break;   /* 「循环」*/
            case ALARM_ITEM_SAVE:   OLED_ReverseArea(8,  48, 32, 16);  break;   /* 「保存」*/
            default:                OLED_ReverseArea(88, 48, 32, 16);  break;   /* 「返回」*/
        }
    }
    else
    {
        /* ---- 编辑态：反色在值上 ----
           时间的数字是 8×16、每个数字 8 像素宽，"HH:MM:SS" 从 40 开始
           ⇒ 时 40..56、分 64..80、秒 88..104 */
        switch(alarm_cursor)
        {
            case ALARM_ITEM_ENABLE: OLED_ReverseArea(40, 16, 16, 16);  break;   /* 开 / 关 */

            case ALARM_ITEM_TIME:                                               /* 时 / 分 / 秒 */
                if(alarm_time_field == 0)      OLED_ReverseArea(40, 32, 16, 16);
                else if(alarm_time_field == 1) OLED_ReverseArea(64, 32, 16, 16);
                else                           OLED_ReverseArea(88, 32, 16, 16);
                break;

            case ALARM_ITEM_RECUR:  OLED_ReverseArea(96, 16, 32, 16);  break;   /* 每天 / 一次 */

            default: break;     /* 保存 / 返回 不会进编辑态 */
        }
    }

    OLED_Update();
}


/*函数：加/减 1 并回绕（越界从另一端回来）--------------------------------------------------*/
/* 【传入参数】uint8_t v —— 当前值；int8_t delta —— -1 减 / +1 加
              uint8_t lo/hi —— 允许的最小/最大值
   【返回】改完的值
   【说明】★改：原来每个字段里都手写一遍"到顶了回最小值 / 到底了回最大值"，
                 这里收成一个函数，行为一字不差。 */
static uint8_t Alarm_Wrap(uint8_t v, int8_t delta, uint8_t lo, uint8_t hi)
{
    if(delta < 0)   return (v <= lo) ? hi : (uint8_t)(v - 1);
    else            return (v >= hi) ? lo : (uint8_t)(v + 1);
}


/*函数：挪光标（上/下一项）----------------------------------------------------------------*/
/* 【说明】★改（2026-09-28）：导航态现在是 5 项（使能/时间/循环/保存/返回），0~4 循环。 */
static void Alarm_CursorMove(int8_t delta)
{
    if(delta < 0)
    {
        alarm_cursor = (alarm_cursor == 0) ? (ALARM_ITEM_COUNT - 1) : (uint8_t)(alarm_cursor - 1);
    }
    else
    {
        alarm_cursor = (uint8_t)((alarm_cursor + 1) % ALARM_ITEM_COUNT);
    }
}


/*函数：改当前正在编辑的那个值的数值-----------------------------------------------------------*/
/* 【说明】★改（2026-09-28）：改成"编辑态下按上/下"时调用。
           · 使能 / 循环：只有两个值，上=前一个、下=后一个
           · 时间       ：改【alarm_time_field】指的那一个框（0=时 1=分 2=秒）
           取值一律回绕（Alarm_Wrap）。 */
static void Alarm_Adjust(int8_t delta)
{
    switch(alarm_cursor)
    {
        case ALARM_ITEM_ENABLE:
            g_alarm.enabled = (delta > 0) ? 1 : 0;
            break;

        case ALARM_ITEM_TIME:
            if(alarm_time_field == 0)       g_alarm.hours   = Alarm_Wrap(g_alarm.hours,   delta, 0, 23);
            else if(alarm_time_field == 1)  g_alarm.minutes = Alarm_Wrap(g_alarm.minutes, delta, 0, 59);
            else                            g_alarm.seconds = Alarm_Wrap(g_alarm.seconds, delta, 0, 59);
            break;

        case ALARM_ITEM_RECUR:
            g_alarm.recur = (delta > 0) ? ALARM_DAILY : ALARM_ONCE;
            break;

        default:
            break;      /* 保存/返回 没有可改的值 */
    }
}


/*函数：处理一个语义动作--------------------------------------------------------------------*/
/* 【传入参数】PageAct_t act —— ACT_NONE / ACT_PREV / ACT_NEXT / ACT_OK
   【返回】无
   【说明】★改：这一整块取代了原来的
              "KeyNum = Key_GetNum(); + if(pw.now_flag==NORMAL) + if(edit_field==0){...} else {...}"。
              两种模式（导航 / 编辑）的分法、以及每个键干什么，都和原来一致。 */
static void Alarm_OnAction(PageAct_t act)
{
    if(act == ACT_NONE)  return;

    /* ===================== 编辑态：上/下 改数值，确认 换框（换完退出）===================== */
    if(alarm_edit != 0)
    {
        if(act == ACT_PREV)         Alarm_Adjust(-1);       /* 上一个值 */
        else if(act == ACT_NEXT)    Alarm_Adjust(+1);       /* 下一个值 */
        else                        /* ACT_OK */
        {
            /* 只有「时间」有多个框：时 → 分 → 秒 →（在"秒"上再按确认）退出编辑
               使能 / 循环 只有一个值，按确认就直接退出。 */
            if(alarm_cursor == ALARM_ITEM_TIME && alarm_time_field < 2)
            {
                alarm_time_field++;         /* 换到下一个框 */
            }
            else
            {
                alarm_edit = 0;             /* 退出编辑，回导航态 */
            }
        }
        return;
    }

    /* ===================== 导航态：上/下 挪光标，确认 进入/执行 ===================== */
    if(act == ACT_PREV)     { Alarm_CursorMove(-1); return; }
    if(act == ACT_NEXT)     { Alarm_CursorMove(+1); return; }

    /* 剩下的就是 ACT_OK */
    if(alarm_cursor == ALARM_ITEM_SAVE)
    {
        Alarm_Apply();
        Alarm_Save();	// 序列化写入BKP寄存器

        /* ★改：原来这里是 OLED_Clear + OLED_Update + pw.ScreenOff_Permit = 0
                + My_Send_Task_Queue(PAGE_MENU) 四行；
                现在清屏和切页打包在 Page_Goto 里，
                熄屏政策也不用管了（页面总管按 page_desc[PAGE_ALARM_SET].keep_on 统一设）。*/
        Page_Goto(PAGE_MENU);
    }
    else if(alarm_cursor == ALARM_ITEM_RETURN)
    {
        Alarm_Load();	// 从BKP寄存器反序列化读出（不保存：重新载入即等于取消本次修改）

        /* ★改：同上，四行并成一行 */
        Page_Goto(PAGE_MENU);
    }
    else
    {
        /* 使能 / 时间 / 循环 → 进入编辑态（反色从"选项名"移到"值"上）*/
        alarm_edit = 1;
        alarm_time_field = 0;       /* 时间是三个框，从"时"开始 */
    }
}


/*任务函数：闹钟配置页面UI-------------------------------------------------------------------------*/
void Alarm_Set_UI(void *argument)
{
    /* ★改：进页面一律从【导航态】开始（反色在选项名上）。
            （alarm_edit / alarm_time_field 都是文件级变量，
              不显式清就会带着上次的状态进来）*/
    alarm_edit       = 0;
    alarm_time_field = 0;

    Alarm_Load();   // 进入页面时从 BKP 恢复已保存的配置

    while(1)
    {
        Alarm_OnAction(Page_ReadKey());     /* ★改：读键 → 语义动作 → 处理 */
        Alarm_Set_Draw();                   /* 画一帧 */

        /* 沿用原来的 50ms 周期 */
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}


/*-------------------------------------------------------------------------任务函数：闹钟配置页面UI*/


/* ############################################################################
 * #  三、响铃页（插入型页面）
 * ############################################################################ */

/*函数：响铃页面UI-------------------------------------------------------------------------*/
/* ★改：加 static —— 只有本文件（响铃页任务）调它，已经 grep 过没有别处引用 */
static void Alarm_Ring_Draw(void)
{
	/* ===================== 显示 UI ===================== */
	OLED_Clear();

	// 1.（正中间）显示 闹铃图标
	OLED_ShowChinese(48, 8, "闹钟");
	// 2.（下面小字）显示“按确认键关闭，按其他键贪睡”
	/* ★ 布局按 4 行 × 16 像素排（128×64 / 汉字 16×16）：
	   原来这两行在 y=36 / y=52，而 52+16 = 68 > 64 ⇒ 最后一行下面 6 个像素被切掉 ✗
	   现在挪到 26 / 42：两行都完整（42+16 = 58 ≤ 64 ✓），左右也居中了 */
	OLED_ShowChinese(16, 26, "确认键：关闭");     /* 5 字 = 80 像素 ⇒ 16..96 ✓ */
	OLED_ShowChinese(16, 42, "其他键：贪睡");     /* 同上 ✓ */

	OLED_Update();
}

/*-------------------------------------------------------------------------函数：响铃页面UI*/


/*任务函数：响铃页面任务-------------------------------------------------------------------------*/
/* 【它是什么】插入型页面：被总管压在当前页面之上，退出时自己弹栈回去（弹回谁不用管）。
   【退出方式】两个分支都是"请求 + 弹栈"：
                 其他键（上/下）→ 贪睡（发 CMD_SNOOZE 给总管，5 分钟后再响）
                 确认键        → 关闭闹钟（按循环类型决定要不要撤防）        */
void Alarm_Ring(void *argument)
{
	/* ★改：标记"响铃页正开着"，让 Alarm_Manager 别在响铃页还开着时又压一层 */
	alarm_ring_shown = 1;

	while(1)
	{
		PageAct_t act;

		// 显示响铃页 UI
		Alarm_Ring_Draw();

		/* ★改：原来这里是 KeyNum = Key_GetNum() + 熄屏分支(key_irq) + 亮屏分支；
		        现在一句 Page_ReadKey() 拿到语义动作（它内部已经处理了"熄屏态不响应"
		        和"有操作就清亮屏计时"两件事）。*/
		act = Page_ReadKey();

		/* （待写）停止蜂鸣器 */

		if(act == ACT_PREV || act == ACT_NEXT)		// 上一项 或 下一项 ：请求贪睡
		{
			Send_Queue_Alarm_Manager(CMD_SNOOZE); // 发送贪睡命令给闹钟管理任务：设置一个贪睡闹钟

			/* ★改：原来这行是 My_Send_Pop()，而且没有清屏 —— 于是响铃画面会残留
			        在被恢复的那一页上，直到总管把本任务删掉。
			        Page_Pop() = 清屏 + 弹栈，两件事一起做。 */
			alarm_ring_shown = 0;
			Page_Pop(); 	// 弹栈：切回响铃页之前那一页（弹回谁由页面栈说了算）
		}

		else if(act == ACT_OK) // 确认 → 关闭闹钟
		{
			if(snooze.active) // 是贪睡闹钟
			{
				if(snooze.for_recurring)	// ③📌循环闹钟的贪睡到时
				{
					snooze.active = 0;		// 贪睡结束，清除标记
					Snooze_Save();
					Alarm_Apply();			// 配置闹钟信息：恢复循环闹钟（每日重新生效）
				}
				else	// ④📌一次性闹钟的贪睡到时
				{
					snooze.active = 0;		// 贪睡结束，清除标记
					g_alarm.enabled = 0;	// 一次性闹钟到此结束
					Alarm_Save();
					Snooze_Save();
					Alarm_Apply();			// 配置闹钟信息：关闭闹钟
				}
			}

			else // snooze.active == 0	即系不是贪睡闹钟
			{
				if(g_alarm.recur == ALARM_DAILY)	// ①📌循环闹钟
				{
					;// 无须处理，循环闹钟（每日重新生效）
				}
				else	// ②📌一次性闹钟
				{
					g_alarm.enabled = 0;	// 一次性闹钟到此结束
					Alarm_Save();
					Alarm_Apply();			// 配置闹钟信息：关闭闹钟
				}
			}

			/* ★改：原来这里是 OLED_Clear + OLED_Update + My_Send_Pop 三行，
			        现在是 Page_Pop() 一行（清屏 + 弹栈）*/
			alarm_ring_shown = 0;
			Page_Pop();		// 弹栈：切回响铃页之前那一页
		}

		vTaskDelay(pdMS_TO_TICKS(50));
	}
}

/*-------------------------------------------------------------------------任务函数：响铃页面任务*/






////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////闹钟功能	END///////////
////////////////////////////////////////////////////////////////////////////////////////闹钟功能	END///////////
////////////////////////////////////////////////////////////////////////////////////////闹钟功能	END///////////
////////////////////////////////////////////////////////////////////////////////////////闹钟功能	END///////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
