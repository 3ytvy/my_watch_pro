/* ============================================================================
 * 秒表页
 * ============================================================================
 * 暂停逻辑：
 * 
 * 【暂停为什么要"两个变量"】
 *   如果只有"开始 → 停止"，一个起点就够了。但秒表有【暂停/继续】，
 *   一暂停就得把这一段"结算"掉：
 *
 *       累计 stw_acc_ms   +   本段起点 stw_start_ms
 *
 *       【开始】  stw_acc_ms = 0;  stw_start_ms = now      （从头计）
 *       【暂停】  stw_acc_ms += now - stw_start_ms         （把这一段结算进累计）
 *       【继续】  stw_start_ms = now                       （另起一段）
 *       【显示】  stw_acc_ms + (now - stw_start_ms)        ← 只有"在计时"时才加后半截
 *       【计次】  存的就是按下那一刻的 elapsed 快照
 *
 *   ★ 差值一律用 uint32 无符号减：就算 NowMs() 的 sec*1000 回绕了
 *     （RTC 连续跑满约 49.7 天回绕一次），相减的结果照样是对的。
 *
 * 【分四层】
 *
 *      ┌──────────────────────────────────────────────────────────────┐
 *      │ 第一层 数据层   STW_BTN_* / stw_* 状态 / Stopwatch_ElapsedMs() │
 *      ├──────────────────────────────────────────────────────────────┤
 *      │ 第二层 UI 层    Stopwatch_Split() / Stopwatch_Draw()          │
 *      ├──────────────────────────────────────────────────────────────┤
 *      │ 第三层 动作层   Stopwatch_Start/Settle/Resume/Lap/Reset       │
 *      │                 Stopwatch_OnAction()                          │
 *      ├──────────────────────────────────────────────────────────────┤
 *      │ 第四层 页面任务 Stopwatch_Page()                              │
 *      └──────────────────────────────────────────────────────────────┘
 *
 * 【依赖】
 *   Page_Common.h —— Page_ReadKey() / Page_Goto()
 *   MyRTC.h       —— MyRTC_NowMs()  
 * ============================================================================ */

#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

#include "public.h"
#include "OLED.h"
#include "MyRTC.h"
#include "Page_Common.h"
#include "Stopwatch_Page.h"




/* ############################################################################
 * #  第一层 · 数据层
 * ############################################################################ */

/* ---- 三个按钮 ---- */
#define STW_BTN_MAIN    0       /* 第一个：开始 / 计次 / 继续（语义随状态变）*/
#define STW_BTN_PAUSE   1       /* 第二个：暂停 */
#define STW_BTN_EXIT    2       /* 第三个：退出 */
#define STW_BTN_COUNT   3

/* ---- 计次最多存几条 ---- */
#define STW_LAP_MAX     4

/* ---- 页面布局（坐标全部沿用原来那一版，一个像素都没挪）---- */
#define STW_TIME_X      16      /* 大号计时 */
#define STW_TIME_Y      3
#define STW_HOUR_X      0       /* 小时（只在计时超过 1 小时时才画）*/
#define STW_HOUR_Y      7
#define STW_BTN_X       88      /* 右边一列按钮 */
#define STW_BTN_Y0      5
#define STW_BTN_DY      18      /* 按钮之间的行距 */
#define STW_BTN_W       32
#define STW_BTN_H       16
#define STW_LAP_X       23      /* 计次记录（最多 4 行）*/
#define STW_LAP_Y0      22
#define STW_LAP_DY      8
#define STW_LAP_HOUR_X  4       /* 计次记录的小时前缀 */

/* ---- 页面状态（全部本层私有）---- */
static uint8_t  stw_cursor   = STW_BTN_MAIN;    /* 光标停在哪个按钮（0~2）*/
static uint8_t  stw_running  = 0;               /* 1 = 正在计时（原名 open_clk）*/
static uint8_t  stw_paused   = 0;               /* 1 = 计时中按过暂停（原名 paulse）*/
static uint32_t stw_acc_ms   = 0;               /* 已经结算掉的累计毫秒 */
static uint32_t stw_start_ms = 0;               /* 本段的起点时间戳 */
static uint8_t  stw_lap_cnt  = 0;               /* 已经记了几条计次（原名 lap_flag）*/
static uint32_t stw_lap_ms[STW_LAP_MAX];        /* 计次记录（原名 time_lap_buf0~3）*/


/*函数：算"到现在为止一共计了多久"（毫秒）-------------------------------------------*/
/* 【传入参数】无
   【返回】累计毫秒数
   【说明】本页唯一"算时间"的地方 —— 显示和计次都问它要，别处不许自己算。
           计时中 = 已结算的 + 本段（现在 − 起点）；没在计时 = 只有已结算的。
           差值用无符号减，跨 u32 回绕也是对的（见文件头）。 */
static uint32_t Stopwatch_ElapsedMs(void)
{
    if(stw_running)
    {
        return stw_acc_ms + (MyRTC_NowMs() - stw_start_ms);
    }
    return stw_acc_ms;
}


/* ############################################################################
 * #  第二层 · UI 层
 * ############################################################################ */

/*函数：输入一个时间戳（单位：毫秒），拆成 时/分/秒/百分秒 的形式 ------------------------------------------------*/
/* 【传入参数】
        uint32_t ms  —— 要拆的毫秒数（时间戳）
        uint8_t *buf —— 装结果的数组，4 个字节：
                        buf[0] = 分   buf[1] = 秒
                        buf[2] = 百分秒   buf[3] = 时
                        （沿用原来 time_buf[] 的顺序，显示那两行一行都不用改）
   【返回】无 */
static void Stopwatch_Split(uint32_t ms, uint8_t *buf)
{
    buf[0] = (uint8_t)((ms / 60000u) % 60u);        /* 分 */
    buf[1] = (uint8_t)((ms / 1000u)  % 60u);        /* 秒 */
    buf[2] = (uint8_t)((ms / 10u)    % 100u);       /* 百分秒（两位）*/
    buf[3] = (uint8_t)(ms / 3600000u);              /* 时（到 255 小时封顶，够用）*/
}


/*函数：画一帧------------------------------------------------------------------------*/
static void Stopwatch_Draw(void)
{
    uint8_t  t[4];              /* 计时的 分/秒/百分秒/时 */
    uint8_t  l[4];              /* 计次的 分/秒/百分秒/时 */
    uint8_t  i;
    uint8_t  y;
    uint32_t elapsed = Stopwatch_ElapsedMs();   /* ★ 时间在这里现算，不累加 */

    OLED_Clear();

    /* ---- 上方大号计时：分:秒.百分秒 ---- */
    Stopwatch_Split(elapsed, t);
    OLED_Printf(STW_TIME_X, STW_TIME_Y, OLED_8X16, "%02d:%02d.%02d", t[0], t[1], t[2]);
    if(t[3] != 0)
    {
        OLED_Printf(STW_HOUR_X, STW_HOUR_Y, OLED_6X8, "%02dh", t[3]);
    }

    /* ---- 右边一列按钮（第一个的字随状态变）---- */
    if(stw_running)         OLED_ShowChinese(STW_BTN_X, STW_BTN_Y0, "计次");
    else if(stw_paused)     OLED_ShowChinese(STW_BTN_X, STW_BTN_Y0, "继续");
    else                    OLED_ShowChinese(STW_BTN_X, STW_BTN_Y0, "开始");

    OLED_ShowChinese(STW_BTN_X, STW_BTN_Y0 + STW_BTN_DY,     "暂停");
    OLED_ShowChinese(STW_BTN_X, STW_BTN_Y0 + STW_BTN_DY * 2, "退出");

    /* ---- 计次记录：按记录的先后从上往下排，最多 4 行 ---- */
    for(i = 0; i < stw_lap_cnt && i < STW_LAP_MAX; i++)
    {
        y = STW_LAP_Y0 + i * STW_LAP_DY;

        Stopwatch_Split(stw_lap_ms[i], l);
        OLED_Printf(STW_LAP_X, y, OLED_6X8, "%02d:%02d:%02d", l[0], l[1], l[2]);
        if(l[3] != 0)
        {
            OLED_Printf(STW_LAP_HOUR_X, y, OLED_6X8, "%02dh", l[3]);
        }
    }

    /* ---- 光标停的那个按钮反色（只反一处）---- */
    OLED_ReverseArea(STW_BTN_X, STW_BTN_Y0 + stw_cursor * STW_BTN_DY,
                     STW_BTN_W, STW_BTN_H);

    OLED_Update();
}


/* ############################################################################
 * #  第三层 · 动作层
 * ############################################################################ */

/*函数：开始计时（从 0 开始）---------------------------------------------------------*/
static void Stopwatch_Start(void)
{
    stw_acc_ms   = 0;
    stw_start_ms = MyRTC_NowMs();
    stw_running  = 1;
    stw_paused   = 0;
}


/*函数：结算本段并停表（按【暂停】时调用）---------------------------------------------*/
/* 【说明】把"起点到现在"这一段加进累计里。
           ⚠️ 只有正在计时才结算 —— 还没开始就按暂停时，累计本来就是 0，
              无脑去加会算出个天文数字。 */
static void Stopwatch_Settle(void)
{
    if(stw_running)
    {
        stw_acc_ms += MyRTC_NowMs() - stw_start_ms;
        stw_running = 0;
    }
    stw_paused = 1;
}


/*函数：继续计时（另起一段）---------------------------------------------------------*/
static void Stopwatch_Resume(void)
{
    stw_start_ms = MyRTC_NowMs();
    stw_running  = 1;
    stw_paused   = 0;
}


/*函数：记一次计次-------------------------------------------------------------------*/
/* 【说明】存的是按下那一刻的 elapsed 快照。
           记满 4 条之后从第 1 条开始覆盖（和原来 lap_flag 的循环一致）。 */
static void Stopwatch_Lap(void)
{
    if(stw_lap_cnt >= STW_LAP_MAX)
    {
        stw_lap_cnt = 0;            /* 满了，回到第 1 条开始覆盖 */
    }
    stw_lap_ms[stw_lap_cnt] = Stopwatch_ElapsedMs();
    stw_lap_cnt++;
}


/*函数：清空全部状态（退出前 / 进页面时调用）-----------------------------------------*/
/* 【说明】⚠️ 页面的 static 变量【不会】因为任务被删除而自动清零
           （它们在 .data/.bss 里，不在任务栈上）。所以"退出即清零"必须显式写。 */
static void Stopwatch_Reset(void)
{
    uint8_t i;

    stw_running  = 0;
    stw_paused   = 0;
    stw_acc_ms   = 0;
    stw_start_ms = 0;
    stw_lap_cnt  = 0;

    for(i = 0; i < STW_LAP_MAX; i++)
    {
        stw_lap_ms[i] = 0;
    }
}


/*函数：处理一个语义动作-------------------------------------------------------------*/
/* 【传入参数】PageAct_t act —— ACT_NONE / ACT_PREV / ACT_NEXT / ACT_OK
   【返回】无 */
static void Stopwatch_OnAction(PageAct_t act)
{
    if(act == ACT_NONE)  return;

    /* ---- 上下挪光标：三个按钮之间循环 ---- */
    if(act == ACT_PREV)
    {
        stw_cursor = (stw_cursor == 0) ? (STW_BTN_COUNT - 1) : (stw_cursor - 1);
        return;
    }
    if(act == ACT_NEXT)
    {
        stw_cursor = (stw_cursor + 1) % STW_BTN_COUNT;
        return;
    }

    /* ---- 确认：执行光标停着的那个按钮 ---- */
    switch(stw_cursor)
    {
        case STW_BTN_MAIN:      /* 开始 / 计次 / 继续（看当前是什么状态）*/
            if(stw_running)         Stopwatch_Lap();
            else if(stw_paused)     Stopwatch_Resume();
            else                    Stopwatch_Start();
            break;

        case STW_BTN_PAUSE:     /* 暂停 */
            Stopwatch_Settle();
            break;

        case STW_BTN_EXIT:      /* 退出：清空 + 回菜单 */
            Stopwatch_Reset();
            Page_Goto(PAGE_MENU);   /* ★改：Page_Goto 现在是单参数（熄屏政策归 page_desc[]）*/
            break;

        default:
            break;
    }
}


/* ############################################################################
 * #  第四层 · 页面任务
 * ############################################################################ */

/*函数：秒表页任务-------------------------------------------------------------------*/
/* 【传入参数】
        void *argument —— FreeRTOS 建任务时传进来的参数（本页用不到，传的是 NULL）
   【返回】无（死循环）
   【说明】进页面先清成初始状态（和 SetTime_Page 一样，图个稳 —— 反正页面任务
           是"删掉重建"，不依赖上次的残值）。 */
void Stopwatch_Page(void *argument)
{
    Stopwatch_Reset();
    stw_cursor = STW_BTN_MAIN;

    while(1)
    {
        Stopwatch_OnAction(Page_ReadKey());     /* ① 读键 → 语义 → 处理 */
        Stopwatch_Draw();                       /* ② 画一帧（时间在这里现算）*/
        vTaskDelay(pdMS_TO_TICKS(PAGE_PERIOD_MS));
    }
}

