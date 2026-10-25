/* ============================================================================
 * 日期时间设置页 —— 从 SetTime.c 重构，并且【改了业务逻辑】
 * ============================================================================
 * 【新逻辑：3 项滚动窗口】
 *
 *   列表（7 项，循环）：[返回] 年 月 日 时 分 秒
 *   屏幕一次显示其中【连续 3 项】，光标（选中项）尽量停在第 3 行；
 *   前面不够 2 项时，就从第 1 项开始显示。
 *
 *   窗口起点：win_start = (pos <= 2) ? 0 : (pos - 2)
 *
 *   ┌────────────┬──────────┬──────────────┐
 *   │    pos     │ win_start│   窗口内容    │
 *   ├────────────┼──────────┼──────────────┤
 *   │ 0 返回     │    0     │[返回] 年  月  │
 *   │ 1 年       │    0     │ 返回 [年] 月  │
 *   │ 2 月       │    0     │ 返回  年 [月] │
 *   │ 3 日       │    1     │[年]  月  日   │
 *   │ 4 时       │    2     │ 月  日  [时]  │
 *   │ 5 分       │    3     │ 日  时  [分]  │
 *   │ 6 秒       │    4     │ 时  分  [秒]  │
 *   │ 0 返回(绕) │    0     │[返回] 年  月  │
 *   └────────────┴──────────┴──────────────┘
 *
 * 【操作】
 *   · 滚动模式：上下键滚列表（换字段）；确认键 →
 *         选中【返回】   → 回设置页
 *         选中某个字段   → 进入【编辑模式】
 *   · 编辑模式：上下键改这个字段的数值（越界回绕）；确认键 → 回到滚动模式
 *
 * 【老逻辑是什么】几个字段堆在两页里、光标 1~7，按确认进一个"死循环函数"改数值。
 *   问题是：6 个字段写了 6 个几乎一样的函数（SetYear/SetMonth/...），
 *   而且每个函数里都重复了一遍读键、清亮屏计时、画图、反色。
 *   现在字段做成了【表】，改数值只有一个函数，加字段只加一行。
 *
 * 【分四层】
 *
 *      ┌────────────────────────────────────────────────────────┐
 *      │ 第一层  数据层  POS_* / time_fields[] / st_pos/st_editing│
 *      ├────────────────────────────────────────────────────────┤
 *      │ 第二层  UI 层   SetTime_Draw()                         │
 *      ├────────────────────────────────────────────────────────┤
 *      │ 第三层  动作层  SetTime_Adjust() / SetTime_OnAction()   │
 *      ├────────────────────────────────────────────────────────┤
 *      │ 第四层  页面任务 SetTime_Page()                        │
 *      └────────────────────────────────────────────────────────┘
 *
 * 【依赖】
 *   Page_Common.h —— Page_ReadKey() / Page_Goto()
 *   MyRTC.h       —— MyRTC_ReadTime() / MyRTC_SetTime() / MyRTC_Time[]
 * ============================================================================ */

#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

#include "public.h"
#include "OLED.h"
#include "MyRTC.h"
#include "Page_Common.h"
#include "SetTime_Page.h"


/* ############################################################################
 * #  第一层 · 数据层
 * ############################################################################ */

/* ---- 滚动列表里的各个位置 ---- */
#define ST_POS_RETURN   0       /* 【返回】 */
#define ST_POS_YEAR     1       /* 年 */
#define ST_POS_MONTH    2       /* 月 */
#define ST_POS_DAY      3       /* 日 */
#define ST_POS_HOUR     4       /* 时 */
#define ST_POS_MIN      5       /* 分 */
#define ST_POS_SEC      6       /* 秒 */
#define ST_POS_COUNT    7       /* 一共 7 个位置 */

/* ---- 字段属性表 ★ 加/改字段只改这张表 ---- */
/* 【说明】"返回"不是字段，所以它不在这张表里。
           表里的第 i 项对应列表位置 (i + 1)。 */
typedef struct {
    char    *label;         /* 显示名（传给 OLED_ShowChinese）*/
    uint8_t  rtc_index;     /* 对应 MyRTC_Time[] 的下标：0=年 1=月 2=日 3=时 4=分 5=秒 */
    uint16_t min;           /* 允许的最小值（再减就回绕到 max）*/
    uint16_t max;           /* 允许的最大值（再加就回绕到 min）*/
} TimeField_t;

static const TimeField_t time_fields[6] =
{
    /* 显示名   时间数组下标  最小   最大 */
    { "年：",      0,       2000,  2099 },
    { "月：",      1,          1,    12 },
    { "日：",      2,          1,    31 },
    { "时：",      3,          0,    23 },
    { "分：",      4,          0,    59 },
    { "秒：",      5,          0,    59 },
};

/* ---- 页面布局 ---- */
#define ST_WIN_ROWS     3       /* 窗口显示几行 */
#define ST_ROW_H        16      /* 行高（每个汉字 16x16）*/
#define ST_ROW_Y0       0       /* 第一行的 y 坐标 */
#define ST_VALUE_X      32      /* 数值从哪个 x 开始画 */
#define ST_REV_W        96      /* 选中时反色区域的宽度 */

/* ---- 页面状态 ---- */
static uint8_t st_pos     = ST_POS_YEAR;    /* 当前选中的位置（0 ~ ST_POS_COUNT-1）*/
static uint8_t st_editing = 0;              /* 0 = 滚动模式，1 = 编辑模式 */


/* ############################################################################
 * #  第二层 · UI 层
 * ############################################################################ */

/*函数：算出窗口的第一行是列表里的第几项----------------------------------------------*/
/* 【规则】让"当前选中项"尽量落在第 3 行；前面不够 2 项时，就从第 1 项开始。
           这也正是 win_start = (pos <= 2) ? 0 : (pos - 2) 的来历。 */
static uint8_t SetTime_WinStart(void)
{
    return (st_pos <= 2) ? 0 : (st_pos - 2);
}


/*函数：画一帧------------------------------------------------------------------------*/
static void SetTime_Draw(void)
{
    uint8_t i;
    uint8_t win_start = SetTime_WinStart();
    uint8_t item;                   /* 这一行画的是列表里的第几项 */
    uint8_t y;                      /* 这一行的 y 坐标 */

    MyRTC_ReadTime();               /* 每次都读最新的时间（RTC 一直在走）*/

    OLED_Clear();

    for(i = 0; i < ST_WIN_ROWS; i++)
    {
        item = win_start + i;
        y    = ST_ROW_Y0 + i * ST_ROW_H;

        if(item >= ST_POS_COUNT)  break;    /* 越过列表末尾就停（防越界）*/

        if(item == ST_POS_RETURN)
        {
            /* 这一项是【返回】 */
            OLED_ShowChinese(0, y, "返回");
        }
        else
        {
            /* 这一项是某个字段：画"年：" + 数值 */
            const TimeField_t *f = &time_fields[item - 1];

            OLED_ShowChinese(0, y, f->label);
            OLED_Printf(ST_VALUE_X, y, OLED_8X16, "%4d", MyRTC_Time[f->rtc_index]);
            /* 统一用 %4d：都右对齐，看起来整齐；
               而且年的 2026 是 4 位，也不会被截。 */
        }

        /* 选中的那一项反色 */
        if(item == st_pos)
        {
            OLED_ReverseArea(0, y, ST_REV_W, ST_ROW_H);
        }
    }

    OLED_Update();
}


/* ############################################################################
 * #  第三层 · 动作层
 * ############################################################################ */

/*函数：把当前选中的字段的数值加/减 1（越界回绕）-------------------------------------*/
/* 【传入参数】int8_t delta —— +1 或 -1
   【返回】无
   【说明】改完立刻写回 RTC（原来 Change_RTC_Time 也是这么做的）。 */
static void SetTime_Adjust(int8_t delta)
{
    const TimeField_t *f;
    int16_t v;

    if(st_pos == ST_POS_RETURN)  return;        /* 返回项没有数值可改 */

    f = &time_fields[st_pos - 1];
    v = (int16_t)MyRTC_Time[f->rtc_index] + delta;

    /* 越界回绕（原来的逻辑就是：超过上限变最小值，小于下限变最大值）*/
    if(v > (int16_t)f->max)  v = (int16_t)f->min;
    if(v < (int16_t)f->min)  v = (int16_t)f->max;

    MyRTC_Time[f->rtc_index] = (int)v;
    MyRTC_SetTime();                            /* 写回 RTC */
}


/*函数：处理一个语义动作-------------------------------------------------------------*/
static void SetTime_OnAction(PageAct_t act)
{
    if(act == ACT_NONE)  return;

    if(st_editing)
    {
        /* ---------- 编辑模式：上下改数值，确认退出编辑 ---------- */
        if(act == ACT_PREV)       SetTime_Adjust(-1);
        else if(act == ACT_NEXT)  SetTime_Adjust(+1);
        else if(act == ACT_OK)    st_editing = 0;       /* 回到滚动模式 */
    }
    else
    {
        /* ---------- 滚动模式：上下滚列表，确认进入 ---------- */
        if(act == ACT_PREV)
        {
            st_pos = (st_pos == 0) ? (ST_POS_COUNT - 1) : (st_pos - 1);
        }
        else if(act == ACT_NEXT)
        {
            st_pos = (st_pos + 1) % ST_POS_COUNT;
        }
        else if(act == ACT_OK)
        {
            if(st_pos == ST_POS_RETURN)
            {
                /* 【返回】→ 回设置页 */
                Page_Goto(PAGE_SETTING);
            }
            else
            {
                st_editing = 1;                         /* 进入编辑模式 */
            }
        }
    }
}


/* ############################################################################
 * #  第四层 · 页面任务
 * ############################################################################ */

/*函数：日期时间设置页任务-----------------------------------------------------------*/
/* 【传入参数】
        void *argument —— FreeRTOS 建任务时传进来的参数（本页用不到，传的是 NULL）
   【返回】无（死循环） */
void SetTime_Page(void *argument)
{
    st_pos     = ST_POS_YEAR;       /* 进页面时，光标停在"年"上 */
    st_editing = 0;

    while(1)
    {
        SetTime_OnAction(Page_ReadKey());   /* ① 读键 → 语义 → 处理 */
        SetTime_Draw();                     /* ② 画一帧 */
        vTaskDelay(pdMS_TO_TICKS(PAGE_PERIOD_MS));
    }
}
