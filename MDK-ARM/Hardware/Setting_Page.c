/* ============================================================================
 * 设置页 —— 从 Menu.c 抽出来的独立页面
 * ============================================================================
 * 【业务逻辑：和原来完全一样】
 *   · 两个选项：【返回】【日期时间设置】，光标在这两个之间循环
 *   · Key1 = 上一项，Key2 = 下一项
 *   · Key3 = 确认：
 *        选中【返回】        → 回首页（允许自动熄屏）
 *        选中【日期时间设置】→ 去时间设置页（禁止自动熄屏）
 *   · 选中的那一项反色显示
 *
 * 【分四层】
 *
 *      ┌──────────────────────────────────────────────────┐
 *      │ 第一层  页面数据   SETTING_ITEM_* / setting_cursor │
 *      ├──────────────────────────────────────────────────┤
 *      │ 第二层  UI 层      Setting_Draw()                 │
 *      ├──────────────────────────────────────────────────┤
 *      │ 第三层  动作层     Setting_OnAction()             │
 *      ├──────────────────────────────────────────────────┤
 *      │ 第四层  页面任务   Setting_Page()                 │
 *      └──────────────────────────────────────────────────┘
 *
 * 【依赖】
 *   Page_Common.h —— Page_ReadKey()（读键→语义动作）/ Page_Goto()（切页）
 * ============================================================================ */

#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

#include "public.h"
#include "OLED.h"
#include "Page_Common.h"
#include "Setting_Page.h"


/* ############################################################################
 * #  第一层 · 页面数据
 * ############################################################################ */

/* 两个选项（用 0-based 索引，光标就在这两个之间循环）*/
#define SETTING_ITEM_RETURN    0    /* 【返回】 */
#define SETTING_ITEM_SETTIME   1    /* 【日期时间设置】 */
#define SETTING_ITEM_COUNT     2

static uint8_t setting_cursor = SETTING_ITEM_RETURN;    /* 光标：0 ~ SETTING_ITEM_COUNT-1 */


/* ############################################################################
 * #  第二层 · UI 层（纯画图，不碰按键、不改状态）
 * ############################################################################ */

/*函数：画一帧设置页-----------------------------------------------------------------*/
/* 【传入参数】无
   【返回】无
   【说明】它只读 setting_cursor 决定"哪一项反色"，不改任何东西。 */
static void Setting_Draw(void)
{
    OLED_Clear();

    OLED_ShowImage(0, 0, 16, 16, Return);           /* 左上角的返回图标 */
    OLED_ShowChinese(0, 16, "日期时间设置");

    /* 选中的那一项反色 */
    if(setting_cursor == SETTING_ITEM_RETURN)
    {
        OLED_ReverseArea(0, 0, 16, 16);
    }
    else
    {
        OLED_ReverseArea(0, 16, 96, 16);
    }

    OLED_Update();
}


/* ############################################################################
 * #  第三层 · 动作层（"语义动作" → "改状态 / 切页"）
 * ############################################################################ */

/*函数：光标移到上一项（循环）-------------------------------------------------------*/
static void Setting_Prev(void)
{
    setting_cursor = (setting_cursor == 0) ? (SETTING_ITEM_COUNT - 1) : (setting_cursor - 1);
}


/*函数：光标移到下一项（循环）-------------------------------------------------------*/
static void Setting_Next(void)
{
    setting_cursor = (setting_cursor + 1) % SETTING_ITEM_COUNT;
}


/*函数：处理一个语义动作-------------------------------------------------------------*/
/* 【传入参数】
        PageAct_t act —— 用户这一轮想干什么：
                            ACT_NONE  什么都不做
                            ACT_PREV  上一项
                            ACT_NEXT  下一项
                            ACT_OK    确认
   【返回】无 */
static void Setting_OnAction(PageAct_t act)
{
    switch(act)
    {
        case ACT_PREV:
            Setting_Prev();
            break;

        case ACT_NEXT:
            Setting_Next();
            break;

        case ACT_OK:
            if(setting_cursor == SETTING_ITEM_RETURN)
            {
                /* 【返回】→ 回首页（熄屏政策由 page_desc[] 管，这里不用操心）*/
                Page_Goto(PAGE_HOME);
            }
            else /* SETTING_ITEM_SETTIME */
            {
                /* 【日期时间设置】→ 去时间设置页 */
                Page_Goto(PAGE_SETTIME);
            }
            break;

        default:
            break;
    }
}


/* ############################################################################
 * #  第四层 · 页面任务
 * ############################################################################ */

/*函数：设置页任务-------------------------------------------------------------------*/
/* 【传入参数】
        void *argument —— FreeRTOS 建任务时传进来的参数。
                          本页用不到（page_desc[] 里传的是 NULL）。
   【返回】无（死循环，靠"发切页请求"让页面总管把本任务删掉） */
void Setting_Page(void *argument)
{
    while(1)
    {
        Setting_OnAction(Page_ReadKey());   /* ① 读键 → 语义动作 → 处理 */
        Setting_Draw();                     /* ② 画一帧 */
        vTaskDelay(pdMS_TO_TICKS(PAGE_PERIOD_MS));
    }
}
