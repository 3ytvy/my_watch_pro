/* ============================================================================
 * 游戏选择页
 * ============================================================================
 * 【用途：只干三件事】
 *   ① 画一张游戏列表
 *   ② 让光标在"返回 + 各个游戏"之间滚
 *   ③ 选中某个游戏 → 把它当"一页"切过去
 * 
 * 【业务逻辑】
 *   · 两个选项：【返回】【谷歌小恐龙】，光标在这两个之间循环
 *   · Key1 = 上一项，Key2 = 下一项，Key3 = 确认；选中的那一项反色
 *   · 选中【返回】→ 回菜单
 *   · 选中某个游戏 → 切到那一页（游戏会在玩完之后自己弹回来）
 * ============================================================================ */

#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

#include "public.h"
#include "OLED.h"
#include "Page_Common.h"
#include "Game_Page.h"


/* ############################################################################
 * #  第一层 · 游戏表 + 页面状态
 * ############################################################################ */

/* ---- 表里一行 = 一个游戏 ---- */
typedef struct {
    PAGE_NUM page;      /* 这个游戏对应哪一页（登记在 main.c 的 page_desc[] 里）*/
    char    *name;      /* 游戏名（显示用）
                           ⚠️ 用 char* 不用 const char* —— OLED_ShowChinese()
                              的第三个参数就是 char*，传 const 会报警告。 */
} GameItem_t;

/* ★ 加一个游戏 = 在下面加一行 + 去 page_desc[] 登记那一页 */
static const GameItem_t game_list[] =
{
    /*     页面         名字       */
    { PAGE_DINO,    "谷歌小恐龙" },
};

#define GAME_COUNT          (sizeof(game_list) / sizeof(game_list[0]))

/* ---- 选项：光标 0 固定是【返回】，1 ~ GAME_COUNT 对应 game_list 里的游戏 ---- */
#define GAME_ITEM_RETURN    0
#define GAME_ITEM_COUNT     (GAME_COUNT + 1)

/* ---- 页面状态 ---- */
static uint8_t game_cursor = GAME_ITEM_RETURN;      /* 光标：0 ~ GAME_ITEM_COUNT-1 */


/* ############################################################################
 * #  第二层 · UI 层
 * ############################################################################ */

/*函数：画一帧选择页------------------------------------------------------------------*/
/* 【说明】现在只有"返回 + 一个游戏"两项，所以画法很简单。
           将来游戏多了、一屏列不下，就在这里改成"列表滚动"，
           其它层一行都不用动。 */
static void Game_DrawSelect(void)
{
    OLED_Clear();

    OLED_ShowImage(0, 0, 16, 16, Return);

    if(game_cursor == GAME_ITEM_RETURN)
    {
        /* 选中【返回】：第二行显示"第一个游戏的名字"，让用户知道有什么游戏 */
        OLED_ShowChinese(0, 16, game_list[0].name);
        OLED_ReverseArea(0, 0, 16, 16);
    }
    else
    {
        /* 选中某个游戏：第二行就显示它 */
        OLED_ShowChinese(0, 16, game_list[game_cursor - 1].name);
        OLED_ReverseArea(0, 16, 80, 16);
    }

    OLED_Update();
}


/* ############################################################################
 * #  第三层 · 动作层
 * ############################################################################ */

/*函数：处理一个语义动作-------------------------------------------------------------*/
/* 【传入参数】PageAct_t act —— ACT_NONE / ACT_PREV / ACT_NEXT / ACT_OK
   【返回】无 */
static void Game_OnSelect(PageAct_t act)
{
    switch(act)
    {
        case ACT_PREV:
            game_cursor = (game_cursor == 0) ? (GAME_ITEM_COUNT - 1) : (game_cursor - 1);
            break;

        case ACT_NEXT:
            game_cursor = (game_cursor + 1) % GAME_ITEM_COUNT;
            break;

        case ACT_OK:
            if(game_cursor == GAME_ITEM_RETURN)
            {
                /* 【返回】→ 回菜单 */
                Page_Goto(PAGE_MENU);
            }
            else
            {
                /* 选中某个游戏 → 切到那一页
                   （光标 1 对应 game_list 的下标 0，所以减 1）

                   ★★ 整个"游戏页 ↔ 游戏"的关系，就只有这一行 ★★
                      切过去之后会发生什么，本页一概不管：
                      什么时候结束、怎么回来，全是游戏自己的事。
                      （它是插入型，所以总管会挂起本页而不是删掉本页。）*/
                Page_Goto(game_list[game_cursor - 1].page);
            }
            break;

        default:
            break;
    }
}


/* ############################################################################
 * #  第四层 · 页面任务
 * ############################################################################ */

/*函数：游戏页任务-------------------------------------------------------------------*/
/* 【传入参数】
        void *argument —— FreeRTOS 建任务时传进来的参数（本页用不到，传的是 NULL）
   【返回】无（死循环）
   【注意】这里【不用】重置 game_cursor：从游戏回来时任务是被 resume 的，
           static 变量原样保留，光标自然还停在原来那一项。 */
void Game_Page(void *argument)
{
    while(1)
    {
        Game_OnSelect(Page_ReadKey());      /* ① 读键 → 语义 → 处理 */
        Game_DrawSelect();                  /* ② 画一帧 */
        vTaskDelay(pdMS_TO_TICKS(PAGE_PERIOD_MS));
    }
}

