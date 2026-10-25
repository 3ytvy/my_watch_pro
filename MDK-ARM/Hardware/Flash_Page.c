/* ============================================================================
 * 手电筒页
 * ============================================================================
 * 【业务逻辑】
 *   · 两个选项：【返回】【开关手电筒】，光标在这两个之间循环
 *   · Key1 = 上一项，Key2 = 下一项
 *   · Key3 = 确认：
 *        选中【返回】→ 回菜单（允许自动熄屏）
 *        选中【开关手电筒】→ 灯开着就关掉，灯关着就打开
 *   · 选项文字会跟着灯的状态变：没开时显示"开启手电筒"，开着时显示"关闭手电筒"
 *   · 选中的那一项反色显示
 *
 * 【分四层】
 *
 *      ┌───────────────────────────────────────────────────────────┐
 *      │ 第一层  页面数据   FLASH_ITEM_* / flash_cursor / flash_open │
 *      ├───────────────────────────────────────────────────────────┤
 *      │ 第二层  UI 层      Flash_Draw()                            │
 *      ├───────────────────────────────────────────────────────────┤
 *      │ 第三层  动作层     Flash_SetLamp()（硬件）/ Flash_OnAction()│
 *      ├───────────────────────────────────────────────────────────┤
 *      │ 第四层  页面任务   Flash_Page()                            │
 *      └───────────────────────────────────────────────────────────┘
 *
 * 【依赖】
 *   Page_Common.h —— Page_ReadKey() / Page_Goto()
 * ============================================================================ */

#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

#include "public.h"
#include "OLED.h"
#include "Page_Common.h"
#include "Flash_Page.h"


/* ############################################################################
 * #  第一层 · 页面数据
 * ############################################################################ */

/* ---- 硬件相关（引脚是"这个模块自己的事"，收成宏，将来换引脚只改这里）---- */
#define FLASH_LAMP_PORT     GPIOA
#define FLASH_LAMP_PIN      GPIO_PIN_3

/* ---- 选项 ---- */
#define FLASH_ITEM_RETURN   0    /* 【返回】 */
#define FLASH_ITEM_TOGGLE   1    /* 【开关手电筒】 */
#define FLASH_ITEM_COUNT    2

static uint8_t flash_cursor = FLASH_ITEM_RETURN;    /* 光标：0 ~ FLASH_ITEM_COUNT-1 */

/* ---- 对外共享的状态（声明在 Flash_Page.h）---- */
uint8_t flash_open  = 0;        /* 1 = 手电筒开着 */
uint8_t flash_power = 75;       /* 亮度（目前还没用到，先留着）*/


/* ############################################################################
 * #  第二层 · UI 层
 * ############################################################################ */

/*函数：画一帧手电筒页---------------------------------------------------------------*/
static void Flash_Draw(void)
{
    OLED_Clear();

    OLED_ShowImage(0, 0, 16, 16, Return);

    /* 选项文字跟着"灯开着没"变 */
    if(flash_open == 0)
    {
        OLED_ShowChinese(0, 16, "开启手电筒");
    }
    else
    {
        OLED_ShowChinese(0, 16, "关闭手电筒");
    }

    if(flash_cursor == FLASH_ITEM_RETURN)
    {
        OLED_ReverseArea(0, 0, 16, 16);
    }
    else
    {
        OLED_ReverseArea(0, 16, 80, 16);
    }

    OLED_Update();
}


/* ############################################################################
 * #  第三层 · 动作层
 * ############################################################################ */

/*函数：控制手电筒的灯（硬件动作）---------------------------------------------------*/
/* 【传入参数】
        uint8_t on —— 1 = 开灯，0 = 关灯
   【返回】无
   【说明】只在这里出现"哪个引脚、什么电平"。
           ★ 以后想改成 PWM 调亮度（用 flash_power），也只改这一个函数。 */
static void Flash_SetLamp(uint8_t on)
{
    /* 这个板子的手电筒是低电平点亮的（和原来代码一致）*/
    HAL_GPIO_WritePin(FLASH_LAMP_PORT, FLASH_LAMP_PIN,
                      on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}


/*函数：把灯切换一下（开→关，关→开）------------------------------------------------*/
static void Flash_ToggleLamp(void)
{
    if(flash_open == 0)
    {
        Flash_SetLamp(1);
        flash_open = 1;
    }
    else
    {
        Flash_SetLamp(0);
        flash_open = 0;
    }
}


/*函数：处理一个语义动作-------------------------------------------------------------*/
/* 【传入参数】PageAct_t act —— ACT_NONE / ACT_PREV / ACT_NEXT / ACT_OK
   【返回】无 */
static void Flash_OnAction(PageAct_t act)
{
    switch(act)
    {
        case ACT_PREV:
            flash_cursor = (flash_cursor == 0) ? (FLASH_ITEM_COUNT - 1) : (flash_cursor - 1);
            break;

        case ACT_NEXT:
            flash_cursor = (flash_cursor + 1) % FLASH_ITEM_COUNT;
            break;

        case ACT_OK:
            if(flash_cursor == FLASH_ITEM_RETURN)
            {
                /* 【返回】→ 回菜单 */
                Page_Goto(PAGE_MENU);
            }
            else /* FLASH_ITEM_TOGGLE */
            {
                Flash_ToggleLamp();
            }
            break;

        default:
            break;
    }
}


/* ############################################################################
 * #  第四层 · 页面任务
 * ############################################################################ */

/*函数：手电筒页任务-----------------------------------------------------------------*/
/* 【传入参数】
        void *argument —— FreeRTOS 建任务时传进来的参数（本页用不到，传的是 NULL）
   【返回】无（死循环） */
void Flash_Page(void *argument)
{
    while(1)
    {
        Flash_OnAction(Page_ReadKey());     /* ① 读键 → 语义动作 → 处理 */
        Flash_Draw();                       /* ② 画一帧 */
        vTaskDelay(pdMS_TO_TICKS(PAGE_PERIOD_MS));
    }
}
