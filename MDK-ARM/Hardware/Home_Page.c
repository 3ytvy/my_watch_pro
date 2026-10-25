/* ============================================================================
 * 首页 —— 从 Menu.c 抽出来的独立页面（并且顺手改了几处）
 * ============================================================================
 * 
 * 【分四层】
 *
 *      ┌──────────────────────────────────────────────────────────────┐
 *      │ 第一层 数据层   HOME_ITEM_* / home_cursor / 电池那几个量      │
 *      ├──────────────────────────────────────────────────────────────┤
 *      │ 第二层 UI 层    Home_DrawBattery() / Home_Draw()             │
 *      ├──────────────────────────────────────────────────────────────┤
 *      │ 第三层 动作层   Home_MeasureBattery() / Home_OnAction()      │
 *      ├──────────────────────────────────────────────────────────────┤
 *      │ 第四层 页面任务 Home_Page()                                  │
 *      └──────────────────────────────────────────────────────────────┘
 *
 * 【依赖】
 *   Page_Common.h   —— Page_ReadKey() / Page_Goto()
 *   MyRTC.h         —— MyRTC_ReadTime() / MyRTC_Time[] / MyRTC_NowMs()
 *   step_counting.h —— step_count（步数）
 *   AD.h            —— AD_GetValue()
 *   OLED_Data.h     —— battery / Menu_ico / Setting_ico / Step_ico_samll 图标
 *   main.c          —— first_open_flag（开机初启标志）
 * ============================================================================ */

#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

#include "public.h"
#include "OLED.h"
#include "MyRTC.h"
#include "AD.h"
#include "step_counting.h"
#include "Page_Common.h"
#include "Home_Page.h"


/* ★改：声明引进来（原来在 Menu.c 里，Menu.h 声明的）。它定义在 main.c */
extern uint8_t first_open_flag;     /* 1 = 初次开机（还没按过确认键）*/


/* ############################################################################
 * #  第一层 · 数据层
 * ############################################################################ */

/* ---- 两个选项 ---- */
#define HOME_ITEM_MENU      0       /* 【菜单】图标 */
#define HOME_ITEM_SETTING   1       /* 【设置】图标 */
#define HOME_ITEM_COUNT     2

/* ★改：原来叫 Clkflag（1~2），和别的页面统一成 0 起的 xxx_cursor */
static uint8_t home_cursor = HOME_ITEM_MENU;    /* 光标：0 ~ HOME_ITEM_COUNT-1 */

/* ---- 电池（本文件私有，★改：加 static —— 外面没人引用）---- */
#define HOME_BAT_SAMPLES    64      /* 每次量电池取多少次求平均（★改：原来 3000）*/
#define HOME_BAT_PERIOD_MS  1000    /* 多久量一次电池（★改：原来每帧都量）*/

static uint16_t ADValue;            /* 滤波后的 AD 值 */
/* ★改：原来这儿还有个 VBAT（电池电压），算了从来没显示过，编译器一直报
        "set but never used"，删了。将来要把电压显示出来时，公式是：
            VBAT = (float)ADValue / 4095 * 3.3;       // 约 3.3V 满量程
        在 Home_MeasureBattery() 里 ADValue 算完之后加一句即可。 */
static int      Battery_Capacity;   /* 电量百分比 0~100 */
static uint32_t home_bat_last_ms;   /* 上一次量电池的时刻（RTC 时间戳）*/


/* ############################################################################
 * #  第二层 · UI 层
 * ############################################################################ */

/*函数：画电池（只画，不采集）--------------------------------------------------------*/
/* 【说明】★改：原来 Show_Battery() 里"采集 + 绘图"混在一起，
           现在采集在 Home_MeasureBattery()，绘图在这里。坐标一个像素没动。 */
static void Home_DrawBattery(void)
{
    /* 数字右对齐：100 占 3 位、10~99 占 2 位、个位数占 1 位 */
    if(Battery_Capacity == 100)
    {
        OLED_ShowNum(85, 4, Battery_Capacity, 3, OLED_6X8);
    }
    else if(Battery_Capacity >= 10)
    {
        OLED_ShowNum(91, 4, Battery_Capacity, 2, OLED_6X8);
    }
    else
    {
        OLED_ShowNum(97, 4, Battery_Capacity, 1, OLED_6X8);
    }
    OLED_ShowChar(103, 4, '%', OLED_6X8);

    /* 电池图标：满电画整只；不满就把右边那几格清掉（看起来像电量条）*/
    OLED_ShowImage(110, 0, 16, 16, battery);
    if(Battery_Capacity != 100)
    {
        /* ★改：原来这里写的是 `else if(Battery_Capacity >= 0)`，
               但电量在采集时已经钳到 >=0，所以等价于 else，简化掉。 */
        OLED_ClearArea((112 + Battery_Capacity / 10), 5,
                       (10 - Battery_Capacity / 10), 6);
    }
}


/*函数：画一帧首页--------------------------------------------------------------------*/
static void Home_Draw(void)
{
    MyRTC_ReadTime();               /* 每次都读最新的时间（RTC 一直在走）*/

    OLED_Clear();

    Home_DrawBattery();

    /* ---- 第一行：日期 ---- */
    OLED_Printf(0, 0, OLED_6X8, "%d-%d-%d,", MyRTC_Time[0], MyRTC_Time[1], MyRTC_Time[2]);

    /* ---- 第一行后半：星期（英文画在上方，中文画在底部"星期"后面）---- */
    switch(MyRTC_Time[6])
    {
        case 0: OLED_Printf(60,0,OLED_6X8,"Sun."); OLED_ShowChinese(72,48,"日"); break;
        case 1: OLED_Printf(60,0,OLED_6X8,"Mon."); OLED_ShowChinese(72,48,"一"); break;
        case 2: OLED_Printf(60,0,OLED_6X8,"Tue."); OLED_ShowChinese(72,48,"二"); break;
        case 3: OLED_Printf(60,0,OLED_6X8,"Wed."); OLED_ShowChinese(72,48,"三"); break;
        case 4: OLED_Printf(60,0,OLED_6X8,"Thu."); OLED_ShowChinese(72,48,"四"); break;
        case 5: OLED_Printf(60,0,OLED_6X8,"Fri."); OLED_ShowChinese(72,48,"五"); break;
        case 6: OLED_Printf(60,0,OLED_6X8,"Sat."); OLED_ShowChinese(72,48,"六"); break;
        default: break;
    }

    /* ---- 大号时间 ---- */
    OLED_Printf(8, 18, OLED_14X28, "%02d:%02d:%02d",
                MyRTC_Time[3], MyRTC_Time[4], MyRTC_Time[5]);

    /* ---- 底部：菜单图标 / 星期 / 设置图标 ---- */
    OLED_ShowImage(3, 48, 16, 16, Menu_ico);
    OLED_ShowChinese(40, 48, "星期");
    OLED_ShowImage(109, 48, 16, 16, Setting_ico);

    /* ---- 分隔线 ---- */
    OLED_DrawLine(0, 17, 128, 17);
    OLED_DrawLine(0, 46, 128, 46);
    OLED_DrawLine(85, 0, 85, 16);
    OLED_DrawLine(24, 46, 24, 64);
    OLED_DrawLine(104, 46, 104, 64);

    /* ---- 左上：步数 ---- */
    OLED_ShowImage(0, 8, 8, 8, Step_ico_samll);
    OLED_Printf(8, 8, OLED_6X8, "%d", step_count);

    /* ---- 光标反色（★改：原来在最外面 switch 里画，收进这里一处）---- */
    if(home_cursor == HOME_ITEM_MENU)   OLED_ReverseArea(3, 48, 16, 16);
    else                                OLED_ReverseArea(109, 48, 16, 16);

    OLED_Update();
}


/* ############################################################################
 * #  第三层 · 动作层
 * ############################################################################ */

/*函数：量一次电池（采集 + 滤波 + 换算成百分比）----------------------------------------*/
/* 【说明】★改：三处
        ① 采样次数 3000 → 64
        ② 不再"每帧都量"，由页面任务每 1 秒喊一次
        ③ 只采集、不绘图（绘图挪到 UI 层） */
static void Home_MeasureBattery(void)
{
    uint8_t i;
    int     sum = 0;    /* 在这个函数里定义，每次进来都归零 */

    for(i = 0; i < HOME_BAT_SAMPLES; i++)
    {
        sum += AD_GetValue();
    }
    ADValue = (uint16_t)(sum / HOME_BAT_SAMPLES);   /* 均值滤波 */

    Battery_Capacity = (ADValue - 3296) * 100 / 799;    /* 乘 100 是直接转成百分比 */

    /* 边界保护（★改：原来只有下限，上下都钳住更稳）*/
    if(Battery_Capacity < 0)    Battery_Capacity = 0;
    if(Battery_Capacity > 100)  Battery_Capacity = 100;
}


/*函数：处理一个语义动作----------------------------------------------------------------*/
/* 【传入参数】PageAct_t act —— ACT_NONE / ACT_PREV / ACT_NEXT / ACT_OK
   【返回】无 */
static void Home_OnAction(PageAct_t act)
{
    if(act == ACT_PREV)         /* 上一项 */
    {
        home_cursor = (home_cursor == 0) ? (HOME_ITEM_COUNT - 1) : (home_cursor - 1);
    }
    else if(act == ACT_NEXT)    /* 下一项 */
    {
        home_cursor = (home_cursor + 1) % HOME_ITEM_COUNT;
    }
    else if(act == ACT_OK)      /* 确认 */
    {
        /* ★ 开机第一次按确认：只清标志，不跳转（防止按着开机键开机时一进来就跳走）*/
        if(first_open_flag == 1)
        {
            first_open_flag = 0;
            return;
        }

        /* 去对应的页面（熄屏政策写在 main.c 的 page_desc[] 里，这里不用管）*/
        if(home_cursor == HOME_ITEM_MENU)   Page_Goto(PAGE_MENU);
        else                                Page_Goto(PAGE_SETTING);
    }
}


/* ############################################################################
 * #  第四层 · 页面任务
 * ############################################################################ */

/*函数：首页任务----------------------------------------------------------------------*/
/* 【传入参数】
        void *argument —— FreeRTOS 建任务时传进来的参数（本页用不到，传的是 NULL）
   【返回】无（死循环）
   【注意】首页是【唯一允许自动熄屏】的页面（page_desc[PAGE_HOME].keep_on = 0）：
           熄屏后本任务被挂起，唤醒后继续跑 —— 那时 home_bat_last_ms 已经过期，
           所以下一帧会立刻重新量一次电池，正好。 */
void Home_Page(void *argument)
{
    Home_MeasureBattery();                  /* 进页面先量一次，别让用户先看到 0% */
    home_bat_last_ms = MyRTC_NowMs();

    while(1)
    {
        Home_OnAction(Page_ReadKey());      /* ① 读键 → 语义动作 → 处理 */

        /* ② ★改：电池每秒才量一次（原来每帧都量 3000 次 ADC）*/
        if(MyRTC_NowMs() - home_bat_last_ms >= HOME_BAT_PERIOD_MS)
        {
            home_bat_last_ms = MyRTC_NowMs();
            Home_MeasureBattery();
        }

        Home_Draw();                        /* ③ 画一帧 */

        vTaskDelay(pdMS_TO_TICKS(PAGE_PERIOD_MS));
    }
}

