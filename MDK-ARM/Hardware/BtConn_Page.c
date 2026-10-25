/* ============================================================================
 * 通用蓝牙连接页 —— 实现
 * ============================================================================
 * 【流程】
 *      进页面 → Blue_Request_Power_On()（按"平时断电"的约定先上电）
 *             ↓
 *      循环：画 UI（读 Blue_Get_State() 刷状态）
 *            按键：【连接】→ Blue_Request_Connect()
 *                  【返回】→ Blue_Request_Disconnect() + 回菜单
 *             ↓
 *      连上了（BT_CONNECTED）→ 自动跳到 btconn_next_page
 *
 * 【它只用蓝牙模块对外的接口，内部一概不碰】
 *      Blue_Request_Power_On() / Blue_Request_Connect() / Blue_Request_Disconnect()
 *      Blue_Get_State()
 *
 * 【它不知道的事】AT 指令、KEY 脚、波特率、重试几次、失败怎么回滚
 *                —— 那些全在 Bluetooth_module 里。
 * ============================================================================ */

#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "public.h"
#include "Bluetooth_module.h"   // 具体蓝牙连接依赖蓝牙模块库
#include "BtConn_Page.h" 
#include "OLED.h"               // 页面 UI 依赖 OLED 库
#include "Key.h"                // 页面按键轮询依赖 Key 库


/* ============ 参数 ============ */
#define BTCONN_PERIOD_MS   50       /* 页面刷新周期(ms) */

/* 按钮索引 */
#define BTN_CONN_CONNECT   0
#define BTN_CONN_BACK      1
#define BTN_CONN_COUNT     2


/* ============ 本页私有状态（只有本文件用） ============ */
static PAGE_NUM btconn_next_page = PAGE_NONE;             /* 连上之后去哪页（由 BtConn_Goto 设置）*/
static uint8_t  btconn_cursor    = BTN_CONN_CONNECT;      /* 当前选中的按钮 */


/* 外部依赖：给页面总管队列发切页请求（定义在 main.c）*/
extern void My_Send_Task_Queue(PAGE_NUM target_page);


/* ============================================================================
 * 入口函数
 * ============================================================================ */

/*函数：打开"通用蓝牙连接页"---------------------------------------------------------*/
/* 【说明】把"设目标页"和"切到连接页"打包成一个动作。
          分开写的话，漏了设目标就会跳到上一次的目标页。 */
void BtConn_Goto(PAGE_NUM next_page)
{
    btconn_next_page = next_page;               /* #1. 先记下去哪 */
    My_Send_Task_Queue(PAGE_BT_CONN);           /* #2. 再切到本页 */
}


/* ============================================================================
 * UI
 * ============================================================================ */

/*函数：画一帧界面------------------------------------------------------------------*/
/* 状态那一栏是【直接读】Blue_Get_State() 翻译过来的 ——
   不需要蓝牙模块"通知"我们，它自己变，我们下一轮读到的就是新的。 */
static void BtConn_Draw(void)
{
    OLED_Clear();

    /* ---- 第 1 行：标题（4 字 = 64 像素）---- */
    OLED_ShowChinese(0, 0, "蓝牙连接");

    /* ---- 第 2 行：状态（翻译 bt_state，居中放）----
       2 字 = 32 像素 ⇒ x=48 居中；4 字 = 64 像素 ⇒ x=32 居中 */
    switch(Blue_Get_State())
    {
        case BT_OFF:        OLED_ShowChinese(48, 24, "未上电");   break;
        case BT_IDLE:       OLED_ShowChinese(48, 24, "未连接");   break;
        case BT_CONNECTING: OLED_ShowChinese(48, 24, "连接中");   break;
        case BT_CONNECTED:  OLED_ShowChinese(48, 24, "已连接");   break;
        case BT_FAILED:     OLED_ShowChinese(32, 24, "连接失败"); break;
        default:            OLED_ShowChinese(48, 24, "未知");    break;
    }

    /* ---- 第 4 行：两个按钮 ----
       ★ y 从 54 改成 48：原来 54+16 = 70 > 64，字的下面 6 个像素被屏幕切掉 ✗
       ★ 反色框从 32×12 改成 32×16：原来 12 高盖不住 16 高的汉字 ✗ */
    OLED_ShowChinese(8,  48, "连接");
    OLED_ShowChinese(88, 48, "返回");

    /* 选中反色 */
    if(btconn_cursor == BTN_CONN_CONNECT)  OLED_ReverseArea(8,  48, 32, 16);
    else                                   OLED_ReverseArea(88, 48, 32, 16);

    OLED_Update();
}


/* ============================================================================
 * 页面任务
 * ============================================================================ */

/*函数：蓝牙连接页任务--------------------------------------------------------------*/
void BtConn_Page(void *argument)
{
    uint8_t key;

    /* 【进页面】按"平时断电"的约定：先给模块上电（异步，立刻返回）*/
    Blue_Request_Power_On();

    btconn_cursor = BTN_CONN_CONNECT;

    while(1)
    {
        BtConn_Draw();

        /* ---------- 连上了 → 自动跳到"调用方指定的下一页" ---------- */
        if(Blue_Get_State() == BT_CONNECTED)
        {
            My_Send_Task_Queue(btconn_next_page);   /* 页面总管随后会删掉本页 */
        }

        /* ---------- 按键 ---------- */
        key = Key_GetNum();

        if(key != 0 && pw.now_flag == NORMAL)
        {
            pw.time_count_ms = 0;    /* 有操作 → 亮屏计时清零 */
            pw.time_count_s  = 0;

            if(key == 1)             /* 上一项 */
            {
                btconn_cursor = (btconn_cursor == 0) ? (BTN_CONN_COUNT - 1) : (btconn_cursor - 1);
            }
            else if(key == 2)        /* 下一项 */
            {
                btconn_cursor = (btconn_cursor + 1) % BTN_CONN_COUNT;
            }
            else if(key == 3)        /* 确认 */
            {
                if(btconn_cursor == BTN_CONN_CONNECT)
                {
                    /* 请求连接。守卫在 Blue_Request_Connect() 里：
                       只有 IDLE / FAILED 时才会真的发出去。
                       连没连上不用在这里等 —— 上面那个 if 会观察到。 */
                    Blue_Request_Connect();
                }
                else  /* BTN_CONN_BACK */
                {
                    /* 返回：断开 + 断电（按"平时断电"的约定），然后回菜单 */
                    Blue_Request_Disconnect();
                    My_Send_Task_Queue(PAGE_MENU);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(BTCONN_PERIOD_MS));
    }
}
