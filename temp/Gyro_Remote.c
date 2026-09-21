/* ============================================================================
 * 陀螺仪蓝牙遥控 —— 业务实现（独立草稿）
 * ============================================================================
 * 【这份文件是什么】
 *   陀螺仪遥控业务的完整实现，独立成一个文件，方便你自己往 Menu.c 里搬。
 *   结构：两个页面 + 三个任务。
 *
 * ┌──────────────────────────────────────────────────────────────────────┐
 * │  页面①  蓝牙连接页（通用）  BtConn_Page                              │
 * │            显示蓝牙状态 + 【连接】【返回】两个按钮                    │
 * │            连上之后 → 自动跳到 遥控页                                │
 * ├──────────────────────────────────────────────────────────────────────┤
 * │  页面②  遥控页              GyroRemote_Page                          │
 * │            显示"方向 + 速度"（实时预览）                              │
 * │            【开始遥控】才开始发蓝牙；【关闭遥控】直接断开             │
 * │            它自己开两个后台任务：姿态解算 + 蓝牙发送                  │
 * └──────────────────────────────────────────────────────────────────────┘
 *
 * 【接入清单】搬到工程里时，别处要改这些（本文件只负责业务本身）
 *
 *   1) public.h 的 PAGE_NUM 里加一项：
 *        PAGE_BT_CONN,          ← 蓝牙连接页（通用；放在 PAGE_BLUEREMOTE 附近就行）
 *      并把原来的 PAGE_BLUEREMOTE 当作"遥控页"用（不用改名，省事）
 *
 *   2) main.c 的 page_desc[] 里加一行：
 *        [PAGE_BT_CONN] = { BtConn_Page, "Task_BtConn", 128*2,
 *                           osPriorityNormal+1, PAGE_OVERWRITE },
 *
 *   3) Menu.c 里"陀螺仪遥控"那个菜单项，目标从 PAGE_BLUEREMOTE 改成 PAGE_BT_CONN
 *      （先进连接页，连上了自动跳到遥控页）
 *
 *   4) main.c 的 Page_OnPreempt / Page_OnResume 里各加两行：
 *        case PAGE_BLUEREMOTE : GyroRemote_OnPreempt(); break;
 *        case PAGE_BLUEREMOTE : GyroRemote_OnResume();  break;
 *
 *   5) 旧代码要删的：
 *        · Menu.c 里的 gyro_remote_page() / gyro_remote_UI() / MPU6050_Calculate_Task()
 *          / help_clean_value() / pos 及其相关的 ax..gz / Pitch / Roll / Yaw 全局变量
 *        · Menu.h 里对应的声明
 *      （注意：这些名字本文件里【没有复用】，所以删的时候不会撞车）
 *
 * 【本文件依赖的、工程里已有的东西】
 *   · Blue_Remote.h   —— Blue_Get_State() / Blue_Send() / Blue_Request_*()
 *   · MPU6050.h       —— MPU6050_GetData()
 *   · OLED.h          —— OLED_* 绘图
 *   · Key.h           —— Key_GetNum() / KeyNum
 *   · public.h        —— pw / PAGE_NUM / BtState_t(来自Blue_Remote.h)
 * ============================================================================ */

#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "public.h"
#include "Blue_Remote.h"    // 蓝牙模块库
#include "MPU6050.h"    // MPU6050 库
#include "OLED.h"   // 页面 UI 依赖 OLED 库
#include "Key.h"    // 按键轮询
#include "MyDelay.h"

#include <stdio.h>
#include <string.h>
#include <math.h>


/* ============================================================================
 * 一、可调参数（先按默认值跑，实测后再调）
 * ============================================================================ */

/* ---- 角度 → 速度 的映射参数 ---- */
#define GYRO_DEAD_ZONE_DEG   5.0f    /* 死区：|角度| ≤ 5° → 速度 0（防手抖） */
#define GYRO_FULL_DEG        30.0f   /* 满速角：倾斜到 30° → 速度 100 */

/* ---- 方向的正负定义（如果实测发现方向反了，把对应的 1 改成 -1）---- */
#define GYRO_FB_SIGN         1       /* +1: 前倾=前进   -1: 前倾=后退 */
#define GYRO_LR_SIGN         1       /* +1: 右倾=右转   -1: 右倾=左转 */

/* ---- 姿态解算 ---- */
#define GYRO_CALC_PERIOD_MS  10      /* 解算周期(ms) */
#define GYRO_DELTA_T         0.01f   /* 互补滤波的采样周期(s)，要等于上面那个周期 */

/* ---- 蓝牙发送 ---- */
#define GYRO_SEND_PERIOD_MS  50      /* 发送周期(ms) = 20Hz */
#define GYRO_SEND_BUF_LEN    32      /* 组帧缓冲 */

/* ---- 任务栈 ---- */
#define GYRO_CALC_STACK      128*4
#define GYRO_SEND_STACK      128*3


/* ============================================================================
 * 二、对外共享的数据（"发布的状态"）
 * ============================================================================ */

/* 遥控指令：两个有符号数
     · 符号 = 方向      fb: + 前进 / - 后退      lr: + 右转 / - 左转
     · 绝对值 = 速度    范围 0 ~ 100
   写者只有一个：姿态解算任务。
   读者有两个：页面任务（显示）+ 发送任务（发蓝牙）——他们只读。 */
typedef struct {
    int8_t fb;      /* 前后 */
    int8_t lr;      /* 左右 */
} RemoteCmd_t;

static volatile RemoteCmd_t g_remote_cmd = {0, 0};

/* 遥控开关：1 = 遥控中（要发数据）  0 = 未开始（只预览，不发）
   写者：页面任务（按键） / 姿态解算任务（熄屏时强制清零）
   读者：发送任务 */
static volatile uint8_t g_remote_sending = 0;


/* ============================================================================
 * 三、本页开的两个后台任务（句柄必须放文件级 static —— 让位钩子要用）
 * ============================================================================ */

static TaskHandle_t GyroRemote_Calc_Handle = NULL;   /* 姿态解算任务 */
static TaskHandle_t GyroRemote_Send_Handle = NULL;   /* 蓝牙发送任务 */


/*函数：给车机发一帧"速度归零"-----------------------------------------------------*/
/* 【为什么必须有这个】
     车机的行为是"收到速度 → 把速度调到那里 → 然后【保持】" ——
     它【不会】因为收不到新数据而自己停！
     所以任何"停止遥控"的路径，都必须显式补一帧归零，
     否则车机会带着最后一次收到的速度一直跑下去。
   ⚠️ 这个帧格式要跟 GyroRemote_Send_Task 里的保持一致（改就两处一起改）。 */
static void GyroRemote_Send_Zero(void)
{
    uint8_t buf[GYRO_SEND_BUF_LEN];
    uint8_t i;
    int len = sprintf((char*)buf, "[c,0,0]");

    /* 最多试 5 次：失败通常是"上一帧还在发（DMA忙）"，等一会儿就不忙了 */
    for(i = 0; i < 5; i++)
    {
        if(Blue_Send(buf, (uint8_t)len) != 0)  break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    /* 再等它真的从 DMA 搬出去（8字节@9600波特约9ms，给30ms富余）。
       不等的话，紧接着的"断开+断电"会把还没发完的归零帧打断，
       等于归零没发出去。 */
    vTaskDelay(pdMS_TO_TICKS(30));
}


/*函数：停止遥控（先把车机速度归零，再清"遥控中"标志）-------------------------------*/
/* 【所有"停止发送"的地方都必须走这里】
   自己写一句 g_remote_sending = 0 是【不够的】—— 那样车机会保持最后的速度继续跑。 */
static void GyroRemote_Stop_Sending(void)
{
    if(!g_remote_sending)  return;      /* 本来就没在发，不用管 */

    /* ① 先清标志：发送任务从此不会再发新帧 */
    g_remote_sending = 0;

    /* ② 等一个发送周期，确保发送任务真的"安静"了。
          不然可能撞上这个竞态：
             发送任务：读到标志==1，正在组帧……
             主调：    清标志 → 发归零
             发送任务：Blue_Send(旧速度)   ← 归零被覆盖了 ❌ */
    vTaskDelay(pdMS_TO_TICKS(GYRO_SEND_PERIOD_MS + 20));

    /* ③ 补一帧归零 —— 现在它一定是最后一帧 */
    GyroRemote_Send_Zero();
}


/* ============================================================================
 * 四、姿态解算任务
 * ============================================================================ */

/*函数：把角度映射成 -100 ~ +100 的速度值--------------------------------------------*/
/* 【规则】
     ① 死区：|角度| ≤ GYRO_DEAD_ZONE_DEG  → 0（防手抖）
     ② 线性：从死区到满速角，线性映射到 0 ~ 100
     ③ 限幅：超过满速角 → 100
   符号：跟着角度的正负走。
   返回：-100 ~ +100 */
static int8_t Gyro_Angle_To_Speed(float angle)
{
    float mag;

    /* ① 死区 */
    if(angle > -GYRO_DEAD_ZONE_DEG && angle < GYRO_DEAD_ZONE_DEG)
    {
        return 0;
    }

    /* 取绝对值 */
    mag = (angle > 0.0f) ? angle : -angle;

    /* ②③ 线性映射 + 限幅 */
    if(mag >= GYRO_FULL_DEG)
    {
        mag = 100.0f;
    }
    else
    {
        mag = (mag - GYRO_DEAD_ZONE_DEG)
            / (GYRO_FULL_DEG - GYRO_DEAD_ZONE_DEG) * 100.0f;
    }

    /* 符号跟着角度的正负走 */
    return (int8_t)((angle > 0.0f) ? mag : -mag);
}
/*----------------------------------------------------------------把角度映射成速度值*/


/*函数：姿态解算任务——读 MPU6050，算 Pitch/Roll，映射成"方向+速度"---------------*/
/* 说明：本任务的唯一输出就是 g_remote_cmd（两个数）。
        它【不知道】UI 长什么样，也【不碰】蓝牙。 */
static void GyroRemote_Calc_Task(void *argument)
{
    /* MPU6050 原始数据 + 姿态角（本任务私有，不用全局）*/
    int16_t ax, ay, az;
    int16_t gx, gy, gz;

    float pitch = 0.0f;   /* 俯仰角（前后） */
    float roll  = 0.0f;   /* 翻滚角（左右） */
    float pitch_g, roll_g;   /* 陀螺仪解算出来的 */
    float pitch_a, roll_a;   /* 加速度计解算出来的 */

    const float a = 0.9f;    /* 互补滤波系数：越大越信陀螺仪 */
    const float rad2deg = 57.29578f;   /* 180/π */

    for(;;)
    {
        /* 只在【亮屏态】才解算：
           熄屏了用户看不见界面，继续解算纯属浪费（还抢 MPU6050 的 I2C）*/
        if(pw.now_flag == NORMAL)
        {
            MPU6050_GetData(&ax, &ay, &az, &gx, &gy, &gz);

            /* --- 陀螺仪积分（短期准，长期会漂）--- */
            roll_g  = roll  + (float)gx * GYRO_DELTA_T;
            pitch_g = pitch + (float)gy * GYRO_DELTA_T;

            /* --- 加速度计解算（长期准，短期抖）--- */
            pitch_a = atan2f((float)(-ax), (float)az) * rad2deg;
            roll_a  = atan2f((float)( ay), (float)az) * rad2deg;

            /* --- 互补滤波：融合两者 --- */
            roll  = a * roll_g  + (1.0f - a) * roll_a;
            pitch = a * pitch_g + (1.0f - a) * pitch_a;

            /* --- 角度 → 方向 + 速度 --- */
            g_remote_cmd.fb = Gyro_Angle_To_Speed(pitch * GYRO_FB_SIGN);
            g_remote_cmd.lr = Gyro_Angle_To_Speed(roll  * GYRO_LR_SIGN);
        }
        else
        {
            /* --- 熄屏了 → 不该继续遥控 ---
               必须调 Stop_Sending()（它会先给车机补一帧归零），
               而不是直接写 g_remote_sending = 0 —— 那样车机会保持最后的速度一直跑！ */
            GyroRemote_Stop_Sending();
        }

        vTaskDelay(pdMS_TO_TICKS(GYRO_CALC_PERIOD_MS));
    }
}
/*------------------------------------------------姿态解算任务*/


/* ============================================================================
 * 五、蓝牙发送任务
 * ============================================================================ */

/*函数：蓝牙发送任务——组帧 + 定频发送"方向+速度"---------------------------------*/
/* 说明：
     · 【格式】留给本模块决定，蓝牙模块只管发字节。
       当前用 "[c,<fb>,<lr>]" 例如 "[c,60,-30]"。
       ⚠️ 这是车机要解析的，要和车机约定！改的话只改这个函数。
     · 只在 g_remote_sending == 1（遥控中）时才发。 */
static void GyroRemote_Send_Task(void *argument)
{
    uint8_t buf[GYRO_SEND_BUF_LEN];
    int len;

    for(;;)
    {
        if(g_remote_sending)
        {
            len = sprintf((char*)buf, "[c,%d,%d]", g_remote_cmd.fb, g_remote_cmd.lr);

            /* 非阻塞：忙就丢这一帧（坐标是实时状态，下一帧 50ms 后就来了）*/
            Blue_Send(buf, (uint8_t)len);
        }

        vTaskDelay(pdMS_TO_TICKS(GYRO_SEND_PERIOD_MS));
    }
}
/*------------------------------------------------蓝牙发送任务*/


/* ============================================================================
 * 六、页面①：蓝牙连接页（通用）
 * ============================================================================
 * 【为什么说它通用】它只做"上电 → 连接 → 显示状态 → 连上就走"，
 *   唯一和具体业务绑定的就是"连上之后跳到哪" —— 现在硬编码成遥控页，
 *   以后别的模块要复用，把这一处参数化（或复制一份改目标页）即可。
 * ============================================================================ */

/* 蓝牙连接页：按钮索引 */
#define BTN_CONN_CONNECT   0
#define BTN_CONN_BACK      1
#define BTN_CONN_COUNT     2

static uint8_t btconn_cursor = BTN_CONN_CONNECT;   /* 当前选中的按钮 */

/*函数：蓝牙连接页的 UI 绘制-------------------------------------------------------*/
static void BtConn_Draw(void)
{
    OLED_Clear();

    /* 标题 */
    OLED_ShowChinese(0, 0, "蓝牙连接");

    /* 状态（直接读 bt_state 翻译过来）*/
    switch(Blue_Get_State())
    {
        case BT_OFF:        OLED_ShowChinese(32, 24, "未上电");  break;
        case BT_IDLE:       OLED_ShowChinese(32, 24, "未连接");  break;
        case BT_CONNECTING: OLED_ShowChinese(32, 24, "连接中");  break;
        case BT_CONNECTED:  OLED_ShowChinese(32, 24, "已连接");  break;
        case BT_FAILED:     OLED_ShowChinese(32, 24, "连接失败"); break;
        default:            OLED_ShowChinese(32, 24, "未知");   break;
    }

    /* 两个按钮 */
    OLED_ShowChinese(8,  54, "连接");
    OLED_ShowChinese(88, 54, "返回");

    /* 选中反色 */
    if(btconn_cursor == BTN_CONN_CONNECT)  OLED_ReverseArea(8,  54, 32, 12);
    else                                   OLED_ReverseArea(88, 54, 32, 12);

    OLED_Update();
}
/*------------------------------------------------蓝牙连接页的 UI 绘制*/


/*函数：蓝牙连接页任务-------------------------------------------------------------*/
void BtConn_Page(void *argument)
{
    /* 【进页面】按"平时断电"的约定：先给模块上电 */
    Blue_Request_Power_On();

    btconn_cursor = BTN_CONN_CONNECT;

    while(1)
    {
        BtConn_Draw();

        /* ---------- 连接成功 → 自动跳到遥控页 ---------- */
        if(Blue_Get_State() == BT_CONNECTED)
        {
            My_Send_Task_Queue(PAGE_BLUEREMOTE);   /* 页面总管会删掉本页 */
        }

        /* ---------- 按键 ---------- */
        KeyNum = Key_GetNum();

        if(KeyNum != 0 && pw.now_flag == NORMAL)
        {
            pw.time_count_ms = 0;    /* 亮屏计时清零（有操作了）*/
            pw.time_count_s  = 0;

            if(KeyNum == 1)            /* 上一项 */
            {
                btconn_cursor = (btconn_cursor == 0) ? (BTN_CONN_COUNT - 1) : (btconn_cursor - 1);
            }
            else if(KeyNum == 2)       /* 下一项 */
            {
                btconn_cursor = (btconn_cursor + 1) % BTN_CONN_COUNT;
            }
            else if(KeyNum == 3)       /* 确认 */
            {
                if(btconn_cursor == BTN_CONN_CONNECT)
                {
                    /* 请求连接。守卫在 Blue_Request_Connect() 里：
                       只有 IDLE / FAILED 时才会真的发出去 */
                    Blue_Request_Connect();
                }
                else /* BTN_CONN_BACK */
                {
                    Blue_Request_Disconnect();          /* 断开 + 断电 */
                    My_Send_Task_Queue(PAGE_MENU);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
/*------------------------------------------------蓝牙连接页任务*/


/* ============================================================================
 * 七、页面②：遥控页
 * ============================================================================ */

#define BTN_REMOTE_START   0
#define BTN_REMOTE_CLOSE   1
#define BTN_REMOTE_COUNT   2

#define BAR_X          64       /* 速度条起始 x */
#define BAR_Y_FB       26       /* 前后速度条 y */
#define BAR_Y_LR       46       /* 左右速度条 y */
#define BAR_MAX_W      60       /* 速度条最大宽度 */

static uint8_t gyro_cursor = BTN_REMOTE_START;

/*函数：遥控页的 UI 绘制-----------------------------------------------------------*/
static void GyroRemote_Draw(void)
{
    int8_t  fb = g_remote_cmd.fb;
    int8_t  lr = g_remote_cmd.lr;
    uint8_t fb_mag = (fb >= 0) ? (uint8_t)fb : (uint8_t)(-fb);   /* 速度=绝对值 */
    uint8_t lr_mag = (lr >= 0) ? (uint8_t)lr : (uint8_t)(-lr);
    uint8_t w;

    OLED_Clear();

    /* 标题（右边标出"遥控中"）*/
    OLED_ShowChinese(0, 0, "陀螺仪遥控");
    if(g_remote_sending)  OLED_ShowChinese(88, 0, "遥控中");

    /* ---------- 第一行：前后方向 ---------- */
    if(fb > 0)       OLED_ShowChinese(0, 22, "前进");
    else if(fb < 0)  OLED_ShowChinese(0, 22, "后退");
    else             OLED_ShowChinese(0, 22, "停");

    /* 速度数字 */
    OLED_Printf(0, 38, OLED_6X8, "%3d%%", fb_mag);

    /* 速度条 */
    w = (uint8_t)((uint16_t)BAR_MAX_W * fb_mag / 100);
    if(w > 0)  OLED_ReverseArea(BAR_X, BAR_Y_FB, w, 8);

    /* ---------- 第二行：左右方向 ---------- */
    if(lr > 0)       OLED_ShowChinese(0, 42, "右转");
    else if(lr < 0)  OLED_ShowChinese(0, 42, "左转");
    else             OLED_ShowChinese(0, 42, "直行");

    OLED_Printf(0, 58, OLED_6X8, "%3d%%", lr_mag);

    w = (uint8_t)((uint16_t)BAR_MAX_W * lr_mag / 100);
    if(w > 0)  OLED_ReverseArea(BAR_X, BAR_Y_LR, w, 8);

    /* ---------- 底部按钮 ---------- */
    if(g_remote_sending)  OLED_ShowChinese(8,  54, "停止");   /* 遥控中：按钮变"停止" */
    else                  OLED_ShowChinese(8,  54, "开始");
    OLED_ShowChinese(88, 54, "关闭");

    if(gyro_cursor == BTN_REMOTE_START)  OLED_ReverseArea(8,  54, 32, 12);
    else                                 OLED_ReverseArea(88, 54, 32, 12);

    OLED_Update();
}
/*------------------------------------------------遥控页的 UI 绘制*/


/*函数：遥控页：停掉遥控 + 清理两个后台任务-----------------------------------------*/
/* 【为什么必须有这个】页面任务被页面总管 vTaskDelete 时，它自己开的子任务
   【不会】被自动删掉 —— 会变成"僵尸任务"一直跑。
   所以正常退出时，页面必须自己先清理干净。 */
static void GyroRemote_Stop_Sub_Tasks(void)
{
    /* ① 先把车机停下（补一帧归零）。
          合并在这里面，是为了让"清理"这个动作自带"安全停车" ——
          调用方不会忘记发归零。 */
    GyroRemote_Stop_Sending();

    /* ② 再删掉本页开的后台任务 */
    if(GyroRemote_Calc_Handle != NULL)
    {
        vTaskDelete(GyroRemote_Calc_Handle);
        GyroRemote_Calc_Handle = NULL;
    }
    if(GyroRemote_Send_Handle != NULL)
    {
        vTaskDelete(GyroRemote_Send_Handle);
        GyroRemote_Send_Handle = NULL;
    }
}
/*------------------------------------------------停掉两个后台任务*/


/*函数：遥控页任务-----------------------------------------------------------------*/
void GyroRemote_Page(void *argument)
{
    /* 【进页面】开两个后台任务 */
    xTaskCreate(GyroRemote_Calc_Task, "Gyro_Calc", GYRO_CALC_STACK, NULL,
                (osPriority_t)osPriorityNormal + 1, &GyroRemote_Calc_Handle);
    xTaskCreate(GyroRemote_Send_Task, "Gyro_Send", GYRO_SEND_STACK, NULL,
                (osPriority_t)osPriorityNormal + 1, &GyroRemote_Send_Handle);

    gyro_cursor      = BTN_REMOTE_START;
    g_remote_sending = 0;                 /* 进页面先"预览"状态，不发数据 */
    g_remote_cmd.fb  = 0;
    g_remote_cmd.lr  = 0;

    while(1)
    {
        GyroRemote_Draw();

        /* ---------- 按键 ---------- */
        KeyNum = Key_GetNum();

        if(KeyNum != 0 && pw.now_flag == NORMAL)
        {
            pw.time_count_ms = 0;
            pw.time_count_s  = 0;

            /* ★ 遥控中：按【任意键】= 停止发送（回到"开始"状态，但保持连接）
               理由：遥控中手在倾斜控制车，按键很别扭；
                    而如果按键完全不响应，用户就退不出来了。 */
            if(g_remote_sending)
            {
                GyroRemote_Stop_Sending();      /* ← 会先给车机补一帧归零，再清标志 */
                gyro_cursor = BTN_REMOTE_START;
            }
            else
            {
                if(KeyNum == 1)            /* 上一项 */
                {
                    gyro_cursor = (gyro_cursor == 0) ? (BTN_REMOTE_COUNT - 1) : (gyro_cursor - 1);
                }
                else if(KeyNum == 2)       /* 下一项 */
                {
                    gyro_cursor = (gyro_cursor + 1) % BTN_REMOTE_COUNT;
                }
                else if(KeyNum == 3)       /* 确认 */
                {
                    if(gyro_cursor == BTN_REMOTE_START)
                    {
                        g_remote_sending = 1;          /* 开始遥控：发送任务从此开始发 */
                    }
                    else /* BTN_REMOTE_CLOSE */
                    {
                        /* 关闭遥控，顺序很重要：
                           ① 先让车机停下（归零帧）并清理本页子任务
                              —— Stop_Sub_Tasks 内部会先调 Stop_Sending，
                                 而 Stop_Sending 会"等归零帧真的发出去"才返回
                           ② 再断开 + 断电（这时归零已经发完了，不会被打断）
                           ③ 最后请求切页 */
                        GyroRemote_Stop_Sub_Tasks();     /* ① 归零 + 等它发完 + 清理子任务 */
                        Blue_Request_Disconnect();       /* ② 断开蓝牙 + 蓝牙模块断电 */
                        My_Send_Task_Queue(PAGE_MENU);   /* ③ 回菜单 */
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
/*------------------------------------------------遥控页任务*/


/* ============================================================================
 * 八、让位 / 归位钩子
 * ============================================================================
 * 【为什么需要】遥控页被别的页面顶替（闹钟响）时，页面总管只会挂起
 *   【页面任务本身】，它自己开的两个后台任务不受影响 —— 会继续跑，
 *   也就是"闹钟响了车还在被遥控" ❌
 *
 *   所以页面必须在被顶替前，把自己开的后台任务挂起。
 *
 * 【★ 而且必须【先】给车机发一帧归零，再挂起】
 *   因为车机是"保持速度"的 —— 它不会因为收不到新数据就自己停。
 *   直接挂起发送任务的话，车机会带着最后一帧的速度一直跑下去。
 * ============================================================================ */

/*函数：遥控页让位——被别的页面顶替前调用-------------------------------------------*/
void GyroRemote_OnPreempt(void)
{
    /* ★ 先让车机停下（补一帧归零，并等它发出去）*/
    GyroRemote_Stop_Sending();

    /* 再把本页开的两个后台任务挂起 */
    if(GyroRemote_Calc_Handle != NULL)  vTaskSuspend(GyroRemote_Calc_Handle);
    if(GyroRemote_Send_Handle != NULL)  vTaskSuspend(GyroRemote_Send_Handle);
    /* 蓝牙连接【保持】—— 让位时间通常很短，断了要重连 5 秒，不划算 */
}

/*函数：遥控页归位——被顶替结束后调用-----------------------------------------------*/
void GyroRemote_OnResume(void)
{
    if(GyroRemote_Calc_Handle != NULL)  vTaskResume(GyroRemote_Calc_Handle);
    if(GyroRemote_Send_Handle != NULL)  vTaskResume(GyroRemote_Send_Handle);
}


/* ============================================================================
 * 九、说明：为什么本文件不碰"蓝牙什么时候上电/断电"的细节
 * ============================================================================
 *  页面只做两件事：
 *    进页面  → Blue_Request_Power_On()
 *    离开页面 → Blue_Request_Disconnect()
 *
 *  剩下的（什么时候真的拉电源脚、失败怎么重试回滚）全是蓝牙总管的事，
 *  本文件【不知道也不关心】—— 这就是解耦。
 * ============================================================================ */
