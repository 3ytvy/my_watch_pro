/* ============================================================================
 * 陀螺仪蓝牙遥控 —— 业务实现（独立草稿）
 * ============================================================================
 * 【本文件是什么】遥控页（唯一的一页）
 *   （"蓝牙连接页"已经分出去独立成 BtConn_Page.c 了，所以本文件现在只管遥控这一件事。）
 *
 * ┌──────────────────────────────────────────────────────────────────────┐
 * │  GyroRemote_Page   遥控页（覆盖型页面）                              │
 * │      显示"方向 + 速度"（实时预览，进页面先不发数据）                  │
 * │      【开始遥控】才开始发蓝牙；【关闭遥控】归零 → 断开 → 回菜单      │
 * │      它自己开两个后台任务：姿态解算 + 蓝牙发送                        │
 * └──────────────────────────────────────────────────────────────────────┘
 *
 * 【谁管什么（这一层的关系）】
 *   本文件            遥控业务：读姿态 → 映射成速度 → 组帧 → 按开关发
 *   BtConn_Page.c     通用蓝牙连接页：谁要连蓝牙都用它（连上自动跳下一站）
 *   Bluetooth_module  蓝牙驱动 + 事务（AT 指令、断电、重试、状态）
 *                     本文件只用它对外三个口：Blue_Get_State / Blue_Send / Blue_Request_*
 *   Page_Common       按键翻译 + 切页（本页不再自己碰按键编号、亮屏计时、熄屏政策）
 *
 * 【本文件的按键只有一句 Page_ReadKey()】
 *   · 遥控中：按任意键 = 停止发送（回到"开始"状态，但连接保持）
 *   · 空闲时：上/下挪光标，确认执行
 *   换输入模型（连按/长按/双击）只动那一处。
 *
 * 【依赖】
 *   Bluetooth_module.h —— Blue_Get_State() / Blue_Send() / Blue_Request_*()
 *   MPU6050.h          —— MPU6050_GetData()（★改：现在会返回 MPU6050_OK / MPU6050_ERR）
 *   MyRTC.h            —— MyRTC_NowMs()（★新加：量 dt 用）
 *   OLED.h             —— OLED_* 绘图
 *   Page_Common.h      —— Page_ReadKey() / Page_Goto()
 *   public.h           —— pw / PAGE_NUM
 * ============================================================================ */

#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "public.h"
#include "Bluetooth_module.h"
#include "MPU6050.h"
/* ★改（2026-09-28）：MyI2C.h 不再需要 —— 总线复位（MyI2C_BusRecover）已经收进
        MPU6050 模块内部：读失败时它自己会救一次总线再重读，页面这边一概不用管。
   ★新加：MyRTC.h —— 下面算 dt 要量真实时间（MyRTC_NowMs()），原来漏了这个 include */
#include "MyRTC.h"
#include "OLED.h"

/* ★改：Key.h 不再需要 —— 按键已经交给 Page_ReadKey()，
        本文件不再直接碰 Key_GetNum() / KeyNum 了。
   ★改：MyDelay.h 也不再需要 —— 本文件从头到尾只用 vTaskDelay，没调过 MyDelay_*。 */

#include <stdio.h>
#include <string.h>
#include <math.h>

#include "Page_Common.h"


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
#define GYRO_DELTA_T         0.01f   /* 互补滤波采样周期的【兜底值】(s)：正常情况下用
                                        MyRTC_NowMs() 量出来的真实 dt，只在第一拍 /
                                        被顶替很久（>100ms）之后才退回这个值 */
#define GYRO_LSB_PER_DPS     16.4f   /* ★新加：角速度"LSB → °/s"的换算系数。
                                        GYRO_CONFIG=0x18 → ±2000°/s 档 → 16.4 LSB/(°/s)。
                                        以前直接拿 LSB 当 °/s 用 = 把角速度放大了 16.4 倍 */

/* ---- 蓝牙发送 ---- */
#define GYRO_SEND_PERIOD_MS  50      /* 发送周期(ms) = 20Hz */
#define GYRO_SEND_BUF_LEN    32      /* 组帧缓冲 */

/* ---- 任务栈 ---- */
/* ★★改（2026-09-27 第二版）：解算任务的栈【收回来】128*2 → 128*3
   ————————————————————————————————————————————————————————————————
   【为什么收回来】这一版给 MPU6050 的"整段访问"加了【互斥锁】✓，
   而解算任务每拍都要走 `MPU_Lock()` → `xSemaphoreTake()` → `xQueueSemaphoreTake()`
   —— 这条调用链【本身就不浅】✗，再加上它原有的"读 MPU + 互补滤波 + 浮点运算" ✓，
   1024 字节很可能不够 ✗ → 一旦栈溢出就会【踩坏内核】（比如把临界区嵌套计数踩乱 ✗
   → 中断永远开不回来 → 表现就是 `HAL_Delay` 死等、整个系统像死机 ✗✗）
   ⇒ 所以还回 1536 ✓（栈溢出虽然有钩子兜底 ✓，但"够用"比"兜底"好 ✓）

   【够不够放】实测：常驻建完剩 4024B ✓，
       遥控页三个任务 = 页面 1120 + 解算 1632 + 发送 1120 = 3872B ✓ 刚好放得下 ✓
       ⚠️ 富余只有 ~150B，偏紧 ✗ —— 所以遥控页如果又报 `g_malloc_fail_cnt > 0` ✗，
          我们就从别处再腾（比如恐龙/音乐那两个 128*3 → 128*2 ✓）
   【发送任务保持 128*2】它只做 `sprintf` + `Blue_Send` ✓，栈很浅 ✓ */
#define GYRO_CALC_STACK      128*3
#define GYRO_SEND_STACK      128*2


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

/* ★★★临时诊断（定位"帧里全是 [c,100,-100]"用，看完就删）
   把解算任务从 MPU6050 读到的【原始值】抄出来，显示在遥控页顶上。
   怎么判读：
     · 全是 0 或 -1 或 0xFFFF 之类 → **根本没读到 MPU**（I2C/接线/供电那条线）✗
     · 是正常的加速度值（静止时 az≈+16000、ax/ay 接近 0；1g=16384）✓
       → 那"读到"没问题，问题在【算法/缩放】✗（比如陀螺仪原始值没除 16.4）
     · 静止时 ax/az 就在乱跳 → 数据不稳（供电/接触/量程）✗ */
volatile int16_t dbg_ax = 0, dbg_az = 0, dbg_gx = 0;

/* ★新加（2026-09-28）：遥控页的两个子任务"有没有建起来"
   —— xTaskCreate 失败时是【静默】的（只调一下 malloc 失败钩子），句柄保持 NULL，
      而页面照样画、照样响应按键，从界面上完全看不出来。
   bit0 = 解算任务没建起来    bit1 = 发送任务没建起来    0 = 都建起来了 ✓
   （实测吃过这个亏：发送任务建不起来 → "按开始没反应，只有按停止才补发一帧"）*/
volatile uint8_t g_gyro_task_fail = 0;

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

    /* ★新加：用来量"真实 dt"的两个量（用途见下面循环里的说明） */
    uint32_t now_ms;                 /* 本拍的 RTC 时间戳 */
    uint32_t last_ms = 0;            /* 上一拍的 RTC 时间戳 */
    float    dt;                     /* 两拍之间的真实间隔(s) */

    for(;;)
    {
        /* 只在【亮屏态】才解算：
           熄屏了用户看不见界面，继续解算纯属浪费（还抢 MPU6050 的 I2C）*/
        if(pw.now_flag == NORMAL)
        {
            /* ★改：dt 改成【量出来的】，不再用固定 0.01 ——
               vTaskDelay(10ms) 只是"干完活再睡 10ms"，所以真实周期
               = 读一次的时间 + 10ms（突发读之前约 20ms、之后约 6ms），
               再加上互斥锁会让周期抖动。写死 0.01 就等于把角速度乘错一个系数。 */
            now_ms  = MyRTC_NowMs();
            dt      = (float)(now_ms - last_ms) * 0.001f;
            last_ms = now_ms;
            if(dt <= 0.0f || dt > 0.1f)     /* 第一拍 / 被顶替很久(>100ms) → 用兜底值 */
            {
                dt = GYRO_DELTA_T;
            }

            /* ★改：读失败就【整拍跳过】—— 不喂滤波器、不更新速度。
               坏数据(0xFFFF/0x0000)进了积分器会被"攒"起来，越积越偏。 */
            if(MPU6050_GetData(&ax, &ay, &az, &gx, &gy, &gz) != MPU6050_OK)
            {
                vTaskDelay(pdMS_TO_TICKS(GYRO_CALC_PERIOD_MS));
                continue;
            }

            /* ★临时诊断（看完删）：把原始值抄出来给屏幕看 */
            dbg_ax = ax;
            dbg_az = az;
            dbg_gx = gx;

            /* --- 陀螺仪积分（短期准，长期会漂）--- */
            /* ★★改：角速度要【除以量程系数】才是 °/s！
               GYRO_CONFIG = 0x18 → ±2000°/s 档 → 16.4 LSB/(°/s)。
               原来直接拿 LSB 当 °/s 用，等于把角速度放大了 16.4 倍 ——
               静止时一点零偏（约 20°/s）经过 0.9 权重那个积分项，
               稳态就能把角度顶到满速角 30°，于是输出恒定饱和成 [c,100,-100]。 */
            roll_g  = roll  + ((float)gx / GYRO_LSB_PER_DPS) * dt;
            pitch_g = pitch + ((float)gy / GYRO_LSB_PER_DPS) * dt;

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
 * 六、遥控页（本文件唯一的页面）
 * ============================================================================ */

#define BTN_REMOTE_START   0
#define BTN_REMOTE_CLOSE   1
#define BTN_REMOTE_COUNT   2

#define BAR_X          68       /* 速度条起始 x（向右挪一点，给左边的汉字让位）*/
#define BAR_MAX_W      56       /* 速度条最大宽度（68+56 = 124 ≤ 128 ✓）*/

/* ---- 四行布局 ----
   ★ 屏幕 128×64、汉字 16×16 ⇒ 只有【4 行】可用，行距必须是 16。
     原来那版把按钮放在 y=54：54+16 = 70 > 64 ⇒ 字的下面 6 个像素被切掉，
     看起来就是"字被挡掉一半" ✗。现在按钮行放 y=48，48+16 = 64 正好贴底 ✓。 */
#define ROW_TITLE_Y    0        /* 第 1 行：标题 */
#define ROW_FB_Y       16       /* 第 2 行：前后 */
#define ROW_LR_Y       32       /* 第 3 行：左右 */
#define ROW_BTN_Y      48       /* 第 4 行：按钮 */

/* 【临时诊断开关】默认关。
   要看 MPU 体检那行（i/x/z/g）就把它改成 1 —— 它会画在第 1 行左边，
   和标题重叠，只适合调试时看，正式用请保持 0。
   （同一批数据在驱动里也有计数器：g_mpu_ok / g_mpu_fail_* / g_mpu_last4，
     那些在 Watch 窗口就能看，不占屏幕。）*/
#define GYRO_SHOW_DIAG 0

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

    /* ---------- 第 1 行：标题 + 遥控状态 ---------- */
    OLED_ShowChinese(0, ROW_TITLE_Y, "陀螺仪遥控");                      /* 5 字 = 80 像素 ✓ */
    if(g_remote_sending)  OLED_ShowChinese(80, ROW_TITLE_Y, "遥控中");   /* 80+48 = 128，正好贴右边 ✓ */

    /* ---------- 第 2 行：前后方向 ---------- */
    /* ★ 用词注意：字库里【没有「进」字】，写"前进"会显示成一个方框 —— 所以用「前行」*/
    if(fb > 0)       OLED_ShowChinese(0, ROW_FB_Y, "前行");
    else if(fb < 0)  OLED_ShowChinese(0, ROW_FB_Y, "后退");
    else             OLED_ShowChinese(0, ROW_FB_Y, "停止");

    /* 速度数字（6×8，贴在汉字右边；+4 是为了在 16 高的行里垂直居中）*/
    OLED_Printf(40, ROW_FB_Y + 4, OLED_6X8, "%3d%%", fb_mag);

    /* 速度条 */
    w = (uint8_t)((uint16_t)BAR_MAX_W * fb_mag / 100);
    if(w > 0)  OLED_ReverseArea(BAR_X, ROW_FB_Y + 4, w, 8);

    /* ---------- 第 3 行：左右方向 ---------- */
    if(lr > 0)       OLED_ShowChinese(0, ROW_LR_Y, "右转");
    else if(lr < 0)  OLED_ShowChinese(0, ROW_LR_Y, "左转");
    else             OLED_ShowChinese(0, ROW_LR_Y, "直行");

    OLED_Printf(40, ROW_LR_Y + 4, OLED_6X8, "%3d%%", lr_mag);

    w = (uint8_t)((uint16_t)BAR_MAX_W * lr_mag / 100);
    if(w > 0)  OLED_ReverseArea(BAR_X, ROW_LR_Y + 4, w, 8);

    /* ---------- 第 4 行：底部按钮 ---------- */
    /* ★ 反色框改成 32×16（和汉字一样高）—— 原来是 12 高，盖不住 16 高的字 ✗ */
    if(g_remote_sending)  OLED_ShowChinese(8,  ROW_BTN_Y, "停止");   /* 遥控中：按钮变"停止" */
    else                  OLED_ShowChinese(8,  ROW_BTN_Y, "开始");
    OLED_ShowChinese(88, ROW_BTN_Y, "关闭");

    if(gyro_cursor == BTN_REMOTE_START)  OLED_ReverseArea(8,  ROW_BTN_Y, 32, 16);
    else                                 OLED_ReverseArea(88, ROW_BTN_Y, 32, 16);

    /* ★★★临时诊断（看完删 —— 连同上面的 dbg_ 变量和 Calc_Task 里那三行）
       i = MPU6050_GetID()，**这一个数是"内置对照实验"**：
           它只读【1 个】寄存器（WHO_AM_I），而解算任务的 GetData 要连读【12 个】✗
           正常值：0x68 = **十进制 104** ✓
         · i=104 但 x/z/g 全是 -1  → 总线是通的 ✓，是【连读 12 个的过程中被打断】✗
           （说明"两个任务抢总线"是真的 ✗ —— 换个不被打断的办法）
         · i=-1（或 -1 之外的怪值）→ 【这一页上总线就是死的】✗
           （那就查：是不是蓝牙上电/干扰把它带崩了 ✓ —— 见下面的测试）
       x/z/g = 解算任务读到的原始值：x=加速度X  z=加速度Z  g=陀螺仪X
           静止正常：z≈±8000（±4g 量程，1g≈8192）、x≈0、g≈0 */
#if GYRO_SHOW_DIAG
    OLED_Printf(0, 8, OLED_6X8, "i%d x%d z%d g%d",
                (int)MPU6050_GetID(), (int)dbg_ax, (int)dbg_az, (int)dbg_gx);
#endif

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


/* ============================================================================
 * ★ 2026-09-27：这里【曾经】加过一套"进页面挂起计步任务、退出恢复"的 MPU 独占
 *   —— 已【撤掉】✗，原因记录如下（免得以后又走回头路）：
 *
 *   【当时的推断】计步任务和解算任务都在读 MPU6050，而底层是没加锁的软件 I2C ✗，
 *     两个任务在 1ms 时间片边界上一撞，I2C 事务被拦腰截断 → 读回全 0xFF ✗
 *     → atan2f 算出 ±135° → 速度饱和成 ±100 ✗
 *
 *   【为什么证伪】实测：**把计步任务挂起之后，帧还是 [c,100,-100]** ✗
 *     ⇒ 说明读到的值【本来就不是"被抢坏的"】✗，我这个推断不成立 ✓
 *     而且那套挂起/恢复还【把计步弄坏了】✗（净亏 ✗）——所以整段撤掉 ✓
 *
 *   【留下的工具】MyI2C_BusRecover() 还在 MyI2C.c 里 ✓
 *     —— 它是"I2C 总线被卡住"时的标准解救动作，将来真遇到总线卡死时能用 ✓
 *
 *   【下一步】不猜了 ✗ —— 直接看原始数据：本页底部会显示解算任务读到的
 *     ax / az / gx 原始值（临时诊断，定位完就删 ✓）
 * ============================================================================ */


/*函数：遥控页任务-----------------------------------------------------------------*/
void GyroRemote_Page(void *argument)
{
    PageAct_t act;      /* ★改：本轮的按键语义（ACT_NONE / ACT_PREV / ACT_NEXT / ACT_OK）*/

    /* 【进页面】开两个后台任务
       ★改（2026-09-28）：建完【必须检查句柄】—— 堆不够时 xTaskCreate 会静默失败
       （只调一下 malloc 失败钩子），句柄保持 NULL，页面照样跑，屏幕上一点看不出来。
       ★ 实测就栽在这里：只剩"每 50ms 发一帧"的那个发送任务建不起来，
         表现是"按开始没反应，只有按停止才补发一帧"（因为归零帧是页面任务自己发的，
         而且带 5 次重试）—— 从界面上完全看不出是"任务没建起来" ✗。
       g_gyro_task_fail 是给调试看的：bit0=解算没建起来，bit1=发送没建起来。 */
    xTaskCreate(GyroRemote_Calc_Task, "Gyro_Calc", GYRO_CALC_STACK, NULL,
                (osPriority_t)osPriorityNormal + 1, &GyroRemote_Calc_Handle);
    xTaskCreate(GyroRemote_Send_Task, "Gyro_Send", GYRO_SEND_STACK, NULL,
                (osPriority_t)osPriorityNormal + 1, &GyroRemote_Send_Handle);

    g_gyro_task_fail = 0;
    if(GyroRemote_Calc_Handle == NULL)  g_gyro_task_fail |= 0x01;   /* 解算任务没建起来 */
    if(GyroRemote_Send_Handle == NULL)  g_gyro_task_fail |= 0x02;   /* 发送任务没建起来 */

    gyro_cursor      = BTN_REMOTE_START;
    g_remote_sending = 0;                 /* 进页面先"预览"状态，不发数据 */
    g_remote_cmd.fb  = 0;
    g_remote_cmd.lr  = 0;

    while(1)
    {
        GyroRemote_Draw();

        /* ---------- 按键 ----------
           ★改：统一走 Page_Common 的 Page_ReadKey()。
                它内部已经替本页做了两件事：
                  ① 只有【亮屏态】才响应按键（熄屏时按键归外部中断管）
                  ② 有操作就把亮屏计时清零
                还把按键编号（1/2/3）翻译成了语义动作（ACT_PREV/NEXT/OK）。
           本页的额外条件是"遥控中按任意键都是停止"，所以先判这个、
           再按语义动作走导航 —— 这正是 Page_ReadKey 说明里写的用法。 */
        act = Page_ReadKey();

        if(act != ACT_NONE)
        {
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
                if(act == ACT_PREV)        /* 上一项 */
                {
                    gyro_cursor = (gyro_cursor == 0) ? (BTN_REMOTE_COUNT - 1) : (gyro_cursor - 1);
                }
                else if(act == ACT_NEXT)   /* 下一项 */
                {
                    gyro_cursor = (gyro_cursor + 1) % BTN_REMOTE_COUNT;
                }
                else /* ACT_OK —— 确认 */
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
                        Blue_Request_Disconnect();       /* ② 断开 + 断电 */
                        Page_Goto(PAGE_MENU);   /* ③ 回菜单 */
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
/*------------------------------------------------遥控页任务*/


/* ============================================================================
 * 七、让位 / 归位钩子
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
 * 八、说明：为什么本文件不碰"蓝牙什么时候上电/断电"的细节
 * ============================================================================
 *  本页只碰一件事：
 *    按【关闭遥控】→ 归零车机 → Blue_Request_Disconnect()
 *
 *  ★改：原来这儿还写着"进页面 → Blue_Request_Power_On()"——那是老版的流程。
 *        现在上电是【通用连接页】的活（谁要连蓝牙都得先过它），
 *        遥控页是"连上之后才被跳过来"的，所以不用自己上电。
 *
 *  剩下的（什么时候真的拉电源脚、失败怎么重试回滚）全是蓝牙总管的事，
 *  本文件【不知道也不关心】—— 这就是解耦。
 * ============================================================================ */
