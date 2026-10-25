#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

#include "public.h"
#include "MPU6050.h"
#include "step_counting.h"


/* ============================================================================
 * 计步模块 —— 步数算法 + 一个常驻任务（实现）
 * ============================================================================
 * 【本文件是什么】
 *   一个"从加速度里找步态"的计步器：输入是三轴加速度，输出是 step_count。
 *
 * 【一个样本的流水线（20Hz，每 50ms 走一遍）】
 *
 *    ① 读六轴数据           MPU6050_GetData()     读失败 → 整拍跳过，不喂算法
 *    ② 均值滤波（4 取 1）   filter_calculate()    压掉高频抖动
 *    ③ 学动态阈值           peak_update()         每 100 个样本重学一次各轴的"最大/最小"
 *         └ 窗口结束 → calculate_threshold()      取中值当阈值，跟着佩戴姿态走
 *    ④ 动态精度过滤         slid_update()         只留"变化够大"的点，存成 old/new 两个样本
 *    ⑤ 判步                 detect_step()         找最活跃轴 → 看两个样本有没有"从上往下穿过阈值"
 *
 * 【为什么阈值要"动态"】
 *   加速度的绝对值跟手表姿态有关（平放 / 竖着 / 歪着，重力在三轴上的投影完全不同），
 *   写死一个阈值没法适应。所以每 100 个样本重新学一次，取"最大最小值的中间"当阈值。
 *
 * 【分六节】
 *    一、模块数据      二、均值滤波      三、动态阈值
 *    四、动态精度过滤  五、判步          六、对外接口
 *
 * 【★ 本轮改动（2026-09-28）】全文搜 "★" 能看到每一处
 *    ① 读 MPU6050 一律查返回值：读坏了【不喂算法】
 *    ② "是不是熄屏只跑计步"的判据：请求位 → 状态位 pw.now_flag == SCREEN_OFF
 *    ③ ABS 宏【没有改】—— 它看着像坏的，但计步算法就是靠它工作的，
 *       改严了会一步都计不出来（2026-09-28 实测踩过）。详见下面那处警告注释
 *    ④ 三个重复的"记一步"收成一个函数；删掉注释掉的调试残骸；
 *       对外接口收口成一个 Step_Counting_Init()
 *    ⑤ 采样节拍改成【任务自己管】（vTaskDelayUntil 精确 50ms），
 *       不再借心跳任务的 pw.loop_test_flag —— 那个字段连同两处挂钩已经删掉了
 * ============================================================================ */


/* ############################################################################
 * #  一、模块数据
 * ############################################################################ */

/* ---- 采样参数 ---- */
#define FILTER_CNT      4       /* 均值滤波窗口：4 个样本取一次平均 */
#define SAMPLE_SIZE     100     /* 动态阈值的学习窗口：每 100 个样本重新学一次 */

/* ---- 动态精度：各轴"变化量超过多少，才算一次有效变化" ---- */
#define DYNAMIC_PRECISION_X   1500
#define DYNAMIC_PRECISION_Y   800
#define DYNAMIC_PRECISION_Z   800

/* ---- 最活跃轴 ---- */
#define MOST_ACTIVE_NULL   0
#define MOST_ACTIVE_X      1
#define MOST_ACTIVE_Y      2
#define MOST_ACTIVE_Z      3
#define ACTIVE_PRECISION   3000     /* 最活跃轴的最小变化幅度：低于它就不算"这个轴在动" */

/* ---- 三个数值工具 ---- */
/* ★★★ 警告（2026-09-28 实测踩过）：下面这个 ABS 宏【看着像坏的，但千万别去"修"它】★★★
 * ————————————————————————————————————————————————————————————————
 * 它确实缺一层外层括号，展开后不是"绝对值"：
 *      ABS(x) > 1500   实际是   ((0-x) > 0) ? (-x) : ((x) > 1500)
 *        · x < 0（负的变化量）→ 返回 -x（一个正数，非零 → 判断式【恒为真】）→ 负变化一律放行
 *        · x > 0（正的变化量）→ 才真的去比较 "x > 1500"
 *
 * 【为什么不能修】整条计步算法就是靠这个"漏洞"工作的：
 *   走路时加速度是上下振荡的，而"判一步"的条件是样本【从上往下穿过阈值】——
 *   这正是个【负变化】。只有"负变化一律放行"，slid->new_sample 才能一路跟着信号往下走，
 *   每次下穿才抓得住。
 *   一旦把负方向也变严格（要求变化量 > DYNAMIC_PRECISION 的 1500/800/800）：
 *     20Hz 下每一拍的变化通常只有几百 → 达不到阈值 →
 *     new_sample 几乎不再更新 → 永远穿不过阈值 → 【一步都计不出来】。
 *   （2026-09-28：我"修"过一次，计步当场就死了 —— 根因就是这个。）
 *
 * 【真要改】必须同时重新标定 DYNAMIC_PRECISION_X/Y/Z 和 ACTIVE_PRECISION，
 *   并在真机上一步步验证步数。只改这个宏 = 必坏。 */
#define ABS(a) (0-(a)) > 0 ? (-(a)):(a)
#define MAX(a,b) ((a)>(b)?(a):(b))
#define MIN(a,b) ((a)<(b)?(a):(b))

/* ---- 均值滤波器：一个定长环形缓冲 ---- */
typedef struct{
    axis_info_t   info[FILTER_CNT];     /* 最近 FILTER_CNT 个样本 */
    unsigned char index;                /* 下一个要写入的位置 */
    unsigned char is_full;              /* 1 = 已经存满一圈 */
}filter_avg_t;

/* ---- 动态阈值的学习器 ---- */
typedef struct{
    axis_info_t newmax;                 /* 本窗口内的最大值 */
    axis_info_t newmin;                 /* 本窗口内的最小值 */
    axis_info_t oldmax;                 /* 上一个窗口的最大值（算阈值用这个）*/
    axis_info_t oldmin;                 /* 上一个窗口的最小值 */
}peak_value_t;

/* ---- 动态精度寄存器：存"最近两次有效变化"的数据 ---- */
typedef struct{
    axis_info_t new_sample;             /* 上一次有效变化时的数据 */
    axis_info_t old_sample;             /* 上上次 */
}slid_reg_t;


/* ---- 算法状态（全部本文件私有：外面谁也看不见，也改不着）---- */
static filter_avg_t   filter;                          /* 均值滤波器 */
static peak_value_t   peak;                            /* 动态阈值学习器 */
static slid_reg_t     slid;                            /* 动态精度寄存器 */
static axis_info_t    current_sample;                  /* 本拍滤波后的样本 */
static uint16_t       sample_count = 0;                /* 本窗口已经采了多少个样本 */
static int16_t        threshold_x, threshold_y, threshold_z;   /* 当前动态阈值 */

/* ---- 调试观察点 ----
   这几个【故意不加 static】：在 Keil 的 Watch 窗口里敲名字就能看，
   但它们【不写进 step_counting.h】，所以没有任何模块会依赖它们。 */
int16_t      AX, AY, AZ, GX, GY, GZ;    /* 本拍从 MPU6050 读回来的原始值 */
int16_t      fil_ax, fil_ay, fil_az;    /* 均值滤波之后的值 */
int16_t      aax, aay, aaz;             /* slid 里"上一次有效变化"的那组数据 */

unsigned int step_count = 0;            /* 总步数（首页读它） */


/* ############################################################################
 * #  二、均值滤波
 * ############################################################################ */

/*函数：初始化滤波器（把所有历史清空）----------------------------------------------------*/
static void filter_init(void)
{
    uint8_t i;

    for(i = 0; i < FILTER_CNT; i++)
    {
        filter.info[i].x = 0;
        filter.info[i].y = 0;
        filter.info[i].z = 0;
    }
    filter.index   = 0;
    filter.is_full = 0;
}


/*函数：均值滤波（4 个样本取一次平均）---------------------------------------------------*/
/* 【传入参数】ax / ay / az —— 本拍的三轴加速度
   【返回】无
   【说明】把新数据塞进环形缓冲，然后对"已经有效的那些"求和取平均，
           结果放在 fil_ax / fil_ay / fil_az 三个调试观察点上。
           （除法一律除以窗口长度 FILTER_CNT —— 这是原来的写法，保持不动，
             所以窗口没存满的头几拍，结果会偏小一点，第 4 拍之后就正常了。）*/
static void filter_calculate(int16_t ax, int16_t ay, int16_t az)
{
    uint8_t i;
    int32_t x_sum = 0, y_sum = 0, z_sum = 0;    /* 用 32 位求和，防止溢出 */
    uint8_t valid_cnt;                          /* 有效数据的个数 */

    /* #1 存入新数据 */
    filter.info[filter.index].x = ax;
    filter.info[filter.index].y = ay;
    filter.info[filter.index].z = az;

    /* #2 位置索引前进（环形）*/
    filter.index++;
    if(filter.index >= FILTER_CNT)
    {
        filter.index   = 0;
        filter.is_full = 1;
    }

    /* #3 有几个有效数据？ */
    valid_cnt = (filter.is_full == 1) ? FILTER_CNT : filter.index;
    if(valid_cnt == 0)
    {
        return;                                 /* 一个都还没有，直接返回 */
    }

    /* #4 求和 */
    for(i = 0; i < valid_cnt; i++)
    {
        x_sum += filter.info[i].x;
        y_sum += filter.info[i].y;
        z_sum += filter.info[i].z;
    }

    /* #5 求平均 */
    fil_ax = (int16_t)(x_sum / FILTER_CNT);
    fil_ay = (int16_t)(y_sum / FILTER_CNT);
    fil_az = (int16_t)(z_sum / FILTER_CNT);
}


/* ############################################################################
 * #  三、动态阈值（每 SAMPLE_SIZE 个样本重新学一次"各轴的最大/最小"）
 * ############################################################################ */

/*函数：把最大/最小值摆成"哨兵"-----------------------------------------------------------*/
/* 【说明】max 要初始化成 int16_t 的【最小】值、min 初始化成【最大】值，
           这样任何一个真实数据进来，MAX/MIN 都能把它顶上去。 */
static void peak_newvalue_init(peak_value_t *peak)
{
    peak->newmax.x = -32768;
    peak->newmax.y = -32768;
    peak->newmax.z = -32768;

    peak->newmin.x =  32767;
    peak->newmin.y =  32767;
    peak->newmin.z =  32767;
}


/*函数：动态阈值更新（每来一个样本调一次）-----------------------------------------------*/
/* 【传入参数】peak —— 阈值学习器；cur_sample —— 本拍的数据
   【返回】无
   【说明】两种活一起干：
             ① 计数器到 SAMPLE_SIZE 就把"本窗口的成果"交给 oldmax/oldmin，
                并重新开一个窗口（哨兵重置）；
             ② 无论到没到，都把本拍数据并进 newmax/newmin。 */
static void peak_update(peak_value_t *peak, axis_info_t *cur_sample)
{
    sample_count++;

    if(sample_count > SAMPLE_SIZE)
    {
        /* 满一个窗口：把成果交出去，然后开新窗口 */
        peak->oldmax = peak->newmax;
        peak->oldmin = peak->newmin;

        sample_count = 1;                       /* 从 1 开始重新数（这个样本算新窗口的第一个）*/
        peak_newvalue_init(peak);
    }

    /* 更新本窗口的最大/最小（每次都做，所以放在 if 外面）*/
    peak->newmax.x = MAX(peak->newmax.x, cur_sample->x);
    peak->newmin.x = MIN(peak->newmin.x, cur_sample->x);

    peak->newmax.y = MAX(peak->newmax.y, cur_sample->y);
    peak->newmin.y = MIN(peak->newmin.y, cur_sample->y);

    peak->newmax.z = MAX(peak->newmax.z, cur_sample->z);
    peak->newmin.z = MIN(peak->newmin.z, cur_sample->z);
}


/*函数：算出三个轴的动态阈值（取上一窗口"最大最小值的中间"）-------------------------------*/
static void calculate_threshold(peak_value_t *peak)
{
    threshold_x = (peak->oldmax.x + peak->oldmin.x) / 2;
    threshold_y = (peak->oldmax.y + peak->oldmin.y) / 2;
    threshold_z = (peak->oldmax.z + peak->oldmin.z) / 2;
}


/* ############################################################################
 * #  四、动态精度过滤（只留"变化够大"的点，其余的点丢掉）
 * ############################################################################ */

/*函数：动态精度过滤---------------------------------------------------------------------*/
/* 【传入参数】slid —— 寄存器（存 old/new 两个有效样本）；cur_sample —— 本拍数据
   【返回】1 = 三个轴里至少有一个发生了"有效变化"；0 = 全是小波动
   【说明】规则（三个轴各判各的）：
             变化量 > 该轴的动态精度  → 判定为"有效变化"：
                                         old_sample ← new_sample，new_sample ← 本拍
             否则                     → 小波动，只把 new_sample 抄给 old_sample
           ——也就是 new_sample 一直"占着位置"，只有够大的变化才把它顶下去。 */
static char slid_update(slid_reg_t *slid, axis_info_t *cur_sample)
{
    char res = 0;                               /* 有没有发生有效变化 */

    /* ---- X 轴 ---- */
    if(ABS(cur_sample->x - slid->new_sample.x) > DYNAMIC_PRECISION_X)
    {
        slid->old_sample.x = slid->new_sample.x;
        slid->new_sample.x = cur_sample->x;
        res = 1;
    }
    else
    {
        slid->old_sample.x = slid->new_sample.x;
    }

    /* ---- Y 轴 ---- */
    if(ABS(cur_sample->y - slid->new_sample.y) > DYNAMIC_PRECISION_Y)
    {
        slid->old_sample.y = slid->new_sample.y;
        slid->new_sample.y = cur_sample->y;
        res = 1;
    }
    else
    {
        slid->old_sample.y = slid->new_sample.y;
    }

    /* ---- Z 轴 ---- */
    if(ABS(cur_sample->z - slid->new_sample.z) > DYNAMIC_PRECISION_Z)
    {
        slid->old_sample.z = slid->new_sample.z;
        slid->new_sample.z = cur_sample->z;
        res = 1;
    }
    else
    {
        slid->old_sample.z = slid->new_sample.z;
    }

    /* 抄一份给调试观察点（Watch 窗口看 aax/aay/aaz）*/
    aax = slid->old_sample.x;
    aay = slid->old_sample.y;
    aaz = slid->old_sample.z;

    return res;
}


/* ############################################################################
 * #  五、判步
 * ############################################################################ */

/*函数：哪个轴"动得最厉害"----------------------------------------------------------------*/
/* 【传入参数】peak —— 阈值学习器（用里面的 newmax/newmin）
   【返回】MOST_ACTIVE_NULL / X / Y / Z
   【说明】比的是"本窗口内该轴的最大变化幅度"。要求【严格大于】另外两个轴，
           而且幅度要 ≥ ACTIVE_PRECISION —— 否则认为没有明显活跃的轴。
           （三个幅度用 short 存：保持原来的写法不动。）*/
static char is_most_active(peak_value_t *peak)
{
    char res = MOST_ACTIVE_NULL;

    short x_change = ABS(peak->newmax.x - peak->newmin.x);
    short y_change = ABS(peak->newmax.y - peak->newmin.y);
    short z_change = ABS(peak->newmax.z - peak->newmin.z);

    if(x_change > y_change && x_change > z_change && x_change >= ACTIVE_PRECISION)
    {
        res = MOST_ACTIVE_X;
    }
    if(y_change > x_change && y_change > z_change && y_change >= ACTIVE_PRECISION)
    {
        res = MOST_ACTIVE_Y;
    }
    if(z_change > x_change && z_change > y_change && z_change >= ACTIVE_PRECISION)
    {
        res = MOST_ACTIVE_Z;
    }

    return res;
}


/*函数：记一步---------------------------------------------------------------------------*/
/* 【说明】★改：原来这段在 detect_step 的三个 case 里各抄了一遍，现在收成一个函数。
           if_count 是给心跳任务用的"这一秒有没有新步数"，只在【熄屏态】才需要记。
           ★ 判据用 pw.now_flag == SCREEN_OFF（状态位），
             原来用的是 pw.into_screen_off_flag（请求位）—— 那个位被 Task_LowPower
             一进熄屏就清 0 了，所以条件【恒不成立】，等于从来没记过：
               · 熄屏后 if_count 永远置不上 → 心跳认为"连续无步数"→ 10 秒必进 STOP
               · 亮屏走路时也不清亮屏计时 → 走着手表也会 5 秒熄屏 */
static void record_step(void)
{
    step_count++;

    if(pw.now_flag == SCREEN_OFF)
    {
        pw.if_count++;
    }
}


/*函数：判步（看最活跃轴上的两个样本有没有"从上往下穿过阈值"）-------------------------------*/
/* 【传入参数】peak —— 阈值学习器；slid —— 动态精度寄存器；cur —— 本拍数据
   【返回】无
   【说明】"穿阈值"= 上一次有效数据在阈值上方、这一次在阈值下方 ——
           走路时加速度会这样上下跨过中间值，所以拿它当一步。 */
static void detect_step(peak_value_t *peak, slid_reg_t *slid, axis_info_t *cur)
{
    char active_axis = is_most_active(peak);

    switch(active_axis)
    {
        case MOST_ACTIVE_NULL:
            /* 没有哪个轴明显在动，不判 */
            break;

        case MOST_ACTIVE_X:
            if(slid->old_sample.x > threshold_x && slid->new_sample.x < threshold_x)
            {
                record_step();
            }
            break;

        case MOST_ACTIVE_Y:
            if(slid->old_sample.y > threshold_y && slid->new_sample.y < threshold_y)
            {
                record_step();
            }
            break;

        case MOST_ACTIVE_Z:
            if(slid->old_sample.z > threshold_z && slid->new_sample.z < threshold_z)
            {
                record_step();
            }
            break;

        default:
            break;
    }
}


/* ############################################################################
 * #  六、对外接口
 * ############################################################################ */

/*函数：采一个样本、走一遍完整流水线--------------------------------------------------------*/
/* 【说明】原来这个函数是对外露出的（还带一个一模一样的孪生兄弟
           Step_Counting_for_samples，没人调用，已删）。现在收成 static，
           外面只通过"任务"这一条路进来。 */
static void Step_Counting(void)
{
    /* #1 读数据 —— ★改：读失败就整拍跳过，绝不把坏数据喂给算法。
           为什么：坏数据读回来是 0xFFFF / 0x0000，它们也是"合法"的 int16，
           一旦进了动态阈值（peak/threshold）和动态精度（slid），
           要等两个采样窗口（20Hz 下约 10 秒）才能自愈。 */
    if(MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ) != MPU6050_OK)
    {
        return;
    }

    /* #2 均值滤波 */
    filter_calculate(AX, AY, AZ);

    /* #3 组装本拍样本 */
    current_sample.x = fil_ax;
    current_sample.y = fil_ay;
    current_sample.z = fil_az;

    /* #4 更新动态阈值 */
    peak_update(&peak, &current_sample);

    /* #5 刚好开了一个新窗口（sample_count 被置 1）→ 用上一窗口的成果算阈值 */
    if(sample_count == 1)
    {
        calculate_threshold(&peak);
    }

    /* #6 动态精度过滤 */
    slid_update(&slid, &current_sample);

    /* #7 判步 */
    detect_step(&peak, &slid, &current_sample);
}


/*函数：计步模块初始化-------------------------------------------------------------------*/
/* 【用途】main.c 的 My_Init 里调一次（★替换掉原来的 filter_init() +
           peak_newvalue_init(&peak) + sample_count=0 三行）。 */
void Step_Counting_Init(void)
{
    filter_init();
    peak_newvalue_init(&peak);
    sample_count = 0;
}


/*函数：计步任务（常驻）-----------------------------------------------------------------*/
/* 【传入参数】void *argument —— FreeRTOS 建任务时传进来的参数（本任务用不到，传的是 NULL）
   【返回】无（死循环）
   【节奏】20Hz —— 每 50ms 采一次样。
   【★改（2026-09-28）】采样节拍改成【本任务自己管】：
       原来借的是心跳任务的 pw.loop_test_flag（心跳每 1ms 加 1，数到 50 采一次）。
       那条路有两个毛病：
         · 实际周期是 50ms + 0~10ms 的轮询残差（约 55ms，还会抖）——
           因为清计数的是【采样的人】，不是计数的人；
         · 计步的采样率被另一个任务的内部计数器摆布（跨模块依赖）。
       换成 vTaskDelayUntil：按【绝对时刻】排下一拍，
       所以不管这一拍读 MPU 花了 6ms 还是 12ms，周期都精确是 50ms。
       （和音乐页"按时间戳推导位置、不累加延时"是同一个道理：
         周期要锚在墙上时间上，不能锚在"干活 + 睡觉"上。）*/
void step_counting_function(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();     /* 记下起拍时刻 */

    while(1)
    {
        Step_Counting();

        /* 按绝对时刻排下一拍：周期恒为 50ms（不受本次采样耗时影响）*/
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50));
    }
}
