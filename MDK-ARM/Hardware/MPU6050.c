#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "MyI2C.h"
#include "MPU6050_Reg.h"
#include "MPU6050.h"


/* ============================================================================
 * MPU6050 驱动 —— 本轮改动（正文里都带 ★改 标记）
 * ============================================================================
 * 【为什么要改】
 *   这条 I2C（PB10/PB11，软件模拟）上现在有【四个使用者】，分属三个不同优先级的任务：
 *       计步任务(25)  /  遥控解算任务(25)  /  遥控页面任务(25)  /  低功耗任务(23) 的抬腕精判
 *   而原来的 GetData 一次要【12 次独立事务、约 20ms】—— 同优先级的任务每 1ms
 *   就可能换人，换人的落点是"任意一条指令边界"，可能正好落在"半个位"里。
 *   从机（MPU6050）只认边沿和时序、【不认人】，于是它的状态机被搞乱：
 *   实测症状就是读到一堆 0xFF / 0x00，而且坏了之后要整机断电才恢复。
 *
 * 【改了三件事】
 *   ① 【突发读】GetData：12 次 ReadReg → 1 次连读 14 字节
 *        耗时 ≈20ms → ≈6ms；而且同一批数据是【同一时刻】的
 *        （原来同一轴的高字节和低字节隔了 1.5ms 才读到，本来就不对）
 *
 *   ② 【互斥锁】模块内部一把锁，罩住"一次完整的访问"
 *        谁调都自动排队。调用方【一个字都不用改】，也不用知道总线上还有别人。
 *        —— 这就是"模块自己保护自己的总线"，符合"谁的东西谁收拾"。
 *        （★ 锁的粒度必须是"一次完整访问"，不能是"一个字节"：
 *           会被插进来的是【另一个完整事务】，不是一位数据。）
 *
 *   ③ 【会报告失败】检查从机 ACK + 数据合理性；失败时先"救一次总线"再重读一次
 *        原来 MyI2C_ReceiveAck() 的返回值被丢掉了 —— 从机没应答也不知道，
 *        总线坏了也没人知道，唯一的症状就是"数据不对"。
 *        现在返回 MPU6050_ERR，调用方可以选择"坏数据不喂给算法"。
 *        失败时的自救动作就是 MyI2C_BusRecover()（9 个时钟 + STOP），
 *        它本来是写好了却一直没人调用的。
 *
 * 【★ 接入说明（很重要）】
 *   本文件的接口与旧版有三处不同，必须【和调用方一起换上】，单换一个会编译/链接不过：
 *       1. GetData 返回值 void → uint8_t（多了一个"成没成"）
 *       2. WriteReg 返回值 void → uint8_t（多了一个"成没成"）
 *       3. 新增返回码 MPU6050_OK / MPU6050_ERR（定义在 MPU6050.h）
 *   配套文件：step_counting.c/h、lift_int.c/h（draft）、Gyro_Remote.c（已直接改进 Hardware）
 * ============================================================================ */


/* ############################################################################
 * #  零、诊断观察点（★ 故意不加 static：Watch 窗口里敲名字就能看）
 * ############################################################################ */
/* 【干什么用】读 MPU 失败时，"到底是哪一环断的"以前只能靠猜。
   现在四个计数器 + 一段原始字节，一眼就能分辨：
       · g_mpu_ok         读成功的次数              —— 一直在涨 = 一切正常
       · g_mpu_fail_ack   从机没应答的次数          —— 在涨 = 接线/供电/总线不通
       · g_mpu_fail_bogus 读到了但"一眼假"的次数    —— 在涨 = 器件状态不对（多半被写睡着）
       · g_mpu_wakeup     驱动主动唤醒器件的次数    —— 在涨 = 有过"睡着被救回来"的情况
       · g_mpu_last4      最近一次坏读的前 4 个字节 —— 看它到底吐了什么
   【注意】它们只写不读（除了你在 Watch 窗口看），所以不影响任何逻辑。 */
volatile uint32_t g_mpu_ok         = 0;
volatile uint32_t g_mpu_fail_ack   = 0;
volatile uint32_t g_mpu_fail_bogus = 0;
volatile uint32_t g_mpu_wakeup     = 0;
volatile uint8_t  g_mpu_last4[4]   = {0};

/* ★★ 说明：上面这几个是 volatile + 非 static，编译器的"定义了没用到"警告可以无视。
   （本项目其它模块也有同样的调试观察点，比如计步的 aax/aay/aaz）*/


/* ############################################################################
 * #  零之二、★ 临时体检：最原始的读（定位用，原理见下）
 * ############################################################################ */
/* 【为什么要它】`g_mpu_id` 读回 0xFF，有两种可能，必须分开：
 *     A. 芯片真没应答（硬件：供电/接线/模块）
 *     B. 我的 ACK 判断写错了 —— 芯片其实应答了，但我的代码把"有应答"
 *        当成了"没应答"，于是每一步都提前放弃 → 连数据都没读就返回 0xFF。
 * 【怎么做】这一路【完全绕开】所有判断逻辑：不检查 ACK、不判断数据、不重试，
 *     就是"发出去、读回来"—— 和你们原来那版（能工作的那版）一模一样。
 *     然后把【三个 ACK 位的原始状态】和【读回来的字节】如实存进全局变量。
 * 【怎么看】
 *     g_mpu_raw_ack = 0x07（三个位都是 1）→ 三个 ACK 全都没读到 = 从机完全不响应
 *                                            ⇒ 硬件问题，软件无责
 *     g_mpu_raw_ack = 0x00（三个位都是 0）→ 三个 ACK 全都读到了 = 芯片应答正常！
 *                                            ⇒ 那是【我写的 ACK 判断有问题】，
 *                                              和硬件无关（这种情况原版代码能读到数据）
 *     g_mpu_raw_data = 探 WHO_AM_I(0x75) 时应该是 0x68 = 104 */
volatile uint8_t g_mpu_raw_ack  = 0xFF;   /* bit2=地址(写)应答  bit1=寄存器应答  bit0=地址(读)应答（0=有应答）*/
volatile uint8_t g_mpu_raw_data = 0;      /* 读回来的那个字节 */
volatile uint8_t g_mpu_raw_reg  = 0;      /* 探的是哪个寄存器 */

/*函数：最原始地读一个寄存器（不做任何判断）---------------------------------------------*/
void MPU6050_RawProbe(uint8_t reg)
{
    uint8_t a1, a2, a3;

    MyI2C_Start();
    MyI2C_SendByte(MPU6050_ADDRESS);        /* 0xD0 */
    a1 = MyI2C_ReceiveAck();

    MyI2C_SendByte(reg);
    a2 = MyI2C_ReceiveAck();

    MyI2C_Start();
    MyI2C_SendByte(MPU6050_ADDRESS | 0x01); /* 0xD1 */
    a3 = MyI2C_ReceiveAck();

    g_mpu_raw_data = MyI2C_ReceiveByte();
    MyI2C_SendAck(1);                        /* 最后一个字节回 NACK */
    MyI2C_Stop();

    g_mpu_raw_reg  = reg;
    g_mpu_raw_ack  = (uint8_t)((a1 << 2) | (a2 << 1) | a3);
}


/* ############################################################################
 * #  一、总线互斥（本模块私有）
 * ############################################################################ */

/* 【为什么锁要建在本文件里】
     因为"这条总线只归 MPU6050 用"，所以保护它的责任也在本模块 ——
     调用方不需要知道"总线上还有别人"，更不该自己写锁（那就成了"写两份代码"）。

   【为什么不会重复创建】
     MPU6050_Init() 会被调两次（My_Init 和 Resume_After_STOP），
     所以创建动作必须带 "== NULL" 判断（否则第二次就把第一次的锁丢了 = 内存泄漏 + 失去互斥）。 */
static SemaphoreHandle_t mpu_bus_mutex = NULL;


/* ★★★ 调度器起来之前的"地雷"（2026-09-28 实测踩过一次，务必看完）★★★
 * ————————————————————————————————————————————————————————————————
 * 【现象】编译烧录后"开机就死"：OLED 不亮、什么都跑不起来，
 *         调试器里 PC 停在 HAL_GetTick 里出不来。
 *
 * 【死因】MPU6050_Init() 是【调度器启动之前】被 My_Init() 调的，
 *         而我在里面加了 xSemaphoreCreateMutex() —— 它内部要进临界区：
 *             进入：portDISABLE_INTERRUPTS();  uxCriticalNesting++
 *             退出：uxCriticalNesting--;  if(uxCriticalNesting == 0) portENABLE_INTERRUPTS();
 *         问题出在 uxCriticalNesting 的初值：
 *             port.c:134   static UBaseType_t uxCriticalNesting = 0xaaaaaaaa;   ← 故意给的荒谬值
 *             port.c:328   uxCriticalNesting = 0;   ← 只有 xPortStartScheduler() 会把它归零
 *         ⇒ 调度器之前进一次临界区：0xaaaaaaaa → 0xaaaaaaab →（退出）→ 0xaaaaaaaa
 *           永远减不到 0 ⇒ portENABLE_INTERRUPTS() 永远不会被调用
 *           ⇒ 【中断从此一直是关着的】⇒ TIM1 的 HAL tick 再也不来
 *           ⇒ 紧接着的 HAL_Delay(100) 就永远死在 HAL_GetTick 的循环里（不崩、不报错）
 *
 * 【为什么以前没事】My_Init() 里原来的第一个 FreeRTOS 调用是 xQueueCreate，
 *         而它排在两次 HAL_Delay 【之后】—— 那时中断被关已经无所谓（马上就 osKernelStart）。
 *         我把第一个 FreeRTOS 调用提前了，就踩死了。
 *
 * 【规矩】调度器启动之前（也就是 My_Init / My_Main 里的 HAL_Delay 之前），
 *         【一个 FreeRTOS 对象都不许碰】—— 创建、take、give 全都不行。
 *         下面三个函数因此都先检查调度器状态。
 *
 * 【顺带提醒】My_Init() 里那个 xQueueCreate 也有同样的效果，
 *         只是它后面没有 HAL_Delay 了，所以一直侥幸没事 —— 以后别在它后面加延时。
 * ============================================================================ */

/*函数：调度器起来了吗？-----------------------------------------------------------------*/
/* 【返回】1 = 已经在跑了（可以用互斥量）；0 = 还没起来（一个 FreeRTOS 对象都不许碰） */
static uint8_t MPU_Scheduler_Ready(void)
{
    return (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) ? 1 : 0;
}

/*函数：保证互斥量已创建（可重复调用）---------------------------------------------------*/
static void MPU_Mutex_Ensure(void)
{
    if(MPU_Scheduler_Ready() == 0) return;         /* ★ 调度器没起来：不创建 */

    if(mpu_bus_mutex == NULL)
    {
        mpu_bus_mutex = xSemaphoreCreateMutex();   /* 失败返回 NULL（堆不够），下面会兜住 */
    }
}

/*函数：上锁 / 解锁（内部用）-----------------------------------------------------------*/
/* 【说明】用 FreeRTOS 的互斥量而不是二值信号量：互斥量带【优先级继承】——
           低优先级的抬腕精判(23)持锁时，高优先级的解算任务(25)来等锁，
           内核会临时把持锁方提到 25，让它赶紧做完放锁（避免优先级反转）。
           （FreeRTOSConfig.h 里 configUSE_MUTEXES = 1 已开）
   【★ 调度器启动之前】三个函数全部直接返回：不创建、不 take、不 give。
       这是安全的 —— 那时候只有 main() 一条执行流，本来就不存在并发，
       不需要锁；而碰 FreeRTOS 对象反而会把中断关死（见上面的地雷说明）。
   【★ 三个函数的判断必须【一致】】Lock 没上锁，Unlock 就不能去解 —— 否则失衡。 */
static void MPU_Bus_Lock(void)
{
    if(MPU_Scheduler_Ready() == 0) return;         /* ★ 调度器没起来：不上锁 */

    MPU_Mutex_Ensure();
    if(mpu_bus_mutex != NULL)
    {
        xSemaphoreTake(mpu_bus_mutex, portMAX_DELAY);
    }
}

static void MPU_Bus_Unlock(void)
{
    if(MPU_Scheduler_Ready() == 0) return;         /* ★ 必须和 Lock 对称 */

    if(mpu_bus_mutex != NULL)
    {
        xSemaphoreGive(mpu_bus_mutex);
    }
}


/* ############################################################################
 * #  二、底层原语（★ 不加锁版：只能被"已经持有锁"的本文件函数调用）
 * ############################################################################ */

/*函数：写一个寄存器（不加锁）----------------------------------------------------------*/
/* 【返回】MPU6050_OK / MPU6050_ERR
   【说明】★改：原来 ACK 全丢掉。现在每一步都看从机答没答应 ——
           这是软件 I2C 唯一的"健康信号"，丢了它，坏了就只能靠猜。 */
static uint8_t MPU_WriteReg_NoLock(uint8_t RegAddress, uint8_t Data)
{
    uint8_t attempt;

    /* ★★改（2026-09-28 第二版）：失败要【重试】，不能一枪不中就放弃。
       ————————————————————————————————————————————————————————————————
       【为什么】第一版是"哪一步没 ACK 就立刻 return 失败"。
       结果：`MPU6050_Init()` 的 6 次写里，只要【头一次】没读到 ACK，
             整个 Init 就中断 → 芯片的睡眠位一直没被清 → 它一直睡着 →
             数据寄存器全读回 0x00 → 三个读 MPU 的功能（计步/遥控/抬腕）全部失效。
       【对比老代码】老代码不检查 ACK、6 次无条件写完 —— 反而"总能把它叫醒"。
       【规矩】驱动要保证"写下去了就一定能生效"，不能指望第一次就成功
             （和蜂鸣器那次"给了频率就必须保证 PWM 是开着的"是同一条道理）。
       【重试代价】每次约 1ms，最多 3 次，只在失败时才走。 */
    for(attempt = 0; attempt < 3; attempt++)
    {
        MyI2C_Start();
        MyI2C_SendByte(MPU6050_ADDRESS);                /* 从机地址 + 写 */
        if(MyI2C_ReceiveAck() == 0)
        {
            MyI2C_SendByte(RegAddress);                 /* 寄存器地址 */
            if(MyI2C_ReceiveAck() == 0)
            {
                MyI2C_SendByte(Data);                   /* 数据 */
                if(MyI2C_ReceiveAck() == 0)
                {
                    MyI2C_Stop();
                    return MPU6050_OK;
                }
            }
        }
        MyI2C_Stop();                                   /* 这一次没成，收回总线再试 */
    }

    g_mpu_fail_ack++;
    return MPU6050_ERR;
}


/*函数：突发读（一次事务连读 len 个字节，不加锁）----------------------------------------*/
/* 【传入】StartReg 起始寄存器地址；Buf 接收缓冲；Len 字节数（≥1）
   【返回】MPU6050_OK / MPU6050_ERR
   【为什么这是本轮最关键的一处】
       12 次独立事务 → 1 次。事务越短，"被换人打断"的窗口越小；
       而且从机在【同一次事务】里吐出来的 14 个字节，天然是同一批数据。
   【动作序列】
       START → 地址(写) → ACK → 寄存器 → ACK → 重复START → 地址(读) → ACK
             → 读 Len 个字节（前 Len-1 个回 ACK，最后一个回 NACK）→ STOP */
static uint8_t MPU_ReadBlock_NoLock(uint8_t StartReg, uint8_t *Buf, uint8_t Len)
{
    uint8_t i;

    MyI2C_Start();
    MyI2C_SendByte(MPU6050_ADDRESS);                /* 从机地址 + 写 */
    if(MyI2C_ReceiveAck() != 0) { MyI2C_Stop(); return MPU6050_ERR; }

    MyI2C_SendByte(StartReg);                       /* 起始寄存器地址 */
    if(MyI2C_ReceiveAck() != 0) { MyI2C_Stop(); return MPU6050_ERR; }

    MyI2C_Start();                                  /* 重复起始 */
    MyI2C_SendByte(MPU6050_ADDRESS | 0x01);         /* 从机地址 + 读 */
    if(MyI2C_ReceiveAck() != 0) { MyI2C_Stop(); return MPU6050_ERR; }

    for(i = 0; i < Len; i++)
    {
        Buf[i] = MyI2C_ReceiveByte();
        /* 主机应答：最后一个字节必须回 NACK，告诉从机"别发了" */
        MyI2C_SendAck((i == (uint8_t)(Len - 1)) ? 1 : 0);
    }

    MyI2C_Stop();
    return MPU6050_OK;
}


/*函数：判断这批数据是不是"一眼假"------------------------------------------------------*/
/* 【传入】缓冲 + 长度
   【返回】1 = 明显是坏数据；0 = 看起来正常
   【判据】全 0x00 或全 0xFF。
       · 全 0xFF：SDA 一直是高 = 线上根本没人驱动它（从机没应答）
       · 全 0x00：SDA 一直低 = 要么从机把线摁住了，要么【器件被写坏了】
         （并发时交叉的事务有可能把垃圾写进某个寄存器，比如把 MPU 写进睡眠 →
           之后它 ACK 正常、但所有数据寄存器都返回 0 —— 这种"假成功"最阴，
           所以这里要单独拦一道）
   【为什么敢这么判】真实器件上，14 个字节（含温度）全 0 是不可能的：
       静止时加速度计的 z 轴一定有重力分量，温度寄存器也不会正好是 0。 */
static uint8_t MPU_Sample_IsBogus(const uint8_t *Buf, uint8_t Len)
{
    uint8_t i;
    uint8_t all_zero = 1;
    uint8_t all_ff   = 1;

    for(i = 0; i < Len; i++)
    {
        if(Buf[i] != 0x00)  all_zero = 0;
        if(Buf[i] != 0xFF)  all_ff   = 0;
    }
    return (all_zero || all_ff) ? 1 : 0;
}


/*函数：读一批寄存器（带自救重试，不加锁）-----------------------------------------------*/
/* 【做什么】第一次读；失败（或数据一眼假）就"救一次总线"再读一次。
   【为什么】总线被从机摁住时，后面所有读都是死数据，必须靠
             MyI2C_BusRecover()（9 个时钟 + STOP）把从机喂出那个"半截字节"。
             以前这个函数写好了却没人调用 —— 所以坏了只能整机断电。 */
static uint8_t MPU_ReadBlock_WithRetry(uint8_t StartReg, uint8_t *Buf, uint8_t Len)
{
    uint8_t ok;
    uint8_t i;

    ok = MPU_ReadBlock_NoLock(StartReg, Buf, Len);
    if((ok == MPU6050_OK) && (MPU_Sample_IsBogus(Buf, Len) == 0))
    {
        g_mpu_ok++;
        return MPU6050_OK;
    }

    /* ---- 第一次不干净：先记下"是怎么坏的"，方便查（Watch 窗口看那几个 g_mpu_*）---- */
    if(ok == MPU6050_OK) { g_mpu_fail_bogus++; }        /* 读到了，但数据一眼假 */
    else                 { g_mpu_fail_ack++;   }        /* 根本没读到（ACK 缺失） */
    for(i = 0; (i < 4) && (i < Len); i++) { g_mpu_last4[i] = Buf[i]; }

    /* ---- ① 救总线 ---- */
    MyI2C_BusRecover();

    /* ---- ② ★新加：如果"读成功但全是 0"，那多半是【器件被写进睡眠了】，
              就地把它唤醒（= MPU6050_Init 的第一句），再读一次。
              这一道是"驱动自己保证能工作"：以后不管谁把它写睡着，读的时候自愈。 */
    if((ok == MPU6050_OK) && (MPU_Sample_IsBogus(Buf, Len) == 1))
    {
        MPU_WriteReg_NoLock(MPU6050_PWR_MGMT_1, 0x01);  /* 取消睡眠 + 选 X 轴陀螺仪做时钟源 */
        g_mpu_wakeup++;
    }

    ok = MPU_ReadBlock_NoLock(StartReg, Buf, Len);
    if((ok == MPU6050_OK) && (MPU_Sample_IsBogus(Buf, Len) == 0))
    {
        g_mpu_ok++;
        return MPU6050_OK;
    }

    return MPU6050_ERR;
}


/* ############################################################################
 * #  三、对外接口（★ 每个都自己上锁，罩住"一次完整访问"）
 * ############################################################################ */

/**
  * 函    数：MPU6050写寄存器
  * 参    数：RegAddress 寄存器地址，范围：参考MPU6050手册的寄存器描述
  * 参    数：Data 要写入寄存器的数据，范围：0x00~0xFF
  * 返 回 值：★改：MPU6050_OK / MPU6050_ERR（原来是没有返回值，成败都不知道）
  */
uint8_t MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data)
{
    uint8_t ok;

    MPU_Bus_Lock();
    ok = MPU_WriteReg_NoLock(RegAddress, Data);
    MPU_Bus_Unlock();

    return ok;
}

/**
  * 函    数：MPU6050读寄存器
  * 参    数：RegAddress 寄存器地址，范围：参考MPU6050手册的寄存器描述
  * 返 回 值：读取寄存器的数据，范围：0x00~0xFF
  *           ★ 读失败时返回 0xFF（"线上没人应答"就是这个读数）
  */
uint8_t MPU6050_ReadReg(uint8_t RegAddress)
{
    uint8_t Data = 0xFF;

    MPU_Bus_Lock();
    MPU_ReadBlock_NoLock(RegAddress, &Data, 1);   /* 单字节就不重试了，简单起见 */
    MPU_Bus_Unlock();

    return Data;
}

/**
  * 函    数：MPU6050初始化
  * 参    数：无
  * 返 回 值：无
  * 【★改】先把互斥量建好（带 NULL 判断，重复调用安全），再一次性把 6 个寄存器写完。
  */
void MPU6050_Init(void)
{
//	MyI2C_Init();									//先初始化底层的I2C
//	cubemx生成的代码里，在main.c里就初始化了I2C（具体是去初始化引脚）

    MPU_Mutex_Ensure();                             /* ★改：保证锁已存在（本函数会被调两次）*/

    MPU_Bus_Lock();

    /*MPU6050寄存器初始化，需要对照MPU6050手册的寄存器描述配置，此处仅配置了部分重要的寄存器*/
    MPU_WriteReg_NoLock(MPU6050_PWR_MGMT_1, 0x01);		//电源管理寄存器1，取消睡眠模式，选择时钟源为X轴陀螺仪
    MPU_WriteReg_NoLock(MPU6050_PWR_MGMT_2, 0x00);		//电源管理寄存器2，保持默认值0，所有轴均不待机
    MPU_WriteReg_NoLock(MPU6050_SMPLRT_DIV, 0x09);		//采样率分频寄存器，配置采样率
    MPU_WriteReg_NoLock(MPU6050_CONFIG, 0x06);			//配置寄存器，配置DLPF
    MPU_WriteReg_NoLock(MPU6050_GYRO_CONFIG, 0x18);	//陀螺仪配置寄存器，选择满量程为±2000°/s
//////	MPU_WriteReg_NoLock(MPU6050_ACCEL_CONFIG, 0x00);	//加速度计配置寄存器，选择满量程为±2g
    MPU_WriteReg_NoLock(MPU6050_ACCEL_CONFIG, 0x04);

    MPU_Bus_Unlock();

    HAL_Delay(100);     /* ★ 注意：延时放在【锁外面】（拿锁睡觉是大忌）*/
}

/**
  * 函    数：MPU6050获取ID号
  * 参    数：无
  * 返 回 值：MPU6050的ID号（正常 = 0x68 = 十进制 104；读回来 0xFF/0x00 说明通信有问题）
  */
uint8_t MPU6050_GetID(void)
{
    uint8_t id = 0xFF;

    MPU_Bus_Lock();
    MPU_ReadBlock_NoLock(MPU6050_WHO_AM_I, &id, 1);
    MPU_Bus_Unlock();

    return id;
}

/**
  * 函    数：MPU6050获取数据
  * 参    数：AccX AccY AccZ 加速度计X、Y、Z轴的数据，使用输出参数的形式返回，范围：-32768~32767
  * 参    数：GyroX GyroY GyroZ 陀螺仪X、Y、Z轴的数据，使用输出参数的形式返回，范围：-32768~32767
  * 返 回 值：★改：MPU6050_OK = 数据有效；MPU6050_ERR = 读失败（6 个参数不会被改写）
  *
  * 【★改 1：突发读】原来 12 次单寄存器读，现在一次事务连读 14 个字节：
  *      0x3B~0x48 = AccX_H/L + AccY_H/L + AccZ_H/L + Temp_H/L + GyroX/Y/Z_H/L
  *      耗时从 ≈20ms 降到 ≈6ms，而且这 14 个字节是【同一批】数据。
  *
  * 【★改 2：加锁】整个"读 + 判断 + 重试"都在锁里 —— 保证这一整段
  *      在总线上是连续的，不会插进别人的事务。
  *
  * 【调用方怎么用】
  *      if(MPU6050_GetData(&ax,&ay,&az,&gx,&gy,&gz) == MPU6050_OK) { 用这批数据 }
  *      else { 跳过这一拍（千万别把 0 或者 -1 喂给算法/积分器）}
  */
uint8_t MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                        int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
    uint8_t buf[14];
    uint8_t ok;

    MPU_Bus_Lock();

    ok = MPU_ReadBlock_WithRetry(MPU6050_ACCEL_XOUT_H, buf, 14);

    MPU_Bus_Unlock();

    if(ok != MPU6050_OK)
    {
        return MPU6050_ERR;     /* 6 个输出参数一个都不动，调用方手里还是上一拍的值 */
    }

    /* ---- 数据拼接（buf 的排布见上面注释）---- */
    *AccX  = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
    *AccY  = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
    *AccZ  = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
    /* buf[6]、buf[7] 是温度，本工程没用上，跳过 */
    *GyroX = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
    *GyroY = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    *GyroZ = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);

    return MPU6050_OK;
}


/* ============================================================================
 * 【留给你决定的一件事（没有改，只标注）】
 *
 *   MPU6050_ACCEL_CONFIG 写的是 0x04。按寄存器手册，bit4:3 才是量程位（AFS_SEL），
 *   0x04 的 AFS_SEL = 00 → 应该是 ±2g；而注释里出现过 ±8g / ±16g / ±4g 三种说法。
 *   ★ 先【别动它】：计步的动态阈值（1500/800/3000）和抬腕阈值都是按当前实际量程
 *     实测调出来的，改量程 = 所有阈值一起失准，要重新标一遍。
 * ============================================================================ */
