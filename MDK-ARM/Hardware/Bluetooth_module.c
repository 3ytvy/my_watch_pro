
#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "cmsis_os.h"
#include "usart.h"      // 拿到 huart1（在CubeMX进行了对 UART1 的配置）
#include "public.h"
#include "Bluetooth_module.h"

#include <stdio.h> 

#include <string.h>

/*
HC-05 的两种模式

HC-05 有两个工作模式，靠 KEY 脚在"蓝牙模块复位那一刻"的电平决定：
┌────────────┬─────────────────────────────────────────────────┬──────────────────────────────────┐
│            │               AT 模式（配置模式）                │       数据模式（透传模式）         │
├────────────┼─────────────────────────────────────────────────┼──────────────────────────────────┤
│ KEY 脚电平 │ 高                                               │ 低                               │
├────────────┼─────────────────────────────────────────────────┼──────────────────────────────────┤
│ 波特率     │ 固定 38400                                      │ 你设的（这里 9600）                │
├────────────┼─────────────────────────────────────────────────┼──────────────────────────────────┤
│ 干什么     │ 发 AT+xxx 配置模块（改角色、绑 MAC、改波特率…）    │ 直接收发数据，模块原样转发给对面     │
├────────────┼─────────────────────────────────────────────────┼──────────────────────────────────┤
│ 怎么进     │ KEY 拉高 → 复位蓝牙模块                           │ KEY 拉低 → 复位蓝牙模块            │
└────────────┴─────────────────────────────────────────────────┴──────────────────────────────────┘
1. 模式不是"发个命令切换"的，是"复位那一刻由 KEY 脚决定的"。
   所以切模式的动作永远是：改 KEY 电平 → 复位模块 → 等它起来（约 1 秒）。
2. AT 模式的波特率是固定的 38400，改不了。
   这是故意的——不管模块原来被配成什么波特率，你都能用 38400 进去改它。
3. MCU 这边的串口波特率也要跟着改，因为要跟模块"对上口径"。

*/



// 蓝牙模块总管任务接收命令字枚举
typedef enum {
    BT_CMD_POWER_ON = 0,    // 启动蓝牙模块
    BT_CMD_CONNECT,         // 蓝牙连接（事务）
    BT_CMD_DISCONNECT,      // 蓝牙断连（事务）
} BtCmd_t;





/* ==================== 本模块的硬件接线与配置 ====================
   这些是"本模块自己的事"，所以放在本文件内部，不往头文件塞。
   将来若要改成从 BKP 读车机 MAC，也只改这一处。
================================================================ */
#define CAR_BT_ADDR   "40D4,F6,A3AB54"   /* 车机蓝牙 MAC（HC-05 逗号格式） */

/* HC-05 的三个控制脚 ——  根据【实际接线】 */

/* ⚠️★ BT_PWR：这里现在还写着 PA1，但 PA1 是【MPU6050 运动中断】用的脚！
        （Core/Src/gpio.c 把 PA1 配成了 GPIO_MODE_IT_RISING，EXIT1）
        引脚在"输入模式"下，输出驱动是断开的 —— 写它等于没写，
        结果是"蓝牙模块永远上不了电"（不崩，静默失效）。
        → 请把真正接蓝牙电源开关（P-MOSFET 栅极）的那个脚告诉我，我再替掉。
        另外：这个脚还得在 MX_GPIO_Init 里配成推挽输出，否则同样写不动。 */
#define BT_PWR_PORT   GPIOA              /* 蓝牙模块电源控制脚（自定义）（高=上电，低=断电）*/
#define BT_PWR_PIN    GPIO_PIN_1         /* ←★ 待换成真实脚，别用 PA1（和运动中断撞） */

/* ↓↓ 2026-09-26 按你给的接线填好：RST=PB5 / KEY=PB4 / STATE=PB3 ↓↓
      这三个脚本来没在 CubeMX 里配过，初始化补在 Core/Src/gpio.c 的
      USER CODE BEGIN 2 段里（PB4/PB5 输出、PB3 输入）—— 别忘了那一块。 */
#define BT_RST_PORT   GPIOB              /* 蓝牙模块复位脚 */
#define BT_RST_PIN    GPIO_PIN_5
#define KEY_PORT      GPIOB              /* 蓝牙模块AT/透传 切换脚 */
#define KEY_PIN       GPIO_PIN_4
#define STATE_PORT    GPIOB              /* 蓝牙模块连接状态脚（连上变高） */
#define STATE_PIN     GPIO_PIN_3



/* 宏：检查蓝牙管理队列里还有没有排队的消息？有 → 说明有人插队了 */
#define BT_CHECK_ABORT() (uxQueueMessagesWaiting(Queue_Blue) > 0)


#define BT_TX_BUF_LEN 32	// DMA 发送缓冲的最大值
#define BT_RX_BUF_LEN 64	// DMA 接收缓冲的最大值

static uint8_t bt_tx_buf[BT_TX_BUF_LEN];	// DMA 发送缓冲	（存在于内存的堆里）
static uint8_t bt_rx_buf[BT_RX_BUF_LEN];	// DMA 接收缓冲	（存在于内存的堆里）

static volatile uint8_t bt_tx_busy = 0;	// 锁：DMA发送忙标志，防两帧打架


/* 私有函数/变量 声明 */
static void Blue_Do_Power_On(void);
static void Blue_Do_Connect(void); 
static void Blue_Do_Disconnect(void);

static QueueHandle_t Queue_Blue; // 蓝牙总管队列

static void Blue_Send_Req(BtCmd_t cmd);
static int HC05_SendAT(const char *cmd);
static void Blue_Set_Data_Mode(void);
static uint8_t BT_Delay_Abortable(uint32_t total_ms, uint32_t slice_ms);
static void BT_Reset_Pulse(void);   /* ★新加：复位脉冲（切 AT/透传 模式时用）*/

void Blue_Manager(void *argument);



/* ============ 连接过程的参数 ============ */
#define BT_AT_BAUD     38400    /* AT 模式时，MCU 串口的波特率 */
#define BT_DATA_BAUD   9600     /* 数据(透传)模式时，MCU 串口的波特率 */
#define BT_BOOT_MS     1000     /* 模块复位后等它起来的时间(ms) */

#define BT_POLL_TIMES   5      /* 最多轮询 STATE 几次 */
#define BT_POLL_MS      500    /* 两次轮询 STATE 之间隔多久(ms) */

/* ★新加：复位脉冲的宽度 —— RST 拉低保持多久(ms)
   （HC-05 手册要求的复位低电平时间是几十毫秒级，这里给 100ms 留足余量）*/
#define BT_RST_HOLD_MS  100


// 串口的接收和发送调用HAL库的硬件UART1的API函数，并且配合DMA
// 蓝牙的数据帧通过调用硬件串口的接收和发送实现
/* 逻辑：
				硬件串口UART1连接蓝牙外设模块
				AT部分 - 串口给蓝牙模块发送指令，对蓝牙模块进行启动/配置/连接等操作
				透传部分 - 蓝牙模块已经连接后，通过串口直接进行数据的透传
*/


/* 「蓝牙模块状态」变量定义：只有本文件的 Blue_Do_* 函数能写，外部只能通过 Blue_Get_State() 读 */
static BtState_t bt_state = BT_OFF;



// 【供外部调用】函数接口：读「蓝牙模块状态」
BtState_t Blue_Get_State(void)
{
    return bt_state;
}


/*函数：给蓝牙模块一个"复位脉冲"（把它重启一次）---------------------------------------
 * 【为什么需要】HC-05 的 AT / 透传 模式是由 KEY 脚的电平决定的，但【只改 KEY 不会生效】——
 *   必须让模块重启一次，模式才真正切过去。所以"动 KEY 脚 + 复位脉冲"永远是成套出现的。
 *
 * 【做什么】只做脉冲本身：
 *       ① 拉低 RST（按住复位）
 *       ② 保持 BT_RST_HOLD_MS
 *       ③ 拉高 RST（松开，模块开始启动）
 *
 * ★ 等模块启动【不在这里等】：两个调用点后面紧跟着各自需要的等待
 *   （第 2 步用 BT_Delay_Abortable(BT_BOOT_MS,100) —— 那个能响应"被中止"；
 *     而复位脉冲这段是硬时序，不该被中途打断，所以这里用普通 vTaskDelay）。
 *
 * 【极性】按常见接法写的是【低电平复位】：拉低 = 复位，拉高 = 正常工作。
 *   ⚠️ 如果你的板子 RST 是高电平复位，把下面两句的 GPIO_PIN_RESET / GPIO_PIN_SET 对调。
 *
 * 【调用上下文】只在蓝牙总管任务里调（函数里有 vTaskDelay，中断里不能用）。
 *
 * 【硬件前提】这三个脚（PB5/PB4/PB3）是 2026-09-26 按实际接线填的；
 *   它们原来没在 CubeMX 里配过，初始化补在 Core/Src/gpio.c 的 USER CODE BEGIN 2 段。
 *   注意 PB3/PB4 本来是 JTAG 的 JTDO/NJTRST —— 本工程 SYS→Debug 选的是 Serial Wire
 *   （stm32f1xx_hal_msp.c 里调了 __HAL_AFIO_REMAP_SWJ_NOJTAG()），
 *   所以可以当普通 GPIO 用；代价是【只能 SWD 调试，不能用 JTAG】。 */
static void BT_Reset_Pulse(void)
{
    HAL_GPIO_WritePin(BT_RST_PORT, BT_RST_PIN, GPIO_PIN_RESET);   /* ① 按住复位 */
    vTaskDelay(pdMS_TO_TICKS(BT_RST_HOLD_MS));                    /* ② 保持一会儿 */
    HAL_GPIO_WritePin(BT_RST_PORT, BT_RST_PIN, GPIO_PIN_SET);     /* ③ 松开，模块开始启动 */
}




/* ---- 蓝牙总管队列配置 ---- */
#define BT_QUEUE_LEN     4      /* 队列深度：同时最多积压几条请求 */
/* ★改：128*4 → 128*3 —— 堆只有 10KB，收一档腾地方（snprintf 确实吃栈，
        所以只收一档、留着 1536 字节；最终按栈水位定案）。 */
#define BT_MGR_STACK     128*3  /* 总管任务的栈（snprintf 吃栈，给宽点） */

/* ---- 连接事务配置：重试整个连接事务的参数---- */
#define BT_RETRY_TIMES   5      /* 连接失败后，最多再整体重试几次 */
#define BT_RETRY_GAP_MS  300    /* 两次重试之间隔多久(ms) */


/*函数：蓝牙模块初始化（在 My_Main 里调用一次）------------------------------------------*/
/* 【用途】把"建队列 + 建总管任务"收在模块内部 —— 外面只需要调这一个函数，
          外部不需要知道有个蓝牙总管队列、也不需要知道有个蓝牙总管任务。
   【为什么收在模块里】因为 Queue_Blue 是 static（外部看不见）。
          若让 My_Main 去建队列，就得把它改成 extern —— 那封装就白做了。
   【调用位置】My_Main 里，和其它模块的初始化放一起。只调一次。 */
void Blue_Init(void)
{
    /* #1. 建蓝牙总管队列 */
    Queue_Blue = xQueueCreate(BT_QUEUE_LEN, sizeof(BtCmd_t));

    /* #2. 建蓝牙总管任务
          【常驻】：创建后就一直阻塞在队列上，永远不挂起、不删除，
          所以 【不需要任务句柄】。 */
    xTaskCreate(Blue_Manager, "Blue_Manager", BT_MGR_STACK, NULL,
                (osPriority_t)osPriorityNormal - 1, NULL);
    /* 优先级与 页面总管 / 闹钟管理 / 低功耗消费 一致*/
}
/*---------------------------------------------------------------------------------函数：蓝牙模块初始化*/



/*辅助函数：把一条请求塞进蓝牙总管队列------------------------------------------------------------------------------------*/
/* 说明：对外请求函数都走这里 —— "发队列"这个动作只有一处实现。 */
static void Blue_Send_Req(BtCmd_t cmd)
{
    xQueueSend(Queue_Blue, &cmd, 0);   /* 不等待：塞不进就算了（深度4已够） */
}
/*------------------------------------------------------------------------------------辅助函数：把一条请求塞进蓝牙总管队列*/


/*函数：请求给蓝牙模块上电【异步：扔给总管任务就返回】-----------------------------------*/
/* 【用途】让总管去执行"上电"事务。
   【用法】Blue_Request_Power_On();
   【说明】本函数只管"把请求排进队列"，真正上电是总管任务的事。
          调用后立刻返回，不阻塞。
          ⚠️ 调用方要先看一眼 Blue_Get_State()，不该发的别发（只有在没上电状态才可以发）。 */
void Blue_Request_Power_On(void)
{ 
    /* 保护：只有在没上电状态才执行 */
    if(Blue_Get_State() == BT_OFF)
    {
        Blue_Send_Req(BT_CMD_POWER_ON);
    }
}
/*------------------------------------------------------------------------------------函数：请求给蓝牙模块上电*/


/*函数：请求连接蓝牙【异步：失败由总管自动重试、回滚】-----------------------------------*/
/* 【用途】让总管去执行"连接"事务（含自动重试）。
   【用法】Blue_Request_Connect();
   【说明】调用后立刻返回。连接结果通过【观察】Blue_Get_State() 得知：
             BT_CONNECTING → 连接中
             BT_CONNECTED  → 连上了
             BT_FAILED     → 试过了没成（可以再请求一次）
             BT_IDLE       → 被中止了（有更要紧的请求插队）
          ⚠️ 调用方要先看一眼状态：已经在 BT_CONNECTING 就别重复发。 */
void Blue_Request_Connect(void)
{
    BtState_t s = Blue_Get_State();     /* 只读一次，存起来判断（避免读两遍不一致）*/

    /* 只有"已上电、且没在连"才发。其余三个状态都不该发：
         BT_OFF        没上电，连不了
         BT_CONNECTING 已经在连了，再发会被当成插队然后中止掉当前连接然后重来（白费5秒）
         BT_CONNECTED  已经连上了，不用再连 */
    if(s == BT_IDLE || s == BT_FAILED)
    {
        Blue_Send_Req(BT_CMD_CONNECT);
    }
}
/*------------------------------------------------------------------------------------函数：请求连接蓝牙*/



/*函数：请求断开蓝牙 + 断电【异步】------------------------------------------------------*/
/* 【用途】让总管去执行"断开"事务。
   【用法】Blue_Request_Disconnect();
   【说明】调用后立刻返回。断开完成后 Blue_Get_State() 会变成 BT_OFF。 */
void Blue_Request_Disconnect(void)
{
    /* 保护：只有"已上电"才需要断开 */
    if(Blue_Get_State() != BT_OFF)
    {
        Blue_Send_Req(BT_CMD_DISCONNECT);
    }
}
/*------------------------------------------------------------------------------------函数：请求断开蓝牙 + 断电*/





/*蓝牙总管任务---------------------------------------------------------------------------------*/
/*
   整个蓝牙模块的"事务执行者"。
   常驻：开机就创建，一直阻塞在队列上等请求（零 CPU 占用）。
   它只认识 HC-05 这个硬件，不认识任何业务。
*/
void Blue_Manager(void *argument)
{
    BtCmd_t req;    // 蓝牙总管队列接收到的信息所存放的变量
    uint8_t retry;  // 连接事务所用的连接重试的次数
    for(;;)
    {
         /* 常驻：无限阻塞在队列接收信息上，零 CPU 占用 */
        if(xQueueReceive(Queue_Blue, &req, portMAX_DELAY) == pdPASS)
        {
            switch(req)
            {
                /* ========== 上电（事务） ========== */
                case BT_CMD_POWER_ON :
                    Blue_Do_Power_On();
                    break;

                /* ========== 连接（事务 + 自动重试） ==========
                   判断依据全部是【客观事实】：
                     · bt_state的值                   —— 连上了没有
                     · 蓝牙管理状态队列是否有信息      —— 有人插队没有
                   不依赖任何"过程记录"。                                  */
                case BT_CMD_CONNECT :
                    for(retry = 0; retry < BT_RETRY_TIMES; retry++)
                    {
                        Blue_Do_Connect();                  /* 跑一次完整连接事务 */

                        if(bt_state == BT_CONNECTED)    /* 现实：连上了 → 收工 */
                        {
                            break;
                        }
                        if(BT_CHECK_ABORT())         /* 事实：有人插队 → 让路 */
                        {
                            break;
                        }

                        /* 既没连上、也没人插队 → 歇一下，再来一次 */
                        vTaskDelay(pdMS_TO_TICKS(BT_RETRY_GAP_MS));
                    }
                    break;

                /* ========== 断开（事务） ========== */
                case BT_CMD_DISCONNECT :
                    Blue_Do_Disconnect();
                    break;

                default:
                    break;
            }
        }
    }
}

/*---------------------------------------------------------------------------------蓝牙总管任务*/






/*操作函数：蓝牙模块发送一串数据（非阻塞：DMA 后台发送）----------------------------------------------------------------*/
/* 
   参数：【传入】buf - 要发的数据首地址
         【传入】len - 字节数（必须 ≤ BT_TX_BUF_LEN）
   返回：1 = 已交给 DMA 发送   0 = 没发出去（未连接 / DMA忙 / 长度非法）
   说明：本函数只负责"发一串字节"，不知道这串字节是什么含义。
        多久发一次、发什么内容，都是调用方的事。 
*/
int Blue_Send(const uint8_t *buf, uint8_t len)
{
    /* #1. 没连上 → 不发 */
    if(bt_state != BT_CONNECTED)  return 0;    /* 只有"已连接"才发得出去 */

   /* #2. 上一帧还在发（DMA 一次只能搬一帧）→ 本帧发不出去，如实返回 0
       调用方自行决定如何处理这个 0（丢弃 / 重试 / 排队…） */
    /* ★★改（2026-09-27）：不要只信 bt_tx_busy ✗ —— 它靠"发送完成回调"来清，
       而那个回调要【DMA(Ch4) + USART1 两个中断一路走通】才会被调用 ✗。
       任何一环没接上、或中途被重启串口打断（`HAL_UART_Init` 会打断 DMA ✗），
       这个标志就会【永远卡在 1】→ 之后每一帧都被这一行丢掉 ✗✗。
       实测症状：开始遥控后只有第 1 帧发得出去，之后全哑 ✗；
       而"停止"那条路因为带重试(5次×20ms)+最后等30ms，偶尔能撞上锁是 0 的时刻，
       反而发得出去 —— 看起来就像"按停止才发一帧" ✗✗

       ★ 所以这里【同时问硬件】：UART 的 TC 标志 = "数据寄存器空了、移位寄存器也空了"
         —— 真正"吹哨"的是它 ✓（这一点你们笔记里也记过 ✓）。
           硬件说发完了 → 那把锁是假的，解开继续用 ✓
           硬件也说还在发 → 才是真的丢这一帧 ✓ */
    if(bt_tx_busy)
    {
        if(__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET)
        {
            return 0;
        }
        bt_tx_busy = 0;     /* 硬件说已经发完了 → 锁是假的，解开 ✓ */
    }

    /* #3. 长度防越界 */
    if(len == 0 || len > BT_TX_BUF_LEN)   return 0;

    /* #4. 拷进本模块自己的 DMA 缓冲
           注意：必须把 buf 拷到 bt_tx_buf上！不能直接发调用方的 buf ，
		   因为 DMA 是异步的（即通知 DMA 去发，CPU 不等它发完就走了，DMA 后台自己去发），本函数返回后调用方那块 buf（可能是栈上的局部变量）就没了 */
    memcpy(bt_tx_buf, buf, len);

    /* #5. 占锁 + 启动 DMA，然后立即返回（CPU 不等它发完） */
    bt_tx_busy = 1;
    if(HAL_UART_Transmit_DMA(&huart1, bt_tx_buf, len) != HAL_OK)
    {
        bt_tx_busy = 0;     /* 没启动成功 → 立刻解锁，不然就锁死了 */
        return 0;
    }

    return 1;
}
/*----------------------------------------------------------------操作函数：蓝牙模块发送一串数据（非阻塞：DMA 后台发送）*/




/* ============================================================
 * 辅助函数：HC05_SendAT —— 发一条 AT 指令，并等模块回 "OK"
 * ------------------------------------------------------------
 * 【用途】
 *   和 HC-05 "对话"的唯一入口。AT 指令是 HC-05 的配置语言
 *   （改角色、绑 MAC、改波特率…），本函数负责
 *   "发出去 → 把回包收回来 → 判断成没成"这一整套。
 *
 * 【怎么用】
 *   if(!HC05_SendAT("AT+ROLE=1"))  { 失败处理 }
 *   注意：指令字符串【不要】自己加 "\r\n"，本函数会补——
 *        HC-05 要求每条 AT 指令以回车换行结束。
 *
 * 【调用前提】（三条都必须满足）
 *   ① 必须在【任务上下文】调用（内部是阻塞式收发，会占着 CPU 等）
 *   ② 调用前已经把模块切到 AT 模式、且 MCU 串口波特率与模块一致
 *      （这两件事是 Blue_Do_Connect 的步骤1、2 干的）
 *   ③ 调用期间【没有 DMA 发送在跑】——本函数用阻塞式收发，
 *      和 DMA 同时操作同一个 UART 会打架
 *
 * 【返回】
 *   1 = 模块回了 "OK"      0 = 发送失败 / 超时 / 没收到 OK
 * ============================================================ */
static int HC05_SendAT(const char *cmd)
{
      uint8_t tx[32];
      uint8_t rx[16];
      int i;
      int len = snprintf((char*)tx, sizeof(tx), "%s\r\n", cmd);

      /* ① 组包。snprintf 自带防溢出；len 非法说明指令太长被截断了 */
      if(len <= 0 || len >= (int)sizeof(tx))   return 0;

      /* ② 阻塞发送，超时 100ms */
      if(HAL_UART_Transmit(&huart1, tx, (uint16_t)len, 100) != HAL_OK)  return 0;

      /* ③ 阻塞收 4 字节，超时 200ms
            为什么是 4？—— HC-05 对 AT 指令的正常回包是 "OK\r\n"，正好 4 字节。
            先 memset 清零：万一模块没回够，缓冲里不能是上次的残留。 */
      memset(rx, 0, sizeof(rx));
      if(HAL_UART_Receive(&huart1, rx, 4, 200) != HAL_OK)  return 0;

      /* ④ 判断这 4 个字节里有没有 "OK"
            ★ 这里【绝对不能】用 strstr！
              rx 是 uint8_t 数组（原始字节），不以 '\0' 结尾 —— 它不是 C 字符串。
              strstr 会一路往缓冲区后面扫，越过 rx[15] 继续读栈上的垃圾，
              既可能【越界读】，也可能碰巧扫到别处的 "OK" 而【误判成功】。
              所以手工逐字节比较。 */
      for(i = 0; i < 3; i++)
      {
              if(rx[i] == 'O' && rx[i+1] == 'K')  return 1;
      }
      return 0;
}





/*HAL库的“串口发送完成”中断回调函数----------------------------------------------------------------*/
// 「发送数据寄存器（TDR/DR）」为空 且 「移位寄存器」也为空 → 硬件置位 TC
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	// 串口1 发送完成：
	if(huart->Instance == USART1)
	{
		bt_tx_busy = 0;	// 解除DMA的锁
	}
}

/*----------------------------------------------------------------HAL库的“串口发送完成”中断回调函数*/
	



/* ============================================================
 * 工具：把蓝牙模块现在的【静态状态】摆成"透传模式该有的样子"
 * ------------------------------------------------------------
 * 做三件事（全部是【幂等设置】，做几次都一样）：
 *   ① KEY 拉低        —— 顺便为"下次复位/上电"预约了数据模式
 *   ② 清 DMA 锁       —— 串口马上要重 Init，之前那次传输作废
 *   ③ MCU 串口切回数据波特
 *
 * 【不做什么】不复位模块、不等 1 秒、没有副作用。
 *   所以【可以随便调】—— 什么时候调都安全。
 * ============================================================ */
static void Blue_Set_Data_Mode(void)
{
    HAL_GPIO_WritePin(KEY_PORT, KEY_PIN, GPIO_PIN_RESET);   // #1. KEY 拉低 
    bt_tx_busy = 0;                                         // #2. 清 DMA 锁 
    huart1.Init.BaudRate = BT_DATA_BAUD;                    // #3. 串口波特率切回 
    HAL_UART_Init(&huart1);                                 // #4. 重启串口
}


/*辅助函数：状态机内用的插入「 检查有没被中止（蓝牙总管队列有没收到新信息） 」的阻塞延时 —— 把长延时切成小片，每片之间检查有没有新请求
  【传入参数】uint32_t total_ms - 总共的阻塞延时时间
             uint32_t slice_ms - 检查被中止的间隔
  【返回】1 = 被中止（有人插队）   0 = 正常等完了 
  */
static uint8_t BT_Delay_Abortable(uint32_t total_ms, uint32_t slice_ms)
{
    uint32_t waited = 0;
    while(waited < total_ms)
    {
        if(BT_CHECK_ABORT())  return 1;              /* 检查到被中止（任务收到新的信息，本处理被插队），不等了，直接跳出 */
        vTaskDelay(pdMS_TO_TICKS(slice_ms));
        waited += slice_ms;
    }
    return 0;
}







/* ============================================================
 * 事务：蓝牙连接（状态机） - Blue_Do_Connect
 * ------------------------------------------------------------

Blue_Do_Connect 要走 6 步，任何一步都可能失败：

┌───────┬─────────────────────────────┬────────────────────────────┐
│ 步骤  │           干什么            │           为什么            │
├───────┼─────────────────────────────┼────────────────────────────┤
│ 步骤1 │ MCU 串口 切 38400            │ 准备和"AT 模式"的模块对上   │
├───────┼─────────────────────────────┼────────────────────────────┤
│ 步骤2 │ KEY 拉高 + 复位 + 等 1s      │ 让模块进 AT 模式            │
├───────┼─────────────────────────────┼────────────────────────────┤
│ 步骤3 │ 发三条 AT                   │ 配置                        │
├───────┼─────────────────────────────┼────────────────────────────┤
│ 步骤4 │ KEY 拉低 + AT+RESET + 等 1s │ 让模块切回数据模式           │
├───────┼─────────────────────────────┼────────────────────────────┤
│ 步骤5 │ MCU 串口 切回 9600           │ 准备和"数据模式"的模块对上   │
├───────┼─────────────────────────────┼────────────────────────────┤
│ 步骤6 │ 轮询检查 STATE 引脚          │ 最终检查连接成功没有         │
└───────┴─────────────────────────────┴────────────────────────────┘
连接的步骤中，可能出现三种状况：1. 成功		2. 失败（要重试）	3. 被中止（又更要紧的事，不能重试）
- 失败：由状态机里的操作出现失败时候置位
- 被中止：由步骤中进行一次检查蓝牙管理队列里有没有新信息时候决定是否置位（检查宏定义在上面）


如果失败在步骤 1 ~ 4 之间，模块就停在"半路"：
- 模块还在 AT 模式（KEY 脚拉着高）
- MCU 串口可能还在 38400

失败处理：就是把这个收拾回原样，具体就三件事：
1. KEY 拉低 + 复位   → 让模块回到"透传模式"
2. 串口切回数据波特   → 让 MCU 能和模块正常传数据
3. 状态置成"失败"

HC-05 有一个 STATE 引脚，它是模块给外界的"硬件连接指示灯"：
┌──────────┬──────────────────────────────────┐
│ 引脚电平  │               含义               │
├──────────┼──────────────────────────────────┤
│ 低       │ 没连上（没有配对成功的远端设备）    │
├──────────┼──────────────────────────────────┤
│ 高       │ 已连上（和对面的蓝牙链路建立了）    │
└──────────┴──────────────────────────────────┘

📌因为正常流程走到最后，再进行一次「 失败处理 」是无影响的（只不过重复而已），
所以整个连接状态机机制是，正常走到最后，进行一次「 失败处理 」，如果中途失败，就直接进入「 失败处理 」。

*/

/* 枚举类型：连接流程的状态 */
typedef enum {
    CONN_OK = 0,      /* 流程正常推进中 */
    CONN_FAIL,        /* 流程中途失败了 */
    CONN_ABORT,       /* 流程中途被新请求打断 */
} ConnFlow_t;


void Blue_Do_Connect(void)
{
    uint8_t poll_cnt = 0;				   // 最终轮询蓝牙连接的次数（函数局部变量）：等 STATE 时，已经看了几次

    ConnFlow_t flow = CONN_OK;  // （函数局部变量）本次连接的流程状态变量

    bt_state = BT_CONNECTING;	// 给蓝牙状态置位：正在连接

    /* ---------- 事务主体：每一步之间检查"有没有失败或者被中止" ---------- */

    /* ---------- 步骤1：MCU 串口切到 AT 模式波特 ---------- */
    huart1.Init.BaudRate = BT_AT_BAUD;	    // MCU 串口换波特率
    if(HAL_UART_Init(&huart1) != HAL_OK)	// MCU 串口重启（用新波特率）
	{
		flow = CONN_FAIL;	// 失败的话就记失败
	}

	/* ---------- 步骤2：KEY 拉高 + 复位 → 让模块进 AT 模式 ---------- */
    if(flow == CONN_OK)
    {
        HAL_GPIO_WritePin(KEY_PORT, KEY_PIN, GPIO_PIN_SET);	// 拉高 KEY 脚
        BT_Reset_Pulse();									// 重启蓝牙模块，进入 AT 模式
		// 不会失败，不用记失败
        if(BT_Delay_Abortable(BT_BOOT_MS, 100))   // 阻塞等模块起来（任务挂起，不占 CPU），阻塞分 10 片，每片 100ms，每 100ms检测有没有“被中止” 
        {
            flow = CONN_ABORT;           // ← 置“被中止”
        }
    }

	/* ---------- 步骤3：发三条 AT 配置 ----------
    每行读作："只要还没出事，就发这条；没回 OK 就记失败" */
    if(flow == CONN_OK && !HC05_SendAT("AT+ROLE=1"))	//1 = 主机，主动去连车机
	{
		flow = CONN_FAIL; // 若失败，记流程出现失败
	}
    
	if(flow == CONN_OK && !HC05_SendAT("AT+BIND=" CAR_BT_ADDR)) 	// 绑要连接的 MAC（逗号格式）
	{
		flow = CONN_FAIL; // 若失败，记流程出现失败
	}
    
	if(flow == CONN_OK && !HC05_SendAT("AT+UART=9600,0,0"))	// 数据波特（这个指的是蓝牙收发的Baud率）设 9600，存进 NVM
	{
		flow = CONN_FAIL; // 若失败，记流程出现失败
	}

    /* ---------- 步骤4：KEY 拉低 + AT+RESET → 切回透传模式 ---------- */
    if(flow == CONN_OK)
    {
        HAL_GPIO_WritePin(KEY_PORT, KEY_PIN, GPIO_PIN_RESET);	// 拉低 KEY 脚
        if(!HC05_SendAT("AT+RESET"))	// 重启蓝牙模块：通过发 AT 指令的方式对重启蓝牙模块，进入透传模式
		{
			flow = CONN_FAIL;		// 若失败，记流程出现失败
		}
    }
    
	if(flow == CONN_OK)
    {
        if(BT_Delay_Abortable(BT_BOOT_MS, 100))   //  阻塞等待重启完成（任务挂起，不占 CPU），阻塞分 10 片，每片 100ms，每 100ms检测有没有“被中止” 
        {
            flow = CONN_ABORT;           // 记流程被中止
        }
    }

	/* ---------- 步骤5：MCU 串口切回数据波特 ---------- */
    if(flow == CONN_OK)
    {
        huart1.Init.BaudRate = BT_DATA_BAUD;	// 改 MCU 串口波特率
        if(HAL_UART_Init(&huart1) != HAL_OK)	// MCU 串口重启（用新波特率）
		{
			flow = CONN_FAIL;	// 若失败，记流程出现失败
		}
    }

	 /* ---------- 步骤6：轮询 STATE 引脚，等"已连接" ---------- */
    if(flow == CONN_OK)
    {
        for(poll_cnt = 0; poll_cnt < BT_POLL_TIMES; poll_cnt++)   // 按轮询间隔来检查 STATE 引脚看有没有连上（STATE引脚的用法在上面有写）
        {
            if(HAL_GPIO_ReadPin(STATE_PORT, STATE_PIN) == GPIO_PIN_SET)
            {
                break;                                 /* 连上了，跳出 */
            }
            if(BT_CHECK_ABORT())
            {
                flow = CONN_ABORT;                   /* 检查到有人插队，记流程被中止，跳出本 for 循环，走到下面的 if 判断是哪种退出再收尾 */
                break;
            }

			vTaskDelay(pdMS_TO_TICKS(BT_POLL_MS));      // BT_POLL_MS ：轮询间隔
        }

        /* 判断是哪种退出 */
        if(flow == CONN_OK && poll_cnt >= BT_POLL_TIMES)
        {
            flow = CONN_FAIL;        /* 是轮询用完还的没连上，记流程出现失败，而不是被中止 */
        }

    }

        /* ---------- 统一收尾：成功 / 失败 / 被中止，三条路都走这里 ---------- */
        /* 善后：如果卡在 AT 模式，光拉 KEY 不够（模式要复位才生效），
       得真的把它复位回数据模式。
       ★ 只在 KEY 还高时做 —— 成功路径上模块已在数据模式，
         复位会把刚建立的连接断掉。 */
    if(HAL_GPIO_ReadPin(KEY_PORT, KEY_PIN) == GPIO_PIN_SET) // 读取 KEY 脚，看蓝牙模块是什么模式（透传模式 / AT模式）
    {
        HAL_GPIO_WritePin(KEY_PORT, KEY_PIN, GPIO_PIN_RESET);   // 拉低 KEY 脚
        BT_Reset_Pulse();   // 重启蓝牙模块，进入透传模式
        vTaskDelay(pdMS_TO_TICKS(BT_BOOT_MS));  // 等待蓝牙模块重启
    }
    Blue_Set_Data_Mode();          /* 摆好静态状态（幂等，无害）*/

    /* 状态以【硬件现实】为准 —— 引脚永远是最准的 */
    // 注意：最终只通过判断 STATE 引脚来判断有没有连上，
    //       而如果通过 STATE 引脚发现没有连上，再来根据 flow 判断是为什么没连上：#1. 失败    #2. 还没连上就被中止
    if(HAL_GPIO_ReadPin(STATE_PORT, STATE_PIN) == GPIO_PIN_SET) // 通过检查 STATE 引脚看现实有没有连上
    {
        bt_state = BT_CONNECTED;       /* 现实：连上了（不管前面 flow 是啥）*/
    }
    else    // 检查 STATE 引脚发现现实没有连上，再根据 flow 看是哪种没连上
    {
        // 根据 flow 去看是哪种没有连上：#1. 失败    #2. 还没连上就被中止
        // 这里“还没连上就被中止”不用担心说中止后突然连上没被检查到，因为上面最终根据 STATE 引脚进行最终现实判断
        bt_state = (flow == CONN_ABORT) ? BT_IDLE : BT_FAILED;
    }


}	


/* ============================================================
 * 事务：断开蓝牙连接
 * ------------------------------------------------------------
 * 做法：直接给模块断电 —— 模块停止工作，链路终止。
 *       （不能"复位到数据模式"：那样它作为主机会自动重连，
 *        等于没断开。）
 *
 * 时长：极短（拉两个引脚），无长等待 → 【不需要可中止】
 * ============================================================ */
static void Blue_Do_Disconnect(void)
{
    /* #1. 状态先置掉：让 Blue_Send() 立刻停止收新帧
          （断开过程中不该再有数据往外发） */
    bt_state = BT_OFF;

    /* #2. 收尾：KEY 拉低 + MCU 串口切回数据波特
          ★ 必须在【断电之前】做！ */
    Blue_Set_Data_Mode(); 

    /* #3. 断电：拉低模块电源控制脚 */
    HAL_GPIO_WritePin(BT_PWR_PORT, BT_PWR_PIN, GPIO_PIN_RESET);
}




/* ============================================================
 * 事务：给蓝牙模块上电
 * ------------------------------------------------------------
 * 做法：摆好 KEY 脚电平（保持 KEY 脚是低电平） → 拉高电源脚  ： 这样启动就是透传模式，而非 AT 模式
 *
 * 【不用等】模块启动起来，因为唯一会用到模块的地方是连接流程，
 *   而连接流程的步骤2 就是"复位模块 + 等 1 秒"——
 *   那时候模块才真正需要就绪，在这里等是白等。
 *
 * 时长：极短（拉两个引脚），无长等待 → 【不需要可中止】
 * ============================================================ */
static void Blue_Do_Power_On(void)
{
    /* #1. 先把 KEY 拉低 + MCU 串口切回数据波特
           必须在【上电之前】做：
           因为模块是"上电那一刻看 KEY 电平"（等于说上电那一刻执行了一次“复位”）来决定进哪个模式的：
              KEY 低启动 → 数据模式（我们要的）
              KEY 高启动 → AT 模式（不是我们要的起步状态）
              
           【注意】：之前一直强调 KEY 脚高/低时候复位蓝牙模块，分别进入那两种模式，这里要注意，KEY 脚高/低时候上电（是上电，不是复位），也分别进入两种模式*/
    Blue_Set_Data_Mode(); 

    /* #2. 上电：拉高模块电源控制脚 */
    HAL_GPIO_WritePin(BT_PWR_PORT, BT_PWR_PIN, GPIO_PIN_SET);

    /* #3. 状态：已上电，未连接 */
    bt_state = BT_IDLE;
}



