/*
 * ============================================================================
 *  Blue_Connect 示例函数（仅作参考，复制进 Blue_Remote.c 时按需改引脚/宏）
 *  作用：把手表端的 HC-05 配成【主机(ROLE=1)】，绑车机 MAC，连上车机。
 * ============================================================================
 *
 *  完整流程（为什么这么走，看每步注释）：
 *
 *   上电时模块默认 KEY=低 → 透传模式(9600)。我们要先"进 AT 模式"才能改配置。
 *   进 AT 模式的关键：KEY 脚在【复位/上电的瞬间】是高电平，模块才会以 AT 模式启动。
 *   （光运行中拉高 KEY 没用，必须复位一下让它重新读 KEY 电平。）
 *
 *   步骤1  MCU 串口波特 → 38400（AT 模式的波特，跟模块对上）
 *   步骤2  KEY 拉高 + 复位模块 → 模块以 AT 模式(38400)重启起来
 *   步骤3  AT 配置：ROLE=1(主机) / BIND(绑车机MAC) / UART(数据波特设9600)
 *   步骤4  KEY 拉低 + AT+RESET → 模块以透传模式(9600)重启
 *   步骤5  MCU 串口波特 → 9600（切回透传波特）
 *   步骤6  轮询 STATE 引脚(高=已连接)，带超时重试
 *
 *   注意：AT 指令必须"发一条 → 等回 OK → 再发下一条"，所以用阻塞式
 *        HC05_SendAT()，不能用 DMA（DMA 一发就返回会叠指令）。
 *        流程里的等待用 osDelay()（任务挂起、让出 CPU），不是 HAL_Delay 自旋。
 * ============================================================================
 */

#include "stm32f1xx_hal.h"
#include "cmsis_os.h"      // osDelay()

/* ---- 下面这些是你要按自己硬件补齐的定义（示例里先用占位符）---- */
#define KEY_PORT     GPIOA
#define KEY_PIN      GPIO_PIN_x        // TODO: 换成接 HC-05 KEY 脚的实际引脚
#define STATE_PORT   GPIOA
#define STATE_PIN    GPIO_PIN_y        // TODO: 换成接 HC-05 STATE 脚的实际引脚（连上变高）
#define CAR_BT_ADDR  "1234,56,789ABC"  // TODO: 换成车机真实 MAC（HC-05 逗号格式 12 位十六进制）

/* 这些在 Blue_Remote.c 里已有，示例里声明为 extern 以便单独阅读 */
extern UART_HandleTypeDef huart1;
extern uint8_t  bt_connect;
extern int HC05_SendAT(const char *cmd);   // 阻塞式发一条 AT，返回 1=成功(收到OK) / 0=失败

/*
 * 模块复位脉冲：让模块重启一次。
 * 你的板上要有"能在运行时复位 HC-05"的手段——通常是：
 *   (a) 模块有复位脚 → 拉一下复位脚；或
 *   (b) 用 MOSFET 控制模块供电 → 断一下电再上电。
 * 只有 KEY 脚、没有复位/断电控制的话，运行时进 AT 模式会卡住（先有鸡还是先有蛋）。
 * 如果你的模块"运行时拉高 KEY 就直接进 AT 模式"（少数固件），这个函数可以为空。
 */
static void BT_Reset_Pulse(void)
{
    /* 复位期间保持 KEY 高，模块重启后才以 AT 模式起来 */
    HAL_GPIO_WritePin(KEY_PORT, KEY_PIN, GPIO_PIN_SET);

    /* === 按需启用下面一种 === */
    /* (a) 有复位脚： */
    // HAL_GPIO_WritePin(BT_RST_PORT, BT_RST_PIN, GPIO_PIN_RESET);
    // osDelay(50);
    // HAL_GPIO_WritePin(BT_RST_PORT, BT_RST_PIN, GPIO_PIN_SET);

    /* (b) 用供电 MOSFET 断电再上电： */
    // HAL_GPIO_WritePin(BT_PWR_PORT, BT_PWR_PIN, GPIO_PIN_RESET);
    // osDelay(50);
    // HAL_GPIO_WritePin(BT_PWR_PORT, BT_PWR_PIN, GPIO_PIN_SET);
}

int Blue_Connect(void)
{
    #define MAX_RETRY 5          // 连不上最多重试几次
    uint8_t retry = 0;

    /* ---------- 步骤1：MCU 串口切到 AT 模式波特 ---------- */
    huart1.Init.BaudRate = 38400;
    HAL_UART_Init(&huart1);

    /* ---------- 步骤2：进 AT 模式 = KEY 高 + 复位模块 ---------- */
    HAL_GPIO_WritePin(KEY_PORT, KEY_PIN, GPIO_PIN_SET);
    BT_Reset_Pulse();            // 模块此刻以 AT 模式(38400)重启
    osDelay(1000);               // 等模块起来（任务挂起，不占 CPU）

    /* ---------- 步骤3：AT 配置（每条都判断返回值）---------- */
    if(!HC05_SendAT("AT+ROLE=1"))           return 0;  // 1 = 主机，主动去连车机
    if(!HC05_SendAT("AT+BIND=" CAR_BT_ADDR)) return 0;  // 绑车机 MAC（逗号格式）
    if(!HC05_SendAT("AT+UART=9600,0,0"))     return 0;  // 数据波特设 9600，存进 NVM

    /* ---------- 步骤4：切回透传 = KEY 拉低 + 复位 ---------- */
    HAL_GPIO_WritePin(KEY_PORT, KEY_PIN, GPIO_PIN_RESET);
    if(!HC05_SendAT("AT+RESET"))            return 0;  // 以透传模式(9600)重启
    osDelay(1000);               // 等重启完成

    /* ---------- 步骤5：MCU 串口切回透传波特 ---------- */
    huart1.Init.BaudRate = 9600;
    HAL_UART_Init(&huart1);

    /* ---------- 步骤6：轮询 STATE 引脚等"已连接"，超时重试 ---------- */
    while(retry < MAX_RETRY)
    {
        if(HAL_GPIO_ReadPin(STATE_PORT, STATE_PIN) == GPIO_PIN_SET)
        {
            bt_connect = 1;      // STATE 变高 = 已连上车机
            return 1;            // 成功
        }
        retry++;
        osDelay(500);            // 没连上，等 500ms 再问
    }

    /* 重试耗尽仍没连上 */
    bt_connect = 0;
    return 0;                    // 失败（上层据此提示用户/不建发送任务）
}
