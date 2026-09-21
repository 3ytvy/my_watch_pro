#ifndef __BLUETOOTH_MODULE_H
#define __BLUETOOTH_MODULE_H

#include <stdint.h>

/*蓝牙模块机制：蓝牙总管任务（配合蓝牙总管队列） + 蓝牙状态 + 蓝牙操作*/

/* ---- 请求（异步：扔给蓝牙总管任务，立刻返回）---- */
void Blue_Request_Power_On(void);      /* 上电 */
void Blue_Request_Connect(void);       /* 请求连接（失败由总管重试、回滚） */
void Blue_Request_Disconnect(void);    /* 断开 + 断电 */

/* ---- 蓝牙状态（同步：随时读）---- */
// 「蓝牙模块状态」的枚举
typedef enum {
    BT_OFF = 0,      /* 没上电（平时状态） */
    BT_IDLE,         /* 已上电，未连接 */
    BT_CONNECTING,   /* 连接中 */
    BT_CONNECTED,    /* 已连接，可发数据 */
    BT_FAILED,       /* 连接失败（模块已回滚到已知状态） */
} BtState_t;

/* ---- 操作（同步：直接调，这是"一次操作"不是"事务"）---- */
void Blue_Init(void);
int Blue_Send(const uint8_t *buf, uint8_t len);   /* 1=已交给DMA  0=未连接/DMA忙 */
BtState_t Blue_Get_State(void); // 【供外部调用】函数接口：读「蓝牙模块状态」







#endif



