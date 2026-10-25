#ifndef __ALARM_H
#define __ALARM_H

#include "public.h"     /* PAGE_NUM / AlarmCmd_t / AlarmMsg_t */
#include "queue.h"      /* QueueHandle_t */


/* ============================================================================
 * 闹钟模块 —— 对外接口（实现全在 Alarm.c）
 * ============================================================================
 * 【本模块对外只有三样东西】
 *   ① 队列句柄   Queue_Alarm_Manager —— main.c 在 My_Init() 里创建它
 *   ② 三个任务   Alarm_Manager（常驻后台）/ 两个页面任务
 *   ③ （中断回调 HAL_RTC_AlarmAEventCallback 由 HAL 声明，不用在这里写）
 *
 * 【原来这些声明散在 Menu.h 里】Alarm_Set_UI / Alarm_Ring / Alarm_Manager 三行。
 *   现在统一收到这个头文件，Menu.h 里那三行可以删掉了
 *   （两处都写也行 —— 重复声明只要一致就合法，但没必要）。
 * ============================================================================ */


/* ---- 队列句柄（定义在 Alarm.c）---- */
/* 【谁创建】main.c 的 My_Init()： Queue_Alarm_Manager = xQueueCreate(4, sizeof(AlarmMsg_t)); */
extern QueueHandle_t Queue_Alarm_Manager;


/* ---- 任务 ---- */

/*函数：闹钟管理任务（常驻后台）------------------------------------------------------*/
/* 【用途】main.c 的 My_Main() 里 xTaskCreate 创建（优先级 osPriorityNormal - 1），
           开机后一直常驻，阻塞等队列。不要直接调它，也不要再建第二个。
   【它是谁】ALR（RTC 闹钟寄存器）的【唯一写者】：
              收到 CMD_SNOOZE → 设一个 now+5 分钟的临时闹钟
              收到 CMD_FIRED  → 请求切到响铃页（已经在响铃页就只让它接着响）*/
void Alarm_Manager(void *argument);


/*函数：闹钟配置页任务（覆盖型页面）--------------------------------------------------*/
/* 【用途】给 main.c 的 page_desc[] 注册用（栈建议 128*2），不要直接调它。
   【它是什么】7 项：使能 / 时 / 分 / 秒 / 循环 / 保存 / 返回
               —— 前 5 项按确认进入编辑（上/下改数值），保存写回 BKP，返回丢弃本次修改 */
void Alarm_Set_UI(void *argument);


/*函数：响铃页任务（插入型页面）------------------------------------------------------*/
/* 【用途】给 main.c 的 page_desc[] 注册用（栈建议 128*2），不要直接调它。
   【进入方式】不用谁去"进"—— 闹钟到点时由 Alarm_Manager 请求压栈上来。
   【退出方式】按确认 = 关闭闹钟；按其他键 = 贪睡（5 分钟后再响）。两种都自己弹栈。 */
void Alarm_Ring(void *argument);


#endif
