#ifndef __STEP_COUNTING_H
#define __STEP_COUNTING_H

#include "public.h"     /* axis_info_t / SCREEN_OFF */

/* ============================================================================
 * 计步模块 —— 对外接口（实现全在 step_counting.c）
 * ============================================================================
 * 【本模块对外只有三样东西】
 *      ① Step_Counting_Init()      上电初始化（main.c 的 My_Init 里调一次）
 *      ② step_counting_function()  常驻计步任务（main.c 的 My_Main 里创建）
 *      ③ step_count                当前步数（首页 / 菜单页显示用，只读）
 *
 * 【★ 接入注意】原来 My_Init 里那三行
 *          filter_init();  peak_newvalue_init(&peak);  sample_count = 0;
 *      现在换成一行：
 *          Step_Counting_Init();
 *
 * 【这一轮把接口收了口】原来这些符号都露在外面，现在全收进 .c 里了：
 *      filter_init / peak_newvalue_init / peak / slid / sample_count /
 *      fil_ax / threshold_x..z / aax..aaz / Step_Counting / Step_Counting_for_samples
 *      （其中 Step_Counting_for_samples 和 Step_Counting 函数体一字不差、
 *        而且全工程没人调用，已删除 —— 需要的话从 git 历史里找回来）
 *
 * 【它跟谁配合】
 *      MPU6050 模块 —— 取三轴加速度（总线安全由那个模块自己保证）
 *      public.h 的 pw —— 状态机（熄屏时要把步数记给 if_count）
 *      它自己       —— 采样节拍由本任务用 vTaskDelayUntil 管：每 50ms 一次（20Hz），
 *                      不依赖任何别的任务
 * ============================================================================ */


/*函数：计步模块初始化-----------------------------------------------------------------------*/
/* 【用途】main.c 的 My_Init 里调一次（上电初始化，在调度器起来之前调）。
   【做什么】滤波器历史清零 + 动态阈值的"最大/最小值"摆成哨兵 + 采样计数归零。
             都是"每次上电从头开始学"的动作。 */
void Step_Counting_Init(void);


/*函数：计步任务（常驻）---------------------------------------------------------------------*/
/* 【用途】给 main.c 的 My_Main 的 xTaskCreate 用（栈建议 128*2），不要直接调它。
   【节奏】每 50ms 采一次样（20Hz）。节拍由本任务自己用 vTaskDelayUntil 管，
           不依赖任何别的任务 —— 读一次 MPU 花多久都不影响周期。 */
void step_counting_function(void *argument);


/* ---- 当前步数（只读：写它的只有计步模块内部） ---- */
extern unsigned int step_count;


#endif
