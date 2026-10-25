#ifndef __LIFT_INT_H
#define __LIFT_INT_H

/* ============================================================================
 * 抬腕中断模块（lift interrupt）—— 对外接口（实现全在 lift_int.c）
 * ============================================================================
 * 【两层判断】
 *      第一层（硬件、粗判）：MPU6050 自己的运动中断 → EXTI1(PA1) → 把 MCU 从停机唤醒
 *      第二层（软件、精判）：MPU6050_Gesture_IsWristRaise() → 决定亮不亮屏
 *
 * 【谁调】
 *      main.c 的 My_Init / Resume_After_STOP ：MPU6050_EnableMotionInterrupt()
 *      main.c 的 Task_LowPower（唤醒之后）    ：MPU6050_Gesture_IsWristRaise()
 *      main.c 的 Resume_After_STOP            ：MPU6050_Gesture_ClearInterrupt()
 *
 * 【注意】本模块要直接操作 MPU6050 的寄存器（配运动中断），
 *         所以它和计步 / 遥控解算共用同一条 I2C 总线。
 *         总线安全由【MPU6050 模块内部的互斥锁】保证 —— 本模块不用自己加锁，
 *         别的模块也不用知道本模块的存在。
 *
 * 【这一轮收口】原来头文件里那个 `extern uint8_t text;` 收掉了：
 *         text 现在只是 .c 里的一个调试观察点，不对外。
 * ============================================================================ */


/*函数：配置 MPU6050 的运动中断-----------------------------------------------------------*/
/* 【用途】main.c 的 My_Init 和 Resume_After_STOP 里各调一次（复位后要重新配）。
   【做什么】写 4 个寄存器：阈值 MOT_THR / 持续时间 MOT_DUR /
             INT 引脚行为 INT_PIN_CFG / 使能哪个中断 INT_ENABLE，
             最后读一次 INT_STATUS 清掉上电残留的中断标志。 */
void MPU6050_EnableMotionInterrupt(void);


/*函数：判断"这次是不是真的抬腕"----------------------------------------------------------*/
/* 【用途】被运动中断唤醒之后，由 Task_LowPower 调用（内部最多阻塞约 100ms）。
   【返回】1 = 检测到抬腕（该亮屏）
           0 = 不是抬腕（当作误触发，调用方会回到熄屏）
   【说明】两关都过才算：① 角速度上有没有明显的"大动作"
                          ② 动作之后表是不是"水平 + 静止"（真看表的样子） */
uint8_t MPU6050_Gesture_IsWristRaise(void);


/*函数：清除 MPU6050 的中断标志----------------------------------------------------------*/
/* 【用途】main.c 的 Resume_After_STOP 里调（读一次 INT_STATUS 即可清除）。 */
void MPU6050_Gesture_ClearInterrupt(void);


#endif
