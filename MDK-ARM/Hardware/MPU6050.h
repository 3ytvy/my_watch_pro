#ifndef __MPU6050_H
#define __MPU6050_H

#include <stdint.h>

/* ============================================================================
 * MPU6050 对外接口
 * ============================================================================
 * 【本模块对外保证两件事】
 *
 *   ① 【总线安全】模块内部自带互斥锁
 *        谁、什么时候、在哪个任务里调，都可以 —— 不会和别的任务打架。
 *        调用方【不需要】知道总线上还有别人，也【不需要】自己加锁。
 *
 *   ② 【如实报告结果】读操作会告诉你"成没成"
 *        以前 GetData 是 void，读回来一堆 0xFF / 0x00 也没人知道；
 *        现在返回 MPU6050_OK / MPU6050_ERR，调用方可以选择"坏数据不喂给算法"。
 *
 * 【谁在用这个模块】（改接口前先看一眼这里）
 *     计步          step_counting.c   每 50ms 一次 GetData
 *     遥控解算      Gyro_Remote.c     每 10ms 一次 GetData
 *     遥控页面诊断  Gyro_Remote.c     每帧一次 GetID   ← 临时诊断，看完可删
 *     抬腕精判      lift_int.c        唤醒时连读多次 GetData
 *     掉电恢复      main.c            MPU6050_Init / EnableMotionInterrupt
 * ============================================================================ */


/* ---- MPU6050_GetData() / MPU6050_ReadBlock() 的返回值 ---- */
#define MPU6050_OK    0     /* 读成功 */
#define MPU6050_ERR   1     /* 读失败：从机没应答 / 数据明显是坏的。
                               内部已经"救过一次总线 + 重读一次"，仍然不行 */


/* ---- 底层寄存器读写（每次都是"一次完整事务"，内部已加锁）---- */
/* ★改：WriteReg 的返回值也从 void 变成 uint8_t 了（写失败也能知道）——
        上一版我漏改了这里的声明，导致 MPU6050.c 报 #147 declaration is incompatible。 */
uint8_t MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data);
uint8_t MPU6050_ReadReg(uint8_t RegAddress);


/* ---- 初始化 ---- */
/* 【注意】本函数会被调用两次（main.c 的 My_Init 和 Resume_After_STOP），
           内部已经处理"互斥锁只创建一次"，重复调用是安全的。
   【注意】里面有 HAL_Delay(100)，不要在持锁的地方调它。 */
void MPU6050_Init(void);


/* ---- 读 WHO_AM_I（0x68 = 十进制 104 为正常）---- */
uint8_t MPU6050_GetID(void);


/* ---- ★ 临时体检：最原始的读（绕开所有判断逻辑，只做"发出去、读回来"）---- */
/* 【用途】定位"到底是不应硬件、还是我的判断逻辑错了"。详见 .c 里的说明。
   【结果放在】g_mpu_raw_ack / g_mpu_raw_data / g_mpu_raw_reg 三个全局变量里。 */
void MPU6050_RawProbe(uint8_t reg);


/* ---- 读一次六轴数据（突发读，一次事务读 14 字节）---- */
/* 【传入】6 个输出参数的地址
   【返回】MPU6050_OK  = 数据有效，6 个参数已写好
           MPU6050_ERR = 读失败，6 个参数【不会】被改写（调用方保留旧值 / 跳过这一拍）
   【说明】14 个字节一次读完：AccX/Y/Z + Temp + GyroX/Y/Z。
           比原来的"12 次单寄存器读"快约 3 倍，而且同一批数据是【同一时刻】的。 */
uint8_t MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                        int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ);


#endif
