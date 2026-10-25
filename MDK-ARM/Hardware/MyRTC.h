#ifndef __MYRTC_H
#define __MYRTC_H

#include "public.h"     /* ★改：AlarmConfig_t / SnoozeState_t 定义在这里。
                                   头文件要【自包含】—— 谁用它就自己包含，
                                   不能指望调用方的 include 顺序。 */

extern int MyRTC_Time[];

void MyRTC_Init(void);
void MyRTC_SetTime(void);
void MyRTC_ReadTime(void);

void Change_RTC_Time(uint8_t i,uint8_t flag);

void Alarm_Save(void);
void Alarm_Load(void);

void Snooze_Save(void);
void Snooze_Load(void);

void Alarm_Apply(void);
void Alarm_SetSnooze(uint8_t minutes);

/* ★改：这两个原来写成了"定义"（AlarmConfig_t g_alarm; 不带 extern）——
        头文件被多个 .c 包含时，每个 .c 都会摊上一份定义，靠"公共符号合并"
        才侥幸编过（换个编译器/优化档就可能报重复定义）。
        正确写法：头文件只放 extern，定义留在 MyRTC.c 里。 */
extern AlarmConfig_t g_alarm;   /* 定义在 MyRTC.c（带 {0} 初值那份）*/
extern SnoozeState_t snooze;    /* 定义在 MyRTC.c */



/*函数：读一个"带亚秒"的绝对时间戳（单位：毫秒）-------------------------------------*/
uint32_t MyRTC_NowMs(void);


#endif
