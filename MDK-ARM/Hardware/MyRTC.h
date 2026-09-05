#ifndef __MYRTC_H
#define __MYRTC_H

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

AlarmConfig_t g_alarm;
SnoozeState_t snooze;	


#endif
