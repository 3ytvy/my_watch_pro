#ifndef __PUBLIC_H
#define __PUBLIC_H

#include <stdint.h> 
#include "queue.h"


typedef enum{
	PAGE_HOME   = 1,     // 首页
	PAGE_MENU,           // 菜单
	PAGE_SETTING,        // 设置
	PAGE_SETTIME,        // 时间设置
	PAGE_STOPWATCH,      // 秒表
	PAGE_DINO,           // 小恐龙
	PAGE_FLASH,          // 手电筒
	PAGE_MUSIC,          // 音乐
	PAGE_BLUEREMOTE,     // 蓝牙遥控
	PAGE_ALARM_RING,		 // 闹钟响铃页
	PAGE_ALARM_SET,			 // 闹钟配置页
}PAGE_NUM



#define Car_Blue_ADDR "1234,56,abcdef"





/*定义音乐频率/节拍表-------------------------------------------------------------------------------*/

/*********************************************************
  蜂鸣器通用音调频率表 (单位：Hz)
  C 调：低、中、高 三个八度，共 21 个音
**********************************************************/

// ---------- 低音 ----------
#define L1    262   // 低音 1
#define L2    294   // 低音 2
#define L3    330   // 低音 3
#define L4    349   // 低音 4
#define L5    392   // 低音 5
#define L6    440   // 低音 6
#define L7    494   // 低音 7

// ---------- 中音 ----------
#define M1    523   // 中音 1
#define M2    587   // 中音 2
#define M3    659   // 中音 3
#define M4    698   // 中音 4
#define M5    784   // 中音 5
#define M6    880   // 中音 6
#define M7    988   // 中音 7

// ---------- 高音 ----------
#define H1    1046  // 高音 1
#define H2    1175  // 高音 2
#define H3    1318  // 高音 3
#define H4    1397  // 高音 4
#define H5    1568  // 高音 5
#define H6    1760  // 高音 6
#define H7    1976  // 高音 7

// ---------- 休止符（静音） ----------
#define Pause    0    // 停顿


#define Beat_1      500   // 1拍
#define Beat_Half   250   // 半拍
#define Beat_2     1000   // 2拍

/*-------------------------------------------------------------------------------定义音乐频率/节拍表*/



// ========================
// 全局通用结构体（整个项目都能用）
// ========================
typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
}axis_info_t;


struct ball_coord
{
	int8_t ball_x;
	int8_t ball_y;
};









// 用于给闹钟管理队列的队列消息，用结构体类型（这个结构体大小就固定5字节）
/*
  各命令怎么填这张"表"：
  ┌────────────┬─────────┐
  │    命令    │  cmd    │
  ├────────────┼─────────┤
  │ CMD_SNOOZE │ SNOOZE  │
  ├────────────┼─────────┤
  │ CMD_FIRED  │ FIRED   │
  └────────────┴─────────┘
  ┌────────────┬──────────────┬────────────────────────┬─────────────────────────────────────────────────────────────┐
  │    命令    │     来源     │          含义          │                    Alarm_Manager 做什么                     │
  ├────────────┼──────────────┼────────────────────────┼─────────────────────────────────────────────────────────────┤
  │ CMD_SNOOZE │ 响铃页"贪睡" │ 设一个                 │ SetAlarm_IT(now+分钟) 一次性                                │
  │            │              │ now+分钟的临时闹钟     │                                                             │
  ├────────────┼──────────────┼────────────────────────┼─────────────────────────────────────────────────────────────┤
  │ CMD_FIRED  │ RTC 闹钟 ISR │ 时间到了               │ 切响铃页；按循环类型决定要不要重排（一次性撤防/循环型靠     │
  │            │              │                        │ mask）                                                      │
  └────────────┴──────────────┴────────────────────────┴─────────────────────────────────────────────────────────────┘
*/
// 命令字枚举定义
typedef enum {
    CMD_SNOOZE = 0,
		CMD_FIRED,
}AlarmCmd_t;

// 定义给闹钟管理队列的队列消息的结构体
typedef struct{
	uint8_t cmd;	// 自定义命令字：CMD_APPLY / CMD_FIRED / CMD_SNOOZE
}AlarmMsg_t;










// 闹钟循环类型
typedef enum{
	ALARM_ONCE = 0,		// 一次性
	ALARM_DAILY = 1,	// 每天循环
}AlarmRecur_t;



// 掉电要保存的闹钟基础配置（需进行序列化存进BKP）
typedef struct
{
	uint8_t				enabled;		// 是否使能（0/1） （序列化里用 1 bit 表示，2^1=2）
	uint8_t 			hours;			// 时	0~23 				 （序列化里用 5 bit 表示，2^5=32）
	uint8_t				minutes;		// 分 0~59 				 （序列化里用 6 bit 表示，2^6=64）
	uint8_t				seconds;		// 秒 0~59 				 （序列化里用 6 bit 表示，2^6=64）
	AlarmRecur_t  recur;			// 循环类型				 （序列化里用 1 bit 表示，2^1=2）
}AlarmConfig_t;



// 贪睡闹钟状态
typedef struct
{
	uint8_t active;					// 当前 ALR（闹钟寄存器）挂的是不是“贪睡临时闹钟”
	uint8_t for_recurring;	// 这次贪睡是否针对循环闹钟（0非，1是）
}SnoozeState_t;



#endif
