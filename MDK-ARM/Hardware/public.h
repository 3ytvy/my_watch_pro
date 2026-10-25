#ifndef __PUBLIC_H
#define __PUBLIC_H

#include "FreeRTOS.h"
#include <stdint.h> 
#include "queue.h"
#include "cmsis_os2.h"



/* ============ 低功耗 / 系统心跳 全局状态 ============
   原先散落在 main.c 与各硬件文件里的一堆标志位，统一收进这一个结构体，
   避免“一堆全局变量 + 乱码注释”看花眼。
   结构体实例 pw 定义在 main.c；其余文件通过本文件的 extern 引用。
   低功耗三态机由 now_flag 表示：
     0 = 亮屏（显示任务 + 计步任务都在跑）
     1 = 熄屏（只有计步任务在跑）
     2 = 进入 STOP 停机
*/
typedef enum{
  NORMAL        = 0,   // 正常状态
  SCREEN_OFF,         // 熄屏态
  STOP,               // STOP态
}now_t; // 当前状态（now_flag）枚举

typedef enum{
  WAKE_FROM_NONE        = 0,   // 无恢复
  WAKE_FROM_SCREEN_OFF,         // 从“熄屏只跑计步”恢复
  WAKE_FROM_STOP,               // 从 STOP 停机恢复
}wake_from; // 唤醒来源枚举

typedef enum{
	WAKE_NONE = 0,  // 无唤醒
	WAKE_MOTION,	// 运动（抬腕）唤醒	
	WAKE_KEY,	    // 按键唤醒	
	WAKE_ALR,	    // 闹钟唤醒
}WakeSource_t; // 唤醒类型标志位枚举


typedef struct {
    uint32_t   Tick;                 // 【数据变量】自定义系统毫秒时钟（每次唤醒后归零）
    uint32_t   time_count_s;         // 【数据变量】 亮屏下持续“无操作+无新步数”的秒数
    uint32_t   time_count_ms;        // 【数据变量】 配合 time_count_s 计数，记录亮屏下持续“无操作+无新步数”的毫秒部分的数值
    now_t      now_flag;             // 【状态标志位】状态机：NORMAL - 正常状态 , SCREEN_OFF - 熄屏态 , STOP - STOP态
    uint8_t    into_screen_off_flag; // 【请求标志位】亮屏无操作一定时间，要进入“熄屏只跑计步”态的请求标志
    wake_from  resume_flag;          // 【请求标志位】恢复方式：1=从熄屏中唤醒恢复 2=从STOP中被唤醒恢复
    uint8_t    wake_source;          // 【标记标志位】唤醒类型标志位：配合resume_flag组成【resume X wake_source】给低功耗消费者判断现在是什么唤醒，然后进入对应处理
    uint8_t    into_stop_flag;       // 【请求标志位】请求进入STOP
    uint8_t    ScreenOnTime;         // 【自定义数据】自定义允许无操作持续亮屏时间
    uint8_t    MCUOnTime;            // 【自定义数据】自定义允许无步数持续运行时间
    uint8_t    key_open_flag;        // 【开关标志位】心跳任务里「是否轮询扫描 3 个主按键」的总开关。  - 1（亮屏/唤醒后）→ 每 1ms 调 Key_Tick() 正常扫键；  - 0（熄屏/STOP 后）→ 停掉轮询，改由按键外部中断（EXTI4/PA4）把系统唤醒。
    uint8_t    ScreenOff_Permit;     // 【开关标志位】1=禁止自动熄屏 0=允许
    uint8_t    if_count;             //  本秒是否有新步数（计步任务置1，每秒清零）
    uint8_t    no_step_count;        // 【数据变量】连续无新步数的秒数
  
    uint8_t    if_open;              // 是否亮屏
} PowerState_t;

extern PowerState_t pw;   // 定义在 main.c



typedef enum{
  PAGE_NONE   = 0,     // 不是任何页面：用于初始化 / 表示"当前无页面"

	PAGE_HOME   = 1,     // 首页
	PAGE_MENU,           // 菜单
	PAGE_SETTING,        // 设置
	PAGE_SETTIME,        // 时间设置
	PAGE_STOPWATCH,      // 秒表
	PAGE_DINO,           // 小恐龙
  PAGE_GAME,           // 游戏选择页
	PAGE_FLASH,          // 手电筒
	PAGE_MUSIC,          // 音乐
	PAGE_ALARM_RING,		 // 闹钟响铃页
	PAGE_ALARM_SET,			 // 闹钟配置页
  PAGE_BT_CONN,        // 蓝牙连接页
  PAGE_GYRO_REMOTE,    // 陀螺仪遥控页

  PAGE_COUNT,          /* ← 纯计数哨兵，不是页面（所以要放到最后！） */
}PAGE_NUM;





// 页面切换命令字
typedef enum {
    PAGE_CMD_SWITCH = 0,   // 切页（替换型）
    PAGE_CMD_PUSH,         // 压栈（插入型，盖在当前页上）
    PAGE_CMD_POP,          // 弹栈（回到被压住的页面）
} PageCmd_t;

// 用于给页面管理队列接收的队列信息的 「 信息结构体 」类型
typedef struct {
    PageCmd_t cmd;
    uint8_t  target_page; 
} PageMsg_t;

// 页面类型枚举
typedef enum{
    PAGE_OVERWRITE = 0,      // 覆盖型页面：删除原有，直接建新页面
    PAGE_INSERT_THEN_RESTORE // 插入型页面：中途插入页面，后续还原原有页面
} PageMode; 

// 页面任务描述结构体
typedef struct {
    TaskFunction_t   fn;           // 页面任务函数
    const char       *name;        // 任务名
    uint16_t         stack;        // 栈大小（字）
    osPriority_t     priority;     // 任务优先级   
    PageMode         page_mode;    // 页面类型（覆盖/插入）
    uint8_t          keep_on;      // 【新加】进这一页后要不要禁止自动熄屏：1=禁止 0=允许
} PageDesc_t;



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
