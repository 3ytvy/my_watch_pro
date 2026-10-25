#ifndef __PAGE_COMMON_H
#define __PAGE_COMMON_H

#include <stdint.h>
#include "public.h"




/* ---- 语义动作：把"按键编号"翻译成"用户想干什么" ---- */
/* 【为什么要翻译】按键编号（1/2/3）是【硬件细节】，
                  而"上一项/下一项/确认"是【业务语义】。
                   分开之后：以后换按键映射，只改 Page_ReadKey() 一处。 */
typedef enum {
    ACT_NONE = 0,       /* 这一轮没有有效按键 */
    ACT_PREV,           /* 上一项 */
    ACT_NEXT,           /* 下一项 */
    ACT_OK,             /* 确认 */
} PageAct_t;


/* ---- 页面公共参数 ---- */
#define PAGE_PERIOD_MS   10     /* 页面任务的循环周期(ms) —— 所有页面统一用它 */



PageAct_t Page_ReadKey(void);



void Page_Goto(PAGE_NUM target);


/*函数：退出插入页（弹栈，回到底下被压住的那一页）------------------------------------*/
/* 【传入参数】无
   【返回】无
   【说明】给【插入型页面】退出时用（响铃页 Alarm_Ring、小恐龙页 Dino_Game）。
           和 Page_Goto 一样先清屏，然后请页面总管弹栈。
   ★ 它【不需要】告诉总管"弹回哪一页" —— 弹回谁由页面栈说了算，
     所以插入页连"我是从哪一页进来的"都不用知道。
   ★ 被压住的那一页恢复运行时，总管会按 page_desc[] 把它的熄屏政策一并摆好。 */
void Page_Pop(void);


#endif
