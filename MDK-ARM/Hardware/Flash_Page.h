#ifndef __FLASH_PAGE_H
#define __FLASH_PAGE_H

#include <stdint.h>


/* ---- 手电筒状态（"整个项目共用"，所以放头文件里给外面读）---- */
/* 【说明】别的地方（比如状态栏、熄屏逻辑）可能也要知道手电筒开着没，
           所以它现在是全局变量，不是本文件私有的。
           以后想更干净的话，可以改成 Flash_IsOn() 这样的接口。 */
extern uint8_t flash_open;      /* 1 = 手电筒开着，0 = 关着 */
extern uint8_t flash_power;     /* 手电筒亮度（目前还没用到，先留着）*/


/*函数：手电筒页任务-----------------------------------------------------------------*/
/* 【用途】给 main.c 的 page_desc[] 注册用（栈建议 128*2），不要直接调它。
   【进入方式】从菜单切到 PAGE_FLASH */
void Flash_Page(void *argument);


#endif
