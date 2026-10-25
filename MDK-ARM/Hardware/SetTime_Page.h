#ifndef __SETTIME_PAGE_H
#define __SETTIME_PAGE_H


/*函数：日期时间设置页任务-----------------------------------------------------------*/
/* 【用途】给 main.c 的 page_desc[] 注册用（栈建议 128*3），不要直接调它。
   【进入方式】从设置页选"日期时间设置"进来 */
void SetTime_Page(void *argument);


#endif
