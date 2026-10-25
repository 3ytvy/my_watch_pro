#ifndef __STOPWATCH_PAGE_H
#define __STOPWATCH_PAGE_H


/*函数：秒表页任务-------------------------------------------------------------------*/
/* 【用途】给 main.c 的 page_desc[] 注册用（栈建议 128*3）
   【进入方式】从菜单切到 PAGE_STOPWATCH */
void Stopwatch_Page(void *argument);


#endif
