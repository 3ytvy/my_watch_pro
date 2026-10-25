#ifndef __SETTING_PAGE_H
#define __SETTING_PAGE_H


/*函数：设置页任务-------------------------------------------------------------------*/
/* 【用途】给 main.c 的 page_desc[] 注册用（栈建议 128*2），不要直接调它。
   【进入方式】从首页或菜单切到 PAGE_SETTING */
void Setting_Page(void *argument);


#endif
