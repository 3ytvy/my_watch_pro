#ifndef __HOME_PAGE_H
#define __HOME_PAGE_H


/*函数：首页任务----------------------------------------------------------------------*/
/* 【用途】给 main.c 的 page_desc[] 注册用（栈建议 128*2），不要直接调它。
   【进入方式】开机第一页（main.c 的 My_Main() 里 My_Send_Task_Queue(PAGE_HOME)），
              以及从菜单/设置页按"返回"。
   【它是什么】待机页：大号时间 + 日期 + 星期 + 步数 + 电量，
              底部两个图标【菜单】【设置】选一个进去。
   【唯一特性】它是【唯一允许自动熄屏】的页面（page_desc[PAGE_HOME].keep_on = 0）
              —— 别的页面都在用着，熄屏会打断用户；首页本来就是待机页。 */
void Home_Page(void *argument);


#endif
