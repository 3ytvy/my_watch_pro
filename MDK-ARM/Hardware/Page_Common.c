/* ============================================================================
 * 页面公共层 —— 实现
 * ============================================================================ */

#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

#include "public.h"
#include "Key.h"
#include "OLED.h"
#include "Page_Common.h"


/* 外部依赖：给页面总管队列发信息（都定义在 main.c）
   —— 切页/压栈走 My_Send_Task_Queue，弹栈走 My_Send_Pop（Page_Pop 要用）*/
extern void My_Send_Task_Queue(PAGE_NUM target_page);
extern void My_Send_Pop(void);


/*函数：读一次按键，翻译成"语义动作"-------------------------------------------------*/
/* 【传入参数】无
   【返回】
        ACT_NONE  —— 没按键，或者现在是熄屏态
        ACT_PREV  —— 按了"上一项"（Key1）
        ACT_NEXT  —— 按了"下一项"（Key2）
        ACT_OK    —— 按了"确认"  （Key3）
   【说明】它替你做了三件事：
        ① 只有【亮屏态】才响应按键
           熄屏态的按键交给外部中断去唤醒系统，页面这边不该管
        ② 只要读到有效按键，就把亮屏计时清零（说明用户在操作）
        ③ 返回语义动作，调用方按语义处理，不用再碰按键编号
   【注意】调用方如果对按键有【额外条件】（比如"游戏进行中不响应"），
          就自己判断完再调它 —— 本函数不管业务条件。 */
PageAct_t Page_ReadKey(void)
{
    uint8_t key = Key_GetNum();

    /* ① 没有按键，或者现在是"熄屏只跑计步"态 → 本轮没有动作
          （熄屏态的按键由外部中断负责把系统唤醒，页面这边不该管它）*/
    if(key == 0 || pw.now_flag != NORMAL)
    {
        return ACT_NONE;
    }

    /* ② 有操作 → 亮屏计时清零（不然页面刚响应完按键就被判"无操作"熄屏了）*/
    pw.time_count_ms = 0;
    pw.time_count_s  = 0;

    /* ③ 按键编号 → 语  义动作 */
    if(key == 1)  return ACT_PREV;
    if(key == 2)  return ACT_NEXT;
    if(key == 3)  return ACT_OK;

    return ACT_NONE;
}




/*函数：切到另一页（把"离开本页"的固定动作打包）--------------------------------------*/
/* 【传入参数】
        PAGE_NUM target —— 要去的页面
   【返回】无
   【说明】它做两件事：
        ① 清屏 —— 让"按下确认"到"新页面画第一帧"之间屏幕是干净的，
                  而不是停在本页的旧画面上
        ② 发切页请求给页面总管（总管会来把本任务删掉或挂起）
   【★ 熄屏政策不在这里设了】
        原来这儿还有一句 `pw.ScreenOff_Permit = ...`。现在那个变量归【页面总管】：
        它在 `current_page = tgt_page` 那个单点上，按 `page_desc[tgt_page].keep_on`
        统一写 —— 切页 / 压栈 / 弹栈三条路通用。
        页面自己也别再碰它（设了也会被总管覆盖，白设）。 */
void Page_Goto(PAGE_NUM target)
{
    /* ① 清屏：让跳转瞬间屏幕干净，不停留本页的旧画面 */
    OLED_Clear();
    OLED_Update();

    /* ② 告诉页面总管"我要去这一页"（总管随后会删掉本任务）*/
    My_Send_Task_Queue(target);
}


/*函数：退出插入页（弹栈）-----------------------------------------------------------*/
void Page_Pop(void)
{
    /* ① 清屏（同 Page_Goto —— 不然本页的画面会残留在被恢复的那一页上面）*/
    OLED_Clear();
    OLED_Update();

    /* ② 请页面总管弹栈：弹回哪一页、那一页的熄屏政策，都由总管按页面栈处理 */
    My_Send_Pop();
}
