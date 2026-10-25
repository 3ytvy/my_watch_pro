/* ============================================================================
 * 小恐龙游戏
 * ============================================================================
 *
 * 【分四层】
 *
 *      ┌─────────────────────────────────────────────────────────┐
 *      │ 第一层  游戏数据   位置/分数/状态（全部本文件私有）        │
 *      ├─────────────────────────────────────────────────────────┤
 *      │ 第二层  绘制层     画地面 / 障碍 / 云 / 恐龙 / 分数        │
 *      ├─────────────────────────────────────────────────────────┤
 *      │ 第三层  逻辑层     走一拍（分频）/ 碰撞检测 / 结束画面     │
 *      ├─────────────────────────────────────────────────────────┤
 *      │ 第四层  页面任务   Dino_Game()  ← 读键 → 走一拍 → 画一帧   │
 *      └─────────────────────────────────────────────────────────┘
 *
 *   ★ 本文件对外【只有一个符号】：Dino_Game()。其它全是 static。
 * ============================================================================ */

#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

#include "public.h"
#include "OLED.h"
#include "Page_Common.h"
#include "stdlib.h"
#include "math.h"

#include "Dino_Game.h"


/* ############################################################################
 * #  第一层 · 游戏数据（全部本文件私有）
 * ############################################################################ */

static uint16_t Score;              /* 本局分数 */
static uint16_t Ground_Pos;         /* 地面的滚动偏移（0 ~ 255）*/
static uint16_t Barrier_Pos;        /* 障碍物离右边缘的距离 */
static uint16_t Cloud_Pos;          /* 云朵离右边缘的距离 */
static uint16_t jump_t;             /* 跳跃计时（0 ~ 1000，每拍 +10）*/
static uint8_t  Jump_Pos;           /* 跳跃的当前高度（像素）*/
static uint8_t  barrier_flag;       /* 当前障碍物用哪张图（0~2 随机）*/
static uint8_t  dino_jump_flag;     /* 1 = 正在跳 */
static uint8_t  game_over_flag;     /* 1 = 本局已结束（撞上了）*/

/* 碰撞盒：记录"这个物体占屏幕的哪一块" */
typedef struct {
    uint8_t minX, maxX, minY, maxY;
} ObjBox_t;

static ObjBox_t dino_box;           /* 小恐龙的碰撞盒 */
static ObjBox_t barrier_box;        /* 障碍物的碰撞盒 */

static const double PI = 3.141592653589793;


/* ############################################################################
 * #  第二层 · 绘制层（只画，不改游戏状态）
 * ############################################################################ */

/*函数：画分数------------------------------------------------------------------------*/
static void Dino_DrawScore(void)
{
    OLED_ShowNum(80, 0, Score, 8, OLED_6X8);
}


/*函数：画地面（整条地面往左滚）------------------------------------------------------*/
/* 【原理】地面图案是一条 256 像素长的长条，屏幕上只显示其中连续 128 像素。
            Ground_Pos 是"从长条的哪个位置开始显示"，它每 20ms +1 → 看起来就在滚。
            当 Ground_Pos 超过 128 时，一屏 128 像素要【跨过尾部再接回头部】，
            所以要分两段来取。 */
static void Dino_DrawGround(void)
{
    uint8_t i;

    if(Ground_Pos < 128)
    {
        /* 一整段都在长条内，直接取 128 列 */
        for(i = 0; i < 128; i++)
        {
            OLED_DisplayBuf[7][i] = Ground[i + Ground_Pos];
        }
    }
    else
    {
        /* 跨过头尾：先取后半段，再回头取前半段 */
        for(i = 0; i < 255 - Ground_Pos; i++)
        {
            OLED_DisplayBuf[7][i] = Ground[i + Ground_Pos];
        }
        for(i = 255 - Ground_Pos; i < 128; i++)
        {
            OLED_DisplayBuf[7][i] = Ground[i - (255 - Ground_Pos)];
        }
    }
}


/*函数：画障碍物（同时更新它的碰撞盒）------------------------------------------------*/
static void Dino_DrawBarrier(void)
{
    /* 前一个障碍物完全移出左边后，随机换一个造型 */
    if(Barrier_Pos >= 143)
    {
        barrier_flag = rand() % 3;
    }

    OLED_ShowImage(127 - Barrier_Pos, 44, 16, 18, Barrier[barrier_flag]);

    /* 更新碰撞盒（跟着障碍物一起动）*/
    barrier_box.minX = 127 - Barrier_Pos;
    barrier_box.maxX = barrier_box.minX + 16;       /* 障碍物宽 16 */
    barrier_box.minY = 44;                          /* 固定顶端 */
    barrier_box.maxY = 62;                          /* 固定底端 */
}


/*函数：画云朵------------------------------------------------------------------------*/
static void Dino_DrawCloud(void)
{
    OLED_ShowImage(127 - Cloud_Pos, 11, 16, 8, Cloud);
}


/*函数：画小恐龙（同时更新它的碰撞盒）------------------------------------------------*/
static void Dino_DrawDino(void)
{
    /* 跳跃高度：按正弦曲线算出来（这就是"跳起来再落下去"的曲线）*/
    Jump_Pos = (uint8_t)(28 * sin((float)(PI * jump_t / 1000)));

    if(dino_jump_flag == 0)
    {
        /* 没在跳 → 前后脚交替（用 Cloud_Pos 的奇偶来切换，正好 50ms 一次）*/
        if(Cloud_Pos % 2 == 0)
        {
            OLED_ShowImage(0, 44, 16, 18, Dino[0]);
        }
        else
        {
            OLED_ShowImage(0, 44, 16, 18, Dino[1]);
        }
    }
    else
    {
        /* 在跳 → 画"腾空"的那一帧，y 坐标抬高 Jump_Pos */
        OLED_ShowImage(0, 44 - Jump_Pos, 16, 18, Dino[2]);
    }

    /* 更新碰撞盒 */
    dino_box.minX = 0;                              /* 最左端固定 */
    dino_box.maxX = 16;                             /* 小恐龙宽 16 */
    dino_box.minY = 44 - Jump_Pos;                  /* 顶端跟着跳跃高度走 */
    dino_box.maxY = dino_box.minY + 16;             /* 高 16 */
}


/* ############################################################################
 * #  第三层 · 逻辑层
 * ############################################################################ */

/*函数：两个碰撞盒相交了吗------------------------------------------------------------*/
/* 【算法】两个矩形相交 ⟺ 一个的右边界超过另一个的左边界，且上下也重叠。
           这里是标准写法：a.maxX > b.minX 且 a.minY < b.maxY 且 a.minX < b.maxX
           且 a.maxY > b.minY。 */
static uint8_t Dino_Collide(const ObjBox_t *a, const ObjBox_t *b)
{
    if((a->maxX > b->minX) && (a->maxY > b->minY) &&
       (a->minX < b->maxX) && (a->minY < b->maxY))
    {
        return 1;
    }
    return 0;
}


/*函数：开一局新游戏------------------------------------------------------------------*/
static void Dino_Reset(void)
{
    Score           = 0;
    Ground_Pos      = 0;
    Barrier_Pos     = 0;
    Cloud_Pos       = 0;
    jump_t          = 0;
    Jump_Pos        = 0;
    barrier_flag    = 0;
    dino_jump_flag  = 0;
    game_over_flag  = 0;
}


/*函数：让恐龙跳一下（读到按键时调用）------------------------------------------------*/
static void Dino_Jump(void)
{
    if(game_over_flag == 0)
    {
        dino_jump_flag = 1;
    }
}


/*函数：走一拍（每 10ms 调一次）-------------------------------------------------------
 * 把 10ms 的节拍分成三路（常数按 10ms 为单位算，和原来的 1ms 版效果一样）：
 *      100ms  → 分数 +1
 *       20ms  → 地面 +1、障碍物 +1
 *       50ms  → 云朵 +1（同时让恐龙的脚 50ms 切换一次）
 * 另外：正在跳的时候，jump_t 每拍 +10，到 1000 落回地面（= 1 秒）。
 */
static void Dino_Tick(void)
{
    static uint8_t Score_Count, Ground_Count, Cloud_Count;

    Score_Count++;
    Ground_Count++;
    Cloud_Count++;

    if(Score_Count >= 10)               /* 100ms 一次 */
    {
        Score_Count = 0;
        Score++;
    }

    if(Ground_Count >= 2)               /* 20ms 一次 */
    {
        Ground_Count = 0;
        Ground_Pos++;
        Barrier_Pos++;
        if(Ground_Pos >= 256)   Ground_Pos  = 0;
        if(Barrier_Pos >= 144)  Barrier_Pos = 0;
    }

    if(Cloud_Count >= 5)                /* 50ms 一次 */
    {
        Cloud_Count = 0;
        Cloud_Pos++;
        if(Cloud_Pos >= 200)    Cloud_Pos = 0;      /* 走完一朵要等一阵才有下一朵 */
    }

    if(dino_jump_flag == 1)             /* 跳跃进行中 */
    {
        jump_t += 10;
        if(jump_t >= 1000)              /* 跳完了 */
        {
            dino_jump_flag = 0;
            jump_t = 0;
        }
    }
}


/*函数：跑一帧（画全部 + 判一次碰撞）-------------------------------------------------*/
/* 【说明】撞上了【不】在这里画结束画面，只标个"结束"，让页面任务去决定下一步 ——
           这样"什么时候画"和"画什么"分得开。 */
static void Dino_Frame(void)
{
    OLED_Clear();

    Dino_DrawScore();
    Dino_DrawGround();
    Dino_DrawBarrier();
    Dino_DrawCloud();
    Dino_DrawDino();

    if(Dino_Collide(&dino_box, &barrier_box))
    {
        game_over_flag = 1;
    }

    OLED_Update();
}


/*函数：画"Game Over + 得分"并停一会儿-----------------------------------------------
 * 【说明】这段画面是【游戏的】UI，所以留在游戏家里
 *         （原来这段是写在 dino.c 的碰撞检测函数里的，还用了 HAL_Delay 忙等；
 *           这里改用 vTaskDelay，等待期间让出 CPU）。 */
static void Dino_ShowOver(void)
{
    OLED_Clear();
    OLED_ShowString(28, 24, "Game Over", OLED_8X16);
    OLED_Update();
    vTaskDelay(pdMS_TO_TICKS(600));

    OLED_Clear();
    OLED_ShowChinese(8, 24, "得分：");
    OLED_Printf(56, 24, OLED_8X16, "%08d", Score);
    OLED_Update();
    vTaskDelay(pdMS_TO_TICKS(1000));

    OLED_Clear();
    OLED_Update();
}


/* ############################################################################
 * #  第四层 · 页面任务
 * ############################################################################ */

/*函数：小恐龙游戏页任务-------------------------------------------------------------*/
/* 【传入参数】
        void *argument —— FreeRTOS 建任务时传进来的参数（本页用不到，传的是 NULL）
   【返回】无（死循环）
   【说明】一拍一轮：
        ① 读键：这个游戏里"任何动作 = 跳"（游戏规则，不关别人的事）
        ② 走一拍：地面/障碍/云/分数往前走，跳跃计时往前推
        ③ 画一帧
        ④ 撞上了 → 画结束画面 → 弹栈回上一层（游戏选择页）
   【注意】Page_Pop() 不带参数：弹回哪一页、那一页要不要禁熄屏，
           由页面总管的页面栈 + page_desc[] 决定，本游戏一概不用知道。 */
void Dino_Game(void *argument)
{
    Dino_Reset();               /* 进页面开一局（页面任务每次都是删掉重建的）*/

    while(1)
    {
        /* ① 读键：不加判断 —— "按任意键就跳"是本游戏的规则 */
        if(Page_ReadKey() != ACT_NONE)
        {
            Dino_Jump();
        }

        /* ② 走一拍 + ③ 画一帧 */
        Dino_Tick();
        Dino_Frame();

        /* ④ 撞上了：画结束画面，然后自己弹栈回上一层 */
        if(game_over_flag)
        {
            Dino_ShowOver();
            Page_Pop();             /* 弹回谁？不用管 —— 页面栈说了算 */

            /* ★ 请求发出后【必须停车】：页面总管要过一会儿才来删本任务，
               这中间 if 不被拦住的话，上面两行会被再跑一遍 ——
               重画一次 Game Over（带 1.6 秒延时）、再发一次弹栈请求，
               还会把刚恢复的选择页画好的画面盖掉。
               （其它页面"发完请求多画一帧"顶多闪一下，这里代价太大。）*/
            while(1)
            {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
        }

        vTaskDelay(pdMS_TO_TICKS(PAGE_PERIOD_MS / 10));
    }
}


