
#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "cmsis_os.h"
#include "usart.h"      // 拿到 huart1（在CubeMX进行了对UART1的配置）
#include "public.h"
#include "Menu.h"

#include <stdio.h> 


extern struct ball_coord pos; 


#define BT_TX_BUF_LEN 32
#define BT_RX_BUF_LEN 64

static uint8_t bt_tx_buf[BT_TX_BUF_LEN];	// DMA发送缓冲	（存在于内存的堆里）
static uint8_t bt_rx_buf[BT_RX_BUF_LEN];	// DMA接收缓冲	（存在于内存的堆里）

static volatile uint8_t bt_tx_busy = 0;	// DMA发送忙标志，防两帧打架
static uint8_t  bt_connect = 0; // 连接状态


// 私有函数声明
static uint8_t Blue_Build_Frame(struct ball_coord *pos);



/*组帧函数（私有辅助函数）----------------------------------------------------------------*/
static uint8_t Blue_Build_Frame(struct ball_coord *pos)
{
	/* 帧格式：
			[r,X,Y]*/
  int len = sprintf((char*)bt_tx_buf, "[r,%d,%d]", pos->ball_x, pos->ball_y);	// sprintf函数会自动追加`\0`
	return (uint8_t)len;
}
/*----------------------------------------------------------------组帧函数（私有辅助函数）*/





/*串口接收（任务函数）----------------------------------------------------------------*/

int Blue_Recive(void *argument)
{
	// （未写）
	;
}


/*----------------------------------------------------------------串口接收（任务函数）*/





TaskHandle_t Blue_Send_Task_Handle;	// 蓝牙发送任务的任务句柄

/*蓝牙遥控发送（任务函数）----------------------------------------------------------------*/
// 作用：持续自动发送 pos 的坐标值（持续自动 20Hz 上报坐标）
// 实现方法：进入for(,,)死循环，先进行条件判断，若符合便先组装成一帧，然后调用HAL_UART_Transmit_DMA去进行后台的发送（调用后便返回），再阻塞，阻塞完后再循环if判断
//					 发送过程中，bt_tx_busy == 1 这个互斥锁被占住，若阻塞时间到，执行 if 判断时条件不满足，直接进入阻塞
//					 发送完成后，在回调函数里，解除互斥锁bt_tx_busy，再次循环if判断到便可以发送（调用后便返回），再进入阻塞
void Blue_Send_Task(void *argument)
{
	uint8_t len;
	for(;;)
	{
		if(bt_connect && !bt_tx_busy)	// 可发送条件：已连接 / DMA发送不忙
		{
			len = Blue_Build_Frame(&pos);	// 调用组帧函数进行把一次的[X,Y]组装成一帧数据
			bt_tx_busy = 1;	// 占住DMA的互斥锁
			HAL_UART_Transmit_DMA(&huart1,bt_tx_buf,len);	// 调用这个 DMA式 的串口发送（调用完后，DMA后台去执行，CPU直接从这里返回去干别的，相当于给DMA吹了个哨）
		}
		
		osDelay(50);	// 阻塞，让出CPU	
	}
}

/*----------------------------------------------------------------蓝牙遥控发送（任务函数）*/





/*串口发送完成回调----------------------------------------------------------------*/
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == USART1)
	{
		bt_tx_busy = 0;	// 解除DMA的互斥锁
	}
}

/*----------------------------------------------------------------串口发送完成回调*/



/*蓝牙连接状态机----------------------------------------------------------------*/
// 返回值：成功 - 1		失败	- 0

int Blue_Connect(void)
{
	/* 函数局部变量 */

	#define MAX_RETRY 5 // 重连最大次数定义（本函数内）
	uint8_t retry = 0;	// 重连次数变量（局部变量）
	
	
	
	/* （未写）蓝牙连接 */
	
	
	/* （未写）重连机制 */
	if(0)
	{
		return 0;	// 蓝牙连接失败
	}
	

	/* 执行到此，蓝牙连接成功 */
	bt_connect = 1;	// 连接成功标志位
	return 1;
}


/*----------------------------------------------------------------蓝牙连接状态机*/











