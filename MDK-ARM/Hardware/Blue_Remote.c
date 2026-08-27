
#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "cmsis_os.h"
#include "usart.h"      // 拿到 huart1（在CubeMX进行了对UART1的配置）
#include "public.h"
#include "Menu.h"

#include <stdio.h> 

#include <string.h>


extern struct ball_coord pos; 


#define BT_TX_BUF_LEN 32
#define BT_RX_BUF_LEN 64

static uint8_t bt_tx_buf[BT_TX_BUF_LEN];	// DMA发送缓冲	（存在于内存的堆里）
static uint8_t bt_rx_buf[BT_RX_BUF_LEN];	// DMA接收缓冲	（存在于内存的堆里）

static volatile uint8_t bt_tx_busy = 0;	// DMA发送忙标志，防两帧打架
static uint8_t  bt_connect = 0; // 连接状态


// 串口的接收和发送调用HAL库的硬件UART1的API函数，并且配合DMA
// 蓝牙的数据帧通过调用硬件串口的接收和发送实现
/* 逻辑：
				硬件串口UART1连接蓝牙外设模块
				AT部分 - 串口给蓝牙模块发送指令，对蓝牙模块进行启动/配置/连接等操作
				透传部分 - 蓝牙模块已经连接后，通过串口直接进行数据的透传
*/



// 私有函数声明
static uint8_t Blue_Build_Frame(struct ball_coord *pos);




/*模块复位脉冲（私有辅助函数）--------------------------------------------------------*/
//作用：让模块重启一次
//实现：拉一下复位脚
static void BT_Reset_Pulse(void)
{
	HAL_GPIO_WritePin(BT_RST_PORT, BT_RST_PIN, GPIO_PIN_RESET);
	vTaskDelay(pdMS_TO_TICKS(50));
	HAL_GPIO_WritePin(BT_RST_PORT, BT_RST_PIN, GPIO_PIN_SET);

}

/*--------------------------------------------------------模块复位脉冲（私有辅助函数）*/



/*组帧函数（私有辅助函数）----------------------------------------------------------------*/
static uint8_t Blue_Build_Frame(struct ball_coord *pos)
{
	/* 帧格式：
			[r,X,Y]*/
  int len = sprintf((char*)bt_tx_buf, "[r,%d,%d]", pos->ball_x, pos->ball_y);	// sprintf函数会自动追加`\0`
	return (uint8_t)len;
}
/*----------------------------------------------------------------组帧函数（私有辅助函数）*/





/*蓝牙接收（任务函数）----------------------------------------------------------------*/
//作用：蓝牙接收乐谱
int Blue_Recive(void *argument)
{
	// （未写）
	;
}


/*----------------------------------------------------------------蓝牙接收（任务函数）*/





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
		
		vTaskDelay(pdMS_TO_TICKS(50));	// 阻塞，让出CPU	
	}
}

/*----------------------------------------------------------------蓝牙遥控发送（任务函数）*/




/*辅助函数：AT配置串口发送函数：阻塞发+等“OK”----------------------------------------------------------------*/
// 参数：const char *cmd - 待传入的AT指令（字符串）
static int HC05_SendAT(const char *cmd)
{
	uint8_t tx[32];
	uint8_t rx[16];
	int len = snprintf((char*)tx,sizeof(tx),"%s\r\n",cmd);
	if(HAL_UART_Transmit(&huart1,tx,len,100) != HAL_OK){return 0;}	// 阻塞，带超时，确保发完
	if(HAL_UART_Receive(&huart1,rx,4,200) != HAL_OK){return 0;}	// 阻塞收回包，带超时
	/* return 0;就是 发送/回收 失败的意思，作为函数的返回值返回给上一层（调用本函数的），这个返回值（0）就是错误码 */
	/* 预期收到：“O K \r \n”，一共4个字节 */
	
	return(strstr((char*)rx, "OK") != NULL);	// 判断回收包“OK”，若判断成功便返回 成功码 1
	/* 使用strstr函数实现的这个代码实际含义：rx 缓冲区（回收包内容）是否严格匹配 "OK" */	
}




/*----------------------------------------------------------------辅助函数：AT配置串口发送函数：阻塞发+等“OK”*/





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
// 函数返回值：成功 - 1		失败	- 0
int Blue_Connect(void)
{
	
	/* 函数局部变量 */

	#define MAX_RETRY 5 // 重连最大次数定义（本函数内）
	uint8_t retry = 0;	// 重连次数变量（局部变量）

	/* ---------- 步骤1：MCU 串口切到 AT 模式波特 ---------- */
  huart1.Init.BaudRate = 38400;
  HAL_UART_Init(&huart1);	
	
  
	/* ---------- 步骤2：进 AT 模式 = KEY 高 + 复位模块 ---------- */
  HAL_GPIO_WritePin(KEY_PORT, KEY_PIN, GPIO_PIN_SET);	// KEY 脚拉高
  BT_Reset_Pulse();            // 模块此刻以 AT 模式(38400)重启
  vTaskDelay(pdMS_TO_TICKS(1000));               // 等模块起来（任务挂起，不占 CPU）

  
	/* ---------- 步骤3：AT 配置（每条都判断返回值）---------- */	
	if(!HC05_SendAT("AT+ROLE=1"))           return 0;  // 1 = 主机，主动去连车机
  if(!HC05_SendAT("AT+BIND=" CAR_BT_ADDR)) return 0;  // 绑车机 MAC（逗号格式）
  if(!HC05_SendAT("AT+UART=9600,0,0"))     return 0;  // 数据波特（这个指的是蓝牙收发的Baud率）设 9600，存进 NVM
	
	
	/* ---------- 步骤4：切回透传 = KEY 拉低 + 复位 ---------- */
  HAL_GPIO_WritePin(KEY_PORT, KEY_PIN, GPIO_PIN_RESET);		// 拉低KEY脚
  if(!HC05_SendAT("AT+RESET"))            return 0;  // 以透传模式(9600)重启
  vTaskDelay(pdMS_TO_TICKS(1000));               // 等重启完成


  /* ---------- 步骤5：MCU 串口切回透传波特 ---------- */
  huart1.Init.BaudRate = 9600;
  HAL_UART_Init(&huart1);
	
	
  /* ---------- 步骤6：轮询 STATE 引脚等"已连接"，超时重试 ---------- */
	while(retry < MAX_RETRY)
	{
		if(HAL_GPIO_ReadPin(STATE_PORT, STATE_PIN) == GPIO_PIN_SET) // STATE变高，表示已经连上车机
		{
			bt_connect = 1;	// 连接成功标志位置1
			return 1;	// 函数返回成功码给上一层
		}
		retry++;	// 如果上面if没通过，说明没查到已连上，便会走到这里来
		vTaskDelay(pdMS_TO_TICKS(500));	// 阻塞500ms再查询 
	}
	
	// while循环结束（5次查询都失败后会回到这里）
	retry = 0;	// 重试次数归零
	bt_connect = 0;	// 连接成功标志位置0
	return 0;	// 函数返回失败码给上一层
}


/*----------------------------------------------------------------蓝牙连接状态机*/




